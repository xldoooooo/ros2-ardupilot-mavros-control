"""活动航点与只读业务快照共用的表格、滑窗说明和执行标记。"""

from __future__ import annotations

import math

from PySide6.QtCore import QEvent, QSignalBlocker, QSize, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QKeySequence, QPen
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QHeaderView,
    QStyle,
    QStyledItemDelegate,
    QStyleOptionViewItem,
    QTableWidget,
    QTableWidgetItem,
)

from ..waypoint_io import Waypoint
from .theme import COLORS

# 任务属性列不依赖可见标题；切换布局不移动底层单元格。
BOOLEAN_FIELDS = {5: "is_inspection", 6: "is_calibration", 8: "continue_window"}
_TYPE_STYLES = {
    (False, False): ("普通", "muted", None),
    (True, False): ("巡检", "success", "success_soft"),
    (False, True): ("校准", "warning", "warning_soft"),
    (True, True): ("巡检 + 校准", "accent", "warning_soft"),
}
_HEADERS = ("序号", "X / m", "Y / m", "Z / m", "Yaw / °", "巡检", "校准", "Tag ID", "沿窗", "生效")


class _CheckCell(QStyledItemDelegate):
    """将复选框对齐到表头中心，保留可访问的检查状态和键盘行为。"""

    def paint(self, painter, option, index):
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        opt.features &= ~QStyleOptionViewItem.ViewItemFeature.HasCheckIndicator
        opt.widget.style().drawControl(QStyle.ControlElement.CE_ItemViewItem, opt, painter, opt.widget)
        checked = opt.checkState == Qt.CheckState.Checked
        editable = index.flags() & Qt.ItemFlag.ItemIsUserCheckable
        center = opt.rect.center()
        painter.save()
        painter.translate(center)
        painter.setRenderHint(painter.RenderHint.Antialiasing)
        color = QColor(COLORS["accent"] if editable else COLORS["muted"])
        painter.setPen(color if checked else QColor(COLORS["border_strong"]))
        painter.setBrush(color if checked else QColor("#ffffff"))
        painter.drawRoundedRect(-7, -7, 14, 14, 2, 2)
        if checked:
            painter.setPen(QPen(QColor("white"), 2))
            painter.drawLine(-4, 0, -1, 3)
            painter.drawLine(-1, 3, 4, -3)
        painter.restore()

    def editorEvent(self, event, model, option, index):
        if not index.flags() & Qt.ItemFlag.ItemIsUserCheckable:
            return False
        if event.type() == QEvent.Type.MouseButtonRelease and event.button() == Qt.MouseButton.LeftButton:
            if not option.rect.contains(event.position().toPoint()):
                return False
            checked = index.data(Qt.ItemDataRole.CheckStateRole) == Qt.CheckState.Checked.value
            value = Qt.CheckState.Unchecked if checked else Qt.CheckState.Checked
            return model.setData(index, value.value, Qt.ItemDataRole.CheckStateRole)
        if event.type() == QEvent.Type.KeyPress:
            return super().editorEvent(event, model, option, index)
        return False


class RouteTable(QTableWidget):
    """表格只维护显示与选择。行号为零基，导出和上传始终由活动面板负责。"""

    compact_changed = Signal(bool)

    def __init__(self) -> None:
        super().__init__(0, len(_HEADERS))
        self.setObjectName("waypointTable")
        self.setAlternatingRowColors(True)
        self.setHorizontalHeaderLabels(_HEADERS)
        self.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.setMinimumHeight(112)
        checks = _CheckCell(self)
        for column in BOOLEAN_FIELDS:
            self.setItemDelegateForColumn(column, checks)
        self.setWordWrap(False)
        self.verticalHeader().hide()
        # 最小值固定；动态调大 Qt 会给已有行写入单独高度，阻止宽屏恢复默认行高。
        self.verticalHeader().setMinimumSectionSize(22)
        header = self.horizontalHeader()
        header.setMinimumSectionSize(28)
        header.setSectionResizeMode(QHeaderView.ResizeMode.Fixed)
        self.horizontalHeaderItem(5).setToolTip("巡检到点抓拍上报，双选时保留巡检时序")
        self.horizontalHeaderItem(6).setToolTip("到点执行 Tag 校准，独立于巡检")
        self.horizontalHeaderItem(7).setToolTip("非负 int32，仅校准点生效")
        self.horizontalHeaderItem(8).setToolTip("沿用滑窗，仅校准点生效；首个校准忽略此选项")
        self.horizontalHeaderItem(9).setToolTip("按表序推算的计划规则，不代表服务端当前滑窗")
        self.compact = False
        self._dense = False
        self._editable = False
        self._progress = (0, -1)
        self._widths = []
        self.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.measure()

    def sizeHint(self):
        """由可用高度决定可见行数，避免外层滚动条遮住执行入口。"""
        return QSize(super().sizeHint().width(), self.minimumHeight())

    def set_editable(self, enabled: bool) -> None:
        """锁定时保留键盘选行和复制，同时拦截鼠标、空格和文本编辑。"""
        if self._editable == enabled:
            return
        self._editable = enabled
        triggers = QAbstractItemView.EditTrigger
        self.setEditTriggers(
            triggers.DoubleClicked | triggers.EditKeyPressed | triggers.AnyKeyPressed
            if enabled else triggers.NoEditTriggers
        )
        with QSignalBlocker(self):
            for row in range(self.rowCount()):
                self._set_flags(row)

    def _set_flags(self, row: int) -> None:
        base = Qt.ItemFlag.ItemIsEnabled | Qt.ItemFlag.ItemIsSelectable
        for column in range(self.columnCount()):
            flags = base
            if self._editable:
                if column in BOOLEAN_FIELDS:
                    flags |= Qt.ItemFlag.ItemIsUserCheckable
                elif column in (1, 2, 3, 4, 7):
                    flags |= Qt.ItemFlag.ItemIsEditable
            self.item(row, column).setFlags(flags)

    def populate(self, points: list[Waypoint] | tuple[Waypoint, ...], selected: int = 0) -> None:
        """批量写入只读显示值，数值编辑器仍从活动列表读取原始精度。"""
        with QSignalBlocker(self):
            self.setRowCount(len(points))
            self._progress = (0, -1)
            for row, point in enumerate(points):
                values = (str(row + 1), f"{point.x:+.2f}", f"{point.y:+.2f}", f"{point.z:+.2f}",
                          f"{math.degrees(point.yaw):+.1f}", "", "", str(point.calibration_tag_id), "", "")
                for column, value in enumerate(values):
                    # 更新已有单元格，避免追加或重排时逐个销毁仍被视图引用的 Qt 对象。
                    item = self.item(row, column)
                    if item is None:
                        item = QTableWidgetItem()
                        item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                        self.setItem(row, column, item)
                    item.setText(value)
                    if column in BOOLEAN_FIELDS:
                        checked = getattr(point, BOOLEAN_FIELDS[column])
                        item.setCheckState(Qt.CheckState.Checked if checked else Qt.CheckState.Unchecked)
                self._set_flags(row)
            self.refresh_rules(points)
        self.measure()
        if 0 <= selected < len(points):
            self.selectRow(selected)

    def refresh_rules(self, points) -> None:
        """首个校准总是 FIRST，后续仅显式沿窗时使用 NEXT。"""
        first = True
        with QSignalBlocker(self):
            for row, point in enumerate(points):
                kind, foreground, background = _TYPE_STYLES[point.is_inspection, point.is_calibration]
                description = kind + "航点"
                rule = "—"
                if point.is_calibration:
                    reuse = point.continue_window and not first
                    rule = "沿窗" if reuse else "首次" if first else "重开"
                    description += f" · Tag {point.calibration_tag_id} · {rule} ({'NEXT' if reuse else 'FIRST'})"
                    if first and point.continue_window:
                        description += " · 首个校准忽略沿窗"
                    first = False
                else:
                    description += " · Tag 与沿窗不生效"
                for column in (0, 5, 6):
                    item = self.item(row, column)
                    item.setForeground(QColor(COLORS[foreground]))
                    # 普通行恢复默认画刷，让序号和复选框也沿用隔行底色。
                    item.setBackground(QColor(COLORS[background]) if background else QBrush())
                    item.setToolTip(description)
                cell = self.item(row, 9)
                cell.setToolTip(description)
                cell.setForeground(QColor(COLORS["warning" if point.is_calibration else "muted"]))
                summary = kind.replace(" + ", "+")
                if point.is_calibration:
                    summary += f" · {rule}\nTag {point.calibration_tag_id}"
                cell.setData(Qt.ItemDataRole.UserRole, (rule, summary))
                cell.setText(summary if self.compact else rule)

    def set_dense(self, dense: bool) -> None:
        """短屏保持单行航点，按实际字体留出复选框和数字编辑器所需高度。"""
        if dense == self._dense:
            return
        self._dense = dense
        self.measure()

    def measure(self) -> None:
        """按实际字体、符号和当前最长数值定列宽；保留整行变化时的少量回差。"""
        fm = self.fontMetrics()
        hf = self.horizontalHeader().fontMetrics()
        header_padding = 12 if self._dense else 14
        value_padding = 8 if self._dense else 14
        self._widths = [hf.horizontalAdvance(title) + header_padding for title in _HEADERS]
        for column, sample in ((0, "256 ▶"), (1, "+0.00"), (2, "+0.00"), (3, "+0.00"),
                               (4, "-180.0"), (7, "Tag ID")):
            width = max((fm.horizontalAdvance(self.item(i, column).text())
                         for i in range(self.rowCount())), default=0)
            self._widths[column] = max(self._widths[column], max(width, fm.horizontalAdvance(sample)) + value_padding)
        self.horizontalHeader().setFixedHeight(max(22, hf.height() + 3) if self._dense else max(30, hf.height() + 8))
        self._fit()

    def full_width(self) -> int:
        return sum(self._widths)

    def _fit(self) -> None:
        """只调整列几何。输入 Tag 期间保持该列可见，以免 Qt 结束编辑。"""
        width = self.viewport().width()
        # 矮屏若再把任务折成两行，会挤掉下一目标。超长数值只让表内横向滚动。
        compact = not self._dense and width < sum(self._widths) + (10 if self.compact else 0)
        if self.state() == self.State.EditingState and self.currentColumn() == 7:
            compact = False
        if compact != self.compact:
            self.compact = compact
            with QSignalBlocker(self):
                for column in range(5, 9):
                    self.setColumnHidden(column, compact)
                self.horizontalHeaderItem(9).setText("任务" if compact else "生效")
                for row in range(self.rowCount()):
                    cell = self.item(row, 9)
                    cell.setText(cell.data(Qt.ItemDataRole.UserRole)[int(compact)])
            self.compact_changed.emit(compact)
        widths = self._widths.copy()
        # 宽裕时增大点击区域，长列表仍保持紧凑。
        height = max(30, self.fontMetrics().height() + 10,
                     min(42, self.viewport().height() // max(6, self.rowCount())))
        if self._dense:
            height = max(22, self.fontMetrics().height() + 3)
        if compact:
            widths[5:9] = [0] * 4
            widths[9] = max(self.fontMetrics().horizontalAdvance("巡检+校准 · 重开") + 14,
                            self._widths[7] + self.fontMetrics().horizontalAdvance("Tag "))
            height = max(48, self.fontMetrics().lineSpacing() * 2 + 10)
        self.verticalHeader().setDefaultSectionSize(height)
        extra = max(0, width - sum(widths))
        columns = (1, 2, 3, 4) if compact else (1, 2, 3, 4, 5, 6, 7, 8, 9)
        for i, column in enumerate(columns):
            widths[column] += extra // len(columns) + int(i < extra % len(columns))
        for column, size in enumerate(widths):
            if size and self.columnWidth(column) != size:
                self.setColumnWidth(column, size)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if getattr(self, "_widths", None):
            self._fit()

    def closeEditor(self, editor, hint):  # noqa: N802
        """Tag 编辑中暂缓收列，结束后按当前可用宽度重新判断。"""
        super().closeEditor(editor, hint)
        self._fit()

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == QEvent.Type.FontChange and getattr(self, "_widths", None):
            self.measure()

    def set_progress(self, completed: int, current: int) -> None:
        """完成和目标仅标在序号，不改选择、焦点或检查状态。"""
        if self._progress == (completed, current):
            return
        self._progress = (completed, current)
        with QSignalBlocker(self):
            for row in range(self.rowCount()):
                mark = " ✓" if row < completed else " ▶" if row == current else ""
                self.item(row, 0).setText(f"{row + 1}{mark}")

    def keyPressEvent(self, event):
        """复制当前整行，始终包含折叠的属性。"""
        if event.matches(QKeySequence.StandardKey.Copy) and self.currentRow() >= 0:
            items = [self.item(self.currentRow(), i) for i in range(9)]
            QApplication.clipboard().setText("\t".join(
                str(int(item.checkState() == Qt.CheckState.Checked)) if i in BOOLEAN_FIELDS
                else item.text() for i, item in enumerate(items)
            ))
            return
        super().keyPressEvent(event)
