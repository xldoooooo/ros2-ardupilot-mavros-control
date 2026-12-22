"""活动航点与只读业务快照共用的表格、滑窗说明和执行标记。"""

from __future__ import annotations

import math
from time import monotonic

from PySide6.QtCore import QEvent, QPoint, QRect, QSignalBlocker, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QKeySequence, QPainter, QPen, QPolygon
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
_KINDS = {
    (False, False): "普通", (True, False): "巡检",
    (False, True): "校准", (True, True): "巡检 + 校准",
}
_HEADERS = ("序号", "X / m", "Y / m", "Z / m", "Yaw / °", "巡检", "校准", "Tag ID", "沿窗", "生效")
_PULSE_SECONDS = 1.8  # 只对移动目标的图标做缓慢呼吸。


class RouteCell(QStyledItemDelegate):
    """所有列共用执行底色，选中框由表格在整行绘制，避免覆盖进度。"""

    def initStyleOption(self, option, index):  # noqa: N802
        super().initStyleOption(option, index)
        table = self.parent()
        option.state &= ~QStyle.StateFlag.State_Selected
        if index.row() == table.target_row:
            option.backgroundBrush = QBrush(QColor(COLORS["accent_soft"]))
            option.font.setBold(True)
        elif index.row() < table.completed_count:
            option.backgroundBrush = QBrush(QColor(COLORS["success_soft"]))


class _NumberCell(RouteCell):
    """序号、状态图标和可选文字均在首列内绘制，复制时仍返回纯数字。"""

    def paint(self, painter, option, index):
        table = self.parent()
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        opt.text = ""
        opt.widget.style().drawControl(QStyle.ControlElement.CE_ItemViewItem, opt, painter, opt.widget)
        row = index.row()
        active = row == table.target_row
        done = row < table.completed_count
        status = table.row_status(row)
        color = QColor(COLORS["accent" if active else "success" if done else "muted"])
        rect = opt.rect
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        if active:
            painter.fillRect(rect.left(), rect.top(), 4, rect.height(), color)
        # 预留三位序号和光晕，窄屏仅省略文字。
        x = rect.left() + table.number_width - 15
        painter.setPen(color)
        font = opt.font
        font.setBold(active or done)
        painter.setFont(font)
        number_rect = QRect(rect.left() + 5, rect.top(), table.number_width - 31, rect.height())
        painter.drawText(number_rect, Qt.AlignmentFlag.AlignCenter, str(row + 1))
        if table.show_status_text:
            painter.drawText(rect.adjusted(table.number_width - 2, 0, -4, 0), Qt.AlignmentFlag.AlignCenter, status)
        painter.translate(x, rect.center().y())
        painter.setPen(Qt.PenStyle.NoPen)
        if status == "前往中":
            pulse = math.sin(math.pi * monotonic() / _PULSE_SECONDS) ** 2
            halo = QColor(color)
            halo.setAlphaF(0.10 + pulse * 0.20)
            painter.setBrush(halo)
            radius = min(rect.height() // 2, 9 + round(4 * pulse))
            painter.drawEllipse(QPoint(), radius, radius)
        if done or active:
            painter.setBrush(color)
            painter.drawEllipse(QPoint(), 8, 8)
            painter.setPen(QPen(QColor(COLORS["surface"]), 2))
            if done:
                painter.drawPolyline(QPolygon([QPoint(-4, 0), QPoint(-1, 3), QPoint(4, -3)]))
            elif status == "校准中":
                painter.drawPolygon(QPolygon([QPoint(0, -4), QPoint(4, 0), QPoint(0, 4), QPoint(-4, 0)]))
            elif status == "等待中":
                painter.drawLine(-2, -3, -2, 3)
                painter.drawLine(2, -3, 2, 3)
            else:
                painter.setBrush(QColor(COLORS["surface"]))
                painter.drawPolygon(QPolygon([QPoint(-2, -3), QPoint(3, 0), QPoint(-2, 3)]))
        else:
            painter.setPen(color)
            painter.drawEllipse(QPoint(), 5, 5)
        painter.restore()


class _CheckCell(RouteCell):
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
        self.setItemDelegate(RouteCell(self))
        self.setItemDelegateForColumn(0, _NumberCell(self))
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
        self.completed_count = 0
        self.target_row = -1
        self._target_status = ""
        self._pulse = QTimer(self)
        self._pulse.setInterval(40)
        self._pulse.timeout.connect(self._update_symbol)
        self.verticalScrollBar().valueChanged.connect(self._sync_pulse)
        self.horizontalScrollBar().valueChanged.connect(self._sync_pulse)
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
            self.completed_count, self.target_row, self._target_status = 0, -1, ""
            self._pulse.stop()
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
                kind = _KINDS[point.is_inspection, point.is_calibration]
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
                for column in (5, 6):
                    self.item(row, column).setToolTip(description)
                cell = self.item(row, 9)
                cell.setToolTip(description)
                self._describe_row(row)
                cell.setForeground(QColor(COLORS["muted"]))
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
        self.number_width = fm.horizontalAdvance("256") + 36
        self._widths[0] = self.number_width
        for column, sample in ((1, "+0.00"), (2, "+0.00"), (3, "+0.00"),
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
        label_width = self.fontMetrics().horizontalAdvance("已完成") + 8
        self.show_status_text = width - sum(widths) >= label_width
        if self.show_status_text:
            widths[0] += label_width
        self.horizontalHeaderItem(0).setText("序号 / 状态" if self.show_status_text else "序号")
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
            self._sync_pulse()

    def closeEditor(self, editor, hint):  # noqa: N802
        """Tag 编辑中暂缓收列，结束后按当前可用宽度重新判断。"""
        super().closeEditor(editor, hint)
        self._fit()

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == QEvent.Type.FontChange and getattr(self, "_widths", None):
            self.measure()

    def row_status(self, row: int) -> str:
        """区分执行目标、历史完成记录与尚未确认的其余点。"""
        if row < self.completed_count:
            return "已完成"
        if row == self.target_row:
            return self._target_status
        return self._target_status if self.target_row < 0 and self._target_status else "待执行"

    def _describe_row(self, row: int) -> None:
        item = self.item(row, 0)
        status = self.row_status(row)
        item.setData(Qt.ItemDataRole.AccessibleTextRole, f"航点 {row + 1}，{status}")
        item.setToolTip(f"{status} · {self.item(row, 9).toolTip()}")

    def set_progress(self, completed: int, current: int, status: str = "") -> None:
        """仅在任务状态变化时刷新，无需修改选择、焦点或复选框。"""
        if (self.completed_count, self.target_row, self._target_status) == (completed, current, status):
            return
        self.completed_count, self.target_row, self._target_status = completed, current, status
        with QSignalBlocker(self):
            for row in range(self.rowCount()):
                self._describe_row(row)
        self.viewport().update()
        self._sync_pulse()

    def _update_symbol(self) -> None:
        self.viewport().update(self.visualItemRect(self.item(self.target_row, 0)))

    def _sync_pulse(self) -> None:
        """隐藏、移出视口、等待和校准期间不触发动画帧。"""
        visible = (self._target_status == "前往中" and 0 <= self.target_row < self.rowCount() and self.isVisible()
                   and self.viewport().rect().intersects(self.visualItemRect(self.item(self.target_row, 0))))
        if visible and not self._pulse.isActive():
            self._pulse.start()
        elif not visible:
            self._pulse.stop()

    def showEvent(self, event):
        super().showEvent(event)
        self._sync_pulse()

    def hideEvent(self, event):
        self._pulse.stop()
        super().hideEvent(event)

    def paintEvent(self, event):
        """虚线只标出用户选择，即使选中执行目标也保留底色和图标。"""
        super().paintEvent(event)
        row = self.currentRow()
        if row < 0 or not self.item(row, 0).isSelected():
            return
        painter = QPainter(self.viewport())
        painter.setPen(QPen(QColor(COLORS["muted"]), 1, Qt.PenStyle.DashLine))
        rect = QRect(0, self.rowViewportPosition(row), self.viewport().width(), self.rowHeight(row))
        inset = 1 if self._dense else 2
        left = 5 if row == self.target_row else 2
        painter.drawRect(rect.adjusted(left, inset, -3, -inset - 1))
        painter.end()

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
