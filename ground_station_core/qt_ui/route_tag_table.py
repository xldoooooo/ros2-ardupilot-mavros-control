"""ground_station 活动航线的 Tag 子行。展开只改变显示高度，地图与执行仍使用原航点索引。"""

from __future__ import annotations

import math

from PySide6.QtCore import QEvent, QPoint, QRect, Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPen, QPolygon
from PySide6.QtWidgets import QLineEdit, QToolTip

from ..waypoint_io import RouteTag
from .route_table import RouteTable
from .theme import COLORS

# 紫色只表示航线文件中的标记，与执行、选中和校准状态分开。
_INK = QColor("#50347f")
_ACCENT = QColor("#7954ad")
_FILL = QColor("#f0ebfa")
_GRID = QColor("#d9cdea")
_FIELDS = ("X / m", "Y / m", "Z / m", "Yaw / °", "Size / m")


class RouteTagTable(RouteTable):
    """同一航线按 ID 共用一份参数。空白代表未配置，不从机载或其他航线补值。"""

    tag_changed = Signal(int)

    def __init__(self) -> None:
        self.tags: dict[int, RouteTag] = {}
        self._expanded: set[int] = set()
        self._editor: QLineEdit | None = None
        super().__init__()
        self.setMouseTracking(True)
        self.horizontalScrollBar().valueChanged.connect(self._move_editor)
        self.verticalScrollBar().valueChanged.connect(self._move_editor)

    def _calibration(self, row: int) -> bool:
        return (0 <= row < self.rowCount()
                and self.item(row, 6).checkState() == Qt.CheckState.Checked)

    def _tag_id(self, row: int) -> int:
        return int(self.item(row, 7).text())

    def set_editable(self, enabled: bool) -> None:
        if not enabled:
            self._finish(False)
        super().set_editable(enabled)

    def populate(self, points, selected=0) -> None:
        self._finish(False)
        self._expanded.clear()
        super().populate(points, selected)

    def refresh_rules(self, points) -> None:
        super().refresh_rules(points)
        self._expanded = {row for row in self._expanded if self._calibration(row)}
        self._sync_heights()

    def _fit(self) -> None:
        super()._fit()
        self._sync_heights()

    def _sync_heights(self) -> None:
        height = self.verticalHeader().defaultSectionSize()
        extra = max(self.fontMetrics().height() + 5, min(32, height - 2))
        for row in range(self.rowCount()):
            size = height + extra if row in self._expanded else height
            if self.rowHeight(row) != size:
                self.setRowHeight(row, size)
        self._move_editor()
        self.viewport().update()

    def _fields(self, row: int) -> list[QRect]:
        """复用四列中心，Size 占巡检和校准两列，窄表则占 Tag ID 列。"""
        height = self.verticalHeader().defaultSectionSize()
        y = self.rowViewportPosition(row) + height
        h = self.rowHeight(row) - height - 1
        cells = [QRect(self.columnViewportPosition(c), y, self.columnWidth(c) - 1, h)
                 for c in range(1, 5)]
        width = self.columnWidth(7) if self.compact else self.columnWidth(5) + self.columnWidth(6)
        cells.append(QRect(cells[-1].right() + 2, y, width - 1, h))
        return cells

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self.viewport())
        painter.setFont(self.font())
        for row in self._expanded:
            cells = self._fields(row)
            band = cells[0].united(cells[-1])
            top = band.top()
            if top > event.rect().bottom() or band.bottom() < event.rect().top():
                continue
            base = QColor(COLORS["surface_alt" if row % 2 else "surface"])
            painter.fillRect(0, top, self.viewport().width(), band.height(), base)
            painter.setPen(QColor("#e2e6ea"))
            painter.drawLine(0, top - 1, self.viewport().width(), top - 1)
            x, y = band.left() - 20, band.center().y()
            painter.setPen(QPen(_ACCENT, 1.6))
            painter.drawLine(x, top, x, y)
            painter.drawLine(x, y, x + 14, y)
            painter.fillRect(band, _FILL)
            values = self.tags.get(self._tag_id(row), RouteTag())
            for key, (cell, value) in enumerate(zip(cells, values)):
                text = "—"
                if value is not None:
                    text = format(value, ("+.2f", "+.2f", "+.2f", "+.1f", ".3f")[key])
                if key == 4:
                    text = f"Size   {text} m"
                painter.setPen(_INK)
                painter.drawText(cell, Qt.AlignmentFlag.AlignCenter, self.fontMetrics().elidedText(
                    text, Qt.TextElideMode.ElideRight, cell.width() - 3
                ))
                painter.setPen(_GRID)
                painter.drawLine(cell.right() + 1, top, cell.right() + 1, cell.bottom())
            painter.fillRect(band.left() - 1, top, 2, band.height(), _ACCENT)
        painter.end()

    def draw_id(self, painter, rect, row: int) -> None:
        """校准点保留双击编辑 ID，在数字左侧绘制单击展开标志。"""
        text = self.item(row, 7).text()
        painter.save()
        painter.setPen(_INK)
        painter.drawText(rect.adjusted(12, 0, 0, 0), Qt.AlignmentFlag.AlignCenter, text)
        x = rect.center().x() - painter.fontMetrics().horizontalAdvance(text) // 2 - 8
        painter.translate(x, rect.center().y())
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(QPen(_ACCENT, 1.7, Qt.PenStyle.SolidLine,
                            Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
        if row in self._expanded:
            painter.rotate(90)
        painter.drawPolyline(QPolygon([QPoint(-2, -4), QPoint(2, 0), QPoint(-2, 4)]))
        painter.restore()

    def _hit(self, pos: QPoint) -> tuple[int, int | None]:
        """None 表示主行，-1 表示子行留白，不应触发上方复选框。"""
        row = self.rowAt(pos.y())
        if row in self._expanded:
            cells = self._fields(row)
            if pos.y() >= cells[0].top():
                return row, next((i for i, cell in enumerate(cells) if cell.contains(pos)), -1)
        return row, None

    def _toggle_at(self, row: int, x: int) -> bool:
        return self._calibration(row) and self.columnAt(x) == 7

    def viewportEvent(self, event):
        if event.type() == QEvent.Type.ToolTip:
            row, key = self._hit(event.pos())
            if key is not None and key >= 0:
                tag_id = self._tag_id(row)
                value = self.tags.get(tag_id, RouteTag())[key]
                info = "未配置" if value is None else str(value)
                QToolTip.showText(event.globalPos(), f"航线 Tag {tag_id} · {_FIELDS[key]} · {info}\n"
                                  "同 ID 共享，实机发送航点时同步到飞机。", self)
                return True
            if key is None and self._toggle_at(row, event.pos().x()):
                QToolTip.showText(event.globalPos(), "单击展开或收起航线 Tag 参数，双击数值编辑", self)
                return True
        return super().viewportEvent(event)

    def mouseMoveEvent(self, event):
        pos = event.position().toPoint()
        row, key = self._hit(pos)
        if key is not None:
            self.viewport().setCursor(Qt.CursorShape.IBeamCursor if key >= 0 and self._editable
                                      else Qt.CursorShape.ArrowCursor)
            return
        self.viewport().setCursor(Qt.CursorShape.PointingHandCursor if self._toggle_at(row, pos.x())
                                  else Qt.CursorShape.ArrowCursor)
        super().mouseMoveEvent(event)

    def mousePressEvent(self, event):
        row, key = self._hit(event.position().toPoint())
        if key is not None:
            self.setFocus()
            self.selectRow(row)
            return
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        pos = event.position().toPoint()
        row, key = self._hit(pos)
        if key is not None:
            return
        super().mouseReleaseEvent(event)
        if (event.button() == Qt.MouseButton.LeftButton and self._toggle_at(row, pos.x())
                and self.state() != self.State.EditingState):
            self._expanded.symmetric_difference_update([row])
            self._sync_heights()
            self.scrollToItem(self.item(row, 1))

    def mouseDoubleClickEvent(self, event):
        row, key = self._hit(event.position().toPoint())
        if key is None:
            super().mouseDoubleClickEvent(event)
        elif key >= 0 and event.button() == Qt.MouseButton.LeftButton and self._editable:
            self._edit_field(row, key)

    def _edit_field(self, row: int, key: int) -> None:
        """只在编辑时创建无边框输入框。显示原值，避免回车时丢失精度。"""
        self._finish()
        self._editing = row, key, self._tag_id(row)
        value = self.tags.get(self._editing[2], RouteTag())[key]
        editor = self._editor = QLineEdit(self.viewport())
        editor.setAccessibleName(f"Tag {self._editing[2]} {_FIELDS[key]}")
        editor.setText("" if value is None else str(value))
        editor.setAlignment(Qt.AlignmentFlag.AlignCenter)
        editor.setStyleSheet("QLineEdit, QLineEdit:focus { min-height:0; padding:0; border:0;"
                             "border-radius:0; background:#e2d8f7; color:#432673; }")
        editor.installEventFilter(self)
        editor.editingFinished.connect(self._finish)
        self._move_editor()
        editor.show()
        editor.setFocus()
        editor.selectAll()

    def eventFilter(self, obj, event):
        if (obj is self._editor and event.type() == QEvent.Type.KeyPress
                and event.key() == Qt.Key.Key_Escape):
            self._finish(False)
            return True
        return super().eventFilter(obj, event)

    def _move_editor(self, *_args):
        if self._editor is not None:
            row, key, tag_id = self._editing
            if row not in self._expanded or self._tag_id(row) != tag_id:
                self._finish(False)
            else:
                self._editor.setGeometry(self._fields(row)[key])

    def _finish(self, commit=True) -> None:
        """无效值明确提示，换航线或失去编辑权时丢弃未提交输入。"""
        editor = self._editor
        if editor is None:
            return
        self._editor = None
        row, key, tag_id = self._editing
        text = editor.text().strip()
        pos = editor.mapToGlobal(editor.rect().bottomLeft())
        editor.hide()
        editor.deleteLater()
        if not commit or not self._editable or row not in self._expanded or self._tag_id(row) != tag_id:
            return
        try:
            value = float(text) if text else None
            if value is not None and (not math.isfinite(value) or (key == 4 and value <= 0)):
                raise ValueError
        except ValueError:
            QToolTip.showText(pos, "未修改。请输入有限数字，Size 必须大于 0。", self)
            return
        tag = self.tags.get(tag_id, RouteTag())
        if value == tag[key]:
            return
        tag = tag._replace(**{RouteTag._fields[key]: value})
        if tag == RouteTag():
            self.tags.pop(tag_id, None)
        else:
            self.tags[tag_id] = tag
        self.viewport().update()
        self.tag_changed.emit(tag_id)
