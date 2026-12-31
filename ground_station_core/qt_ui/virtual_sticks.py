"""虚拟双摇杆的本地试操。只绘制当前输入，不依赖飞行状态或发送接口。"""

from __future__ import annotations

import math

from PySide6.QtCore import QEvent, QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen, QRadialGradient
from PySide6.QtWidgets import QFrame, QHBoxLayout, QWidget

from .theme import COLORS

# 盘面高度不足以单列按键和杆量时，将两者放到方向标签旁。
_COMPACT_HEIGHT = 210


class _Stick(QWidget):
    """单杆的鼠标捕获、按键合成与圆盘反馈。屏幕坐标向右、向下为正。"""

    def __init__(self, name: str, keys: str, labels: tuple[str, ...]) -> None:
        super().__init__()
        self.setAccessibleName(name)
        self.setAccessibleDescription("、".join(f"{k} {label}" for k, label in zip(keys, labels)))
        self.setMinimumSize(184, 124)
        self.keys = keys
        self._labels = labels
        self._held: set[str] = set()
        self._dragging = False
        self.offset = QPointF()
        self.setMouseTracking(True)

    def reset(self) -> None:
        """终止当前手势，后续移动和按键自动重复不能重新激活它。"""
        self._dragging = False
        self._held.clear()
        self.offset = QPointF()
        self.unsetCursor()
        self.update()

    def key_change(self, key: str, pressed: bool, strength: float) -> None:
        """组合斜向按键，同轴相反输入抵消，圆周上不叠加额外杆量。"""
        if self._dragging:
            return
        if pressed:
            self._held.add(key)
        else:
            self._held.discard(key)
        up, left, down, right = (k in self._held for k in self.keys)
        x, y = right - left, down - up
        self.offset = QPointF(x, y) * (strength / max(1.0, math.hypot(x, y)))
        self.update()

    def _geometry(self) -> tuple[QPointF, float, float]:
        """命中、偏移与绘制共用圆心、底盘半径和手柄行程，短屏把键位移到方向旁。"""
        # 与鼠标事件共用整数像素中心，避免按住中点时在短屏上显示偏移。
        center = QPointF(self.rect().center())
        margin_x, margin_y = (57, 23) if self.height() < _COMPACT_HEIGHT else (46, 58)
        radius = min(center.x() - margin_x, center.y() - margin_y, 144.0)
        return center, radius, radius - max(10.0, radius * 0.27)

    def _drag(self, position: QPointF) -> None:
        center, _, travel = self._geometry()
        delta = position - center
        self.offset = delta / max(travel, math.hypot(delta.x(), delta.y()))
        self.update()

    def mousePressEvent(self, event) -> None:
        """Qt 在按下后自动捕获鼠标，拖出底盘仍按原杆计算，直到松手。"""
        center, radius, _ = self._geometry()
        delta = event.position() - center
        if event.button() != Qt.MouseButton.LeftButton or math.hypot(delta.x(), delta.y()) > radius:
            super().mousePressEvent(event)
            return
        self.parentWidget().setFocus(Qt.FocusReason.MouseFocusReason)
        self._held.clear()
        self._dragging = True
        self.setCursor(Qt.CursorShape.ClosedHandCursor)
        self._drag(event.position())

    def mouseMoveEvent(self, event) -> None:
        if self._dragging:
            if event.buttons() & Qt.MouseButton.LeftButton:
                self._drag(event.position())
            else:
                self.reset()
            return
        center, radius, _ = self._geometry()
        delta = event.position() - center
        inside = math.hypot(delta.x(), delta.y()) <= radius
        self.setCursor(Qt.CursorShape.OpenHandCursor if inside else Qt.CursorShape.ArrowCursor)

    def mouseReleaseEvent(self, event) -> None:
        if self._dragging and event.button() == Qt.MouseButton.LeftButton:
            self.reset()

    def event(self, event) -> bool:
        if event.type() == QEvent.Type.UngrabMouse and self._dragging:
            self.reset()
        return super().event(event)

    def paintEvent(self, event) -> None:
        """绘制十字底盘、满杆刻度、手柄及按键反馈。"""
        center, radius, travel = self._geometry()
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.translate(center)
        origin = QPointF()
        accent = COLORS["success"]
        active = self._dragging or bool(self._held)
        p.setPen(QPen(QColor("#dff3ee" if active else "#f3f6f5"), 4))
        p.drawEllipse(origin, radius + 2, radius + 2)
        background = QRadialGradient(origin, radius)
        background.setColorAt(0, QColor("white"))
        background.setColorAt(1, QColor("#edf9f5" if active else "#f6f9f8"))
        p.setBrush(background)
        p.setPen(QPen(QColor("#65afa0" if active else "#c9d7d4"), 1.5))
        p.drawEllipse(origin, radius, radius)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(QColor("#c3d3ce"), 1))
        p.drawLine(QPointF(-radius, 0), QPointF(radius, 0))
        p.drawLine(QPointF(0, -radius), QPointF(0, radius))
        p.setPen(QPen(QColor("#b3c9c2"), 1, Qt.PenStyle.DashLine))
        p.drawEllipse(origin, travel, travel)

        knob = self.offset * travel
        size = radius - travel
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(15, 60, 50, 32))
        p.drawEllipse(knob + QPointF(0, 2), size + 1, size + 1)
        p.setBrush(QColor("white"))
        p.drawEllipse(knob, size, size)
        p.setBrush(QColor(accent if active else "#298674"))
        p.drawEllipse(knob, size * .87, size * .87)
        p.setPen(QPen(QColor("#94d4c3"), 1.5))
        p.drawEllipse(knob, size * .49, size * .49)

        compact = self.height() < _COMPACT_HEIGHT
        large = radius >= 106
        font = p.font()
        if large:
            font.setPixelSize(16)

        def text(x, y, value, color, bold=False):
            font.setBold(bold)
            p.setFont(font)
            p.setPen(QColor(color))
            p.drawText(QRectF(x - 75, y - 12, 150, 24), Qt.AlignmentFlag.AlignCenter, value)

        muted = COLORS["muted"]
        x = radius + (30 if compact else 25)
        y = radius + (16 if large else 13)
        for key, label, (dx, dy) in zip(self.keys, self._labels, ((0, -y), (-x, 0), (0, y), (x, 0))):
            lit = key in self._held or (self._dragging and self.offset.x() * dx + self.offset.y() * dy > 0)
            text(dx, dy, f"{key} {label}" if compact else label, accent if lit else muted, lit)

        amount = f"{math.hypot(self.offset.x(), self.offset.y()):.0%}"
        if compact:
            text(65, y, amount, accent, True)
            text(-65, -y, self.accessibleName(), COLORS["text"], True)
            return
        # 充足高度时把按键排成一行，百分比与盘面分离。
        header = -radius - 43
        step = 31 if large else 26
        text(-2 * step, header, self.accessibleName(), COLORS["text"], True)
        for i, key in enumerate(self.keys):
            x = (i - .65) * step
            lit = key in self._held
            p.setPen(QPen(QColor(accent if lit else COLORS["border_strong"]), 1))
            p.setBrush(QColor(accent if lit else "white"))
            size = step - 4
            p.drawRoundedRect(QRectF(x - size / 2, header - size / 2, size, size), 4, 4)
            text(x, header, key, "white" if lit else COLORS["text"], True)
        text(0, radius + 43, f"杆量  {amount}", accent, True)


class VirtualSticks(QWidget):
    """两杆共用一个键盘焦点。鼠标拖动只接管所在杆，另一杆仍接受按键。"""

    def __init__(self) -> None:
        super().__init__()
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setAccessibleName("虚拟双摇杆试操")
        self.left = _Stick("左杆", "WASD", ("上升", "左转", "下降", "右转"))
        self.right = _Stick("右杆", "IJKL", ("前进", "左移", "后退", "右移"))
        self.strength = 0.6  # 默认按键杆量，拖动始终使用全行程。
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(0)
        row.addWidget(self.left, 1)
        divider = QFrame()
        divider.setFixedWidth(1)
        divider.setStyleSheet(f"background: {COLORS['border']}")
        row.addWidget(divider)
        row.addWidget(self.right, 1)

    def reset(self) -> None:
        self.left.reset()
        self.right.reset()

    def event(self, event) -> bool:
        """在窗口快捷键解析之前保留试杆按键，忽略系统长按重复和失焦后的迟到事件。"""
        kind = event.type()
        if kind in (QEvent.Type.WindowDeactivate, QEvent.Type.FocusOut, QEvent.Type.Hide):
            self.reset()
        elif kind in (QEvent.Type.ShortcutOverride, QEvent.Type.KeyPress, QEvent.Type.KeyRelease):
            if kind != QEvent.Type.KeyRelease and event.modifiers():
                return super().event(event)
            if Qt.Key.Key_A <= event.key() <= Qt.Key.Key_Z:
                key = chr(event.key())
                for stick in (self.left, self.right):
                    if key in stick.keys:
                        if kind != QEvent.Type.ShortcutOverride and not event.isAutoRepeat():
                            stick.key_change(key, kind == QEvent.Type.KeyPress, self.strength)
                        event.accept()
                        return True
        return super().event(event)
