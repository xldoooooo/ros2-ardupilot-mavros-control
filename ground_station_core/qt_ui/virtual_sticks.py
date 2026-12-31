"""虚拟双摇杆的输入、手感和回显。仅在主窗口明确启用后输出双杆采样。"""

from __future__ import annotations

import math
from time import monotonic
from typing import NamedTuple

from PySide6.QtCore import QEvent, QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPainter, QPen, QRadialGradient
from PySide6.QtWidgets import QFrame, QHBoxLayout, QWidget

from .theme import COLORS

# 短屏将杆名、读数放在上下方向提示的两侧。
_COMPACT_HEIGHT = 248
# 杆名和读数独占一行时，圆盘上下各留出方向键和标题的高度。
_CAPTION_MARGIN = 60
# 超过此半径时，两侧已能放下大号键帽与方向文字。
_LARGE_RADIUS = 96
# 低于半个百分刻度且不足半个逻辑像素时吸附到目标，静止后停止刷新。
_SETTLED = 0.003


class StickFeel(NamedTuple):
    """两杆共用的试操参数。推杆与回中时间常数以秒为单位，Expo 为三次项比例。"""

    name: str
    hint: str
    push: float
    release: float
    expo: float


STICK_FEELS = (
    StickFeel("直接", "即时跟随，松手立即回中", 0, 0, 0),
    StickFeel("标准", "平滑推杆，快速回中，保持线性杆量", 0.080, 0.025, 0),
    StickFeel("柔和", "缓慢推杆，60% Expo 降低中心灵敏度，保留满杆行程", 0.165, 0.045, 0.60),
)


class _Stick(QWidget):
    """单杆的鼠标捕获、按键合成与圆盘反馈。屏幕坐标向右、向下为正。"""

    input_changed = Signal()

    def __init__(self, name: str, keys: str, labels: tuple[str, ...]) -> None:
        super().__init__()
        self.setAccessibleName(name)
        self.setAccessibleDescription("、".join(f"{k} {label}" for k, label in zip(keys, labels)))
        self.setMinimumSize(184, 124)
        self.keys = keys
        self._labels = labels
        self._held: set[str] = set()
        self._dragging = False
        self.feel = STICK_FEELS[0]
        self._input = QPointF()
        self._target = QPointF()
        self.offset = QPointF()
        self._timer = QTimer(self)
        self._timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._timer.setInterval(16)  # 约 60 Hz 绘制，阻尼按实际经过时间计算。
        self._timer.timeout.connect(self._advance)
        self.setMouseTracking(True)

    def reset(self) -> None:
        """终止当前手势，后续移动和按键自动重复不能重新激活它。"""
        self._dragging = False
        self._held.clear()
        self._input = QPointF()
        self.finish_response()
        self.unsetCursor()
        self.input_changed.emit()

    def finish_response(self) -> None:
        """立即消除阻尼余量，保留仍按下但正好互相抵消的按键。"""
        self._timer.stop()
        self._target = QPointF()
        self.offset = QPointF()
        self.update()

    def _set_input(self, raw: QPointF) -> None:
        """径向 Expo 保持方向和满杆，键盘与鼠标共用同一曲线。"""
        self._input = raw
        if self.feel.push == 0:
            self.offset = raw
        else:
            # 在换目标前结算上一段，避免密集鼠标事件使定时器一直等不到首帧。
            if self._timer.isActive():
                self._advance()
            scale = 1 - self.feel.expo * (1 - QPointF.dotProduct(raw, raw))
            self._target = raw * scale
            if not self._timer.isActive() and self._target != self.offset:
                self._last_tick = monotonic()
                self._timer.start()
        self.update()
        self.input_changed.emit()

    def _advance(self) -> None:
        """用一阶响应的精确时间步进，切换目标时从当前杆位连续过渡。"""
        now = monotonic()
        dt = now - self._last_tick
        self._last_tick = now
        tau = self.feel.release if self._target.isNull() else self.feel.push
        remaining = (self.offset - self._target) * math.exp(-dt / tau)
        if math.hypot(remaining.x(), remaining.y()) <= _SETTLED:
            self.offset = self._target
            self._timer.stop()
        else:
            self.offset = self._target + remaining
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
        self._set_input(QPointF(x, y) * (strength / max(1.0, math.hypot(x, y))))

    def _geometry(self) -> tuple[QPointF, float, float]:
        """命中、偏移与绘制共用圆心、底盘半径和手柄行程。"""
        # 与鼠标事件共用整数像素中心，避免按住中点时在短屏上显示偏移。
        center = QPointF(self.rect().center())
        # 两侧留出键帽和两个汉字的宽度，优先把余量给圆盘。
        margin_x = max(57, min(63, center.x() - _LARGE_RADIUS))
        if self.height() < _COMPACT_HEIGHT:
            # 上下提示换行时保持半径连续，避免拉高窗口反而缩小行程。
            vertical_limit = min(center.y() - 26, (_COMPACT_HEIGHT - 1) // 2 - _CAPTION_MARGIN)
        else:
            vertical_limit = center.y() - _CAPTION_MARGIN
        radius = min(center.x() - margin_x, vertical_limit, 164.0)
        return center, radius, radius - max(10.0, radius * 0.27)

    def _drag(self, position: QPointF) -> None:
        center, _, travel = self._geometry()
        delta = position - center
        self._set_input(delta / max(travel, math.hypot(delta.x(), delta.y())))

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
            self._dragging = False
            self.unsetCursor()
            self._set_input(QPointF())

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
        large = radius > _LARGE_RADIUS
        font = p.font()
        font.setPixelSize(14 if large else 13)

        def text(x, y, value, color, bold=False):
            font.setBold(bold)
            p.setFont(font)
            p.setPen(QColor(color))
            p.drawText(QRectF(x - 90, y - 12, 180, 24), Qt.AlignmentFlag.AlignCenter, value)

        muted = COLORS["muted"]
        cap = 22 if large else 18
        label_width = 2 * font.pixelSize()
        gap = 3
        edge = radius + 6
        y = edge + cap / 2
        for key, label, (dx, dy) in zip(self.keys, self._labels, ((0, -1), (-1, 0), (0, 1), (1, 0))):
            lit = key in self._held or (self._dragging and self.offset.x() * dx + self.offset.y() * dy > 0)
            # 左右两侧键帽朝外，上下两组按键帽和文字的总宽度居中。
            if dx:
                label_x = dx * (edge + label_width / 2)
                key_x = dx * (edge + label_width + gap + cap / 2)
            else:
                label_x = (cap + gap) / 2
                key_x = -(label_width + gap) / 2
            p.setPen(QPen(QColor(accent if lit else COLORS["border_strong"]), 1))
            p.setBrush(QColor(accent if lit else "white"))
            p.drawRoundedRect(QRectF(key_x - cap / 2, dy * y - cap / 2, cap, cap), 4, 4)
            text(key_x, dy * y, key, "white" if lit else COLORS["text"], True)
            text(label_x, dy * y, label, accent if lit else muted, lit)

        amount = f"{math.hypot(self.offset.x(), self.offset.y()):.0%}"
        raw = f"{math.hypot(self._input.x(), self._input.y()):.0%}"
        if compact:
            side = min(68, center.x() - 31)
            if self.feel.push:
                text(side, -y, f"输入 {raw}", muted)
            text(side, y, f"杆量 {amount}" if self.feel.push else amount, accent, True)
            text(-side, -y, self.accessibleName(), COLORS["text"], True)
            return
        if large:
            font.setPixelSize(15)
        caption_y = radius + (48 if large else 45)
        text(0, -caption_y, self.accessibleName(), COLORS["text"], True)
        readout = f"输入 {raw}    杆量 {amount}" if self.feel.push else f"杆量  {amount}"
        text(0, caption_y, readout, accent, True)


class VirtualSticks(QWidget):
    """两杆共用一个键盘焦点。鼠标拖动只接管所在杆，另一杆仍接受按键。"""

    sample = Signal(tuple, bool)
    deactivated = Signal()

    def __init__(self) -> None:
        super().__init__()
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setAccessibleName("虚拟双摇杆")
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
        self._live = False
        self._sent = False
        self._stream = QTimer(self)
        self._stream.setTimerType(Qt.TimerType.PreciseTimer)
        self._stream.setInterval(50)  # 20 Hz 合并两杆，机载超时窗口内允许连续多次更新。
        self._stream.timeout.connect(self._sample)
        self.left.input_changed.connect(self._input_changed)
        self.right.input_changed.connect(self._input_changed)

    def set_live(self, enabled: bool) -> None:
        """启用时丢弃试杆输入，退出时只结束正在发送的手势。"""
        self.reset()
        self._live = enabled
        if enabled:
            self.setFocus()

    def _input_changed(self) -> None:
        """首帧和回中即时处理。两杆都松开时直接制动，无需等待阻尼衰减。"""
        if not self._live:
            return
        if self.left._input.isNull() and self.right._input.isNull():
            self._stream.stop()
            # 回中已请求悬停，不能把旧杆量带入下一次快速反向推杆。
            self.left.finish_response()
            self.right.finish_response()
            if self._sent:
                self._sent = False
                self.sample.emit((0., 0., 0., 0.), False)
        elif not self._stream.isActive():
            self._stream.start()
            self._sample()

    def _sample(self) -> None:
        """屏幕向右、向下为正，机体系按前、左、上、左转为正。"""
        left, right = self.left.offset, self.right.offset
        if left.isNull() and right.isNull():
            return  # 阻尼起始时尚未产生非零杆量。
        start = not self._sent
        self._sent = True
        self.sample.emit((-right.y(), -right.x(), -left.y(), -left.x()), start)

    def reset(self) -> None:
        self.left.reset()
        self.right.reset()

    def set_feel(self, index: int) -> None:
        """切档丢弃上一档的残余输入，重新按键或拖动才会开始响应。"""
        self.reset()
        self.left.feel = self.right.feel = STICK_FEELS[index]
        self.setFocus()

    def event(self, event) -> bool:
        """在窗口快捷键解析之前保留试杆按键，忽略系统长按重复和失焦后的迟到事件。"""
        kind = event.type()
        if kind in (QEvent.Type.WindowDeactivate, QEvent.Type.FocusOut, QEvent.Type.Hide):
            self.reset()
            if kind != QEvent.Type.FocusOut and self._live:
                self.deactivated.emit()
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
