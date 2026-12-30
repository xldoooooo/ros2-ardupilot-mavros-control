"""离线航线与速度时间轴。复用地面站正交相机、选点和机体图层，不接收遥测。"""

from __future__ import annotations

from itertools import pairwise

from PySide6.QtCore import QLineF, QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from ..free_flight import Preview
from .route_canvas import RouteCanvas
from .theme import COLORS
from .world_layers import draw_vehicle


def speed_color(ratio: float) -> QColor:
    """低速为蓝色，巡航为青绿。"""
    return QColor.fromHsvF(0.61 - 0.16 * min(1.0, ratio), 0.90, 0.74)


class FlightCanvas(RouteCanvas):
    """保留原始虚线作对照，轨迹和点型只在相机或航线变化时重绘。"""

    def __init__(self):
        super().__init__()
        self.preview: Preview | None = None
        self.frame = None
        self.layers["plan"] = False
        self.set_view("俯视")

    def set_preview(self, preview: Preview | None):
        self.preview = preview
        self.frame = None
        self.set_route(tuple(m.point for m in preview.marks) if preview else ())
        self.invalidate()

    def _draw_route(self, painter):
        if self.preview:
            centers = [self.camera.project(*p[:3]) for p in self.points]
            painter.setPen(QPen(QColor("#8b9fb0"), 1.6, Qt.PenStyle.DashLine))
            painter.drawLines([QLineF(a, b) for a, b in pairwise(centers)])
            # 颜色按实际峰速归一。将相同笔色的短线合批，避免长航线逐点换笔。
            groups = {}
            path = [self.camera.project(*s[1]) for s in self.preview.samples]
            for i, (a, b) in enumerate(pairwise(path)):
                speed = self.preview.samples[i][2]
                key = round(32 * speed / self.preview.peak_speed)
                groups.setdefault(key, []).append(QLineF(a, b))
            for key, lines in groups.items():
                painter.setPen(QPen(speed_color(key / 32), 4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
                painter.drawLines(lines)
            # 每条足够长的弦显示一个沿实际轨迹切线的箭头。
            for left, right in pairwise(self.preview.times):
                mid = (left + right) / 2
                if (
                    QLineF(
                        self.camera.project(*self.preview.sample(left).pose[:3]),
                        self.camera.project(*self.preview.sample(right).pose[:3]),
                    ).length()
                    < 70
                ):
                    continue
                center = self.camera.project(*self.preview.sample(mid).pose[:3])
                arrow = QLineF(
                    center, self.camera.project(*self.preview.sample(mid + 0.01 * (right - left)).pose[:3])
                )
                if arrow.length() < 0.01:
                    continue
                axis = arrow.unitVector().p2() - center
                side = QPointF(-axis.y(), axis.x())
                painter.setPen(Qt.PenStyle.NoPen)
                painter.setBrush(QColor(COLORS["text"]))
                painter.drawPolygon(
                    QPolygonF([center + axis * 7, center - axis * 5 + side * 5, center - axis * 5 - side * 5])
                )
        super()._draw_route(painter)

    def _draw_labels(self, painter, numbered, occupied):
        for i, center, radius in reversed(numbered):
            stop = self.preview.marks[i].stop
            ink = QColor(COLORS["text"] if stop else COLORS["accent"])
            if self.selected == i:
                painter.setPen(QPen(QColor("#df8526"), 2))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(center, radius + 4, radius + 4)
            painter.setPen(QPen(ink, 2))
            painter.setBrush(ink if stop else QColor("white"))
            painter.drawEllipse(center, radius, radius)
            painter.setPen(QColor("white") if stop else ink)
            painter.drawText(
                QRectF(center.x() - radius, center.y() - radius, 2 * radius, 2 * radius),
                Qt.AlignmentFlag.AlignCenter,
                str(i + 1),
            )

    def paintEvent(self, event):
        super().paintEvent(event)
        if self.frame:
            with QPainter(self) as painter:
                painter.setRenderHint(QPainter.RenderHint.Antialiasing)
                draw_vehicle(painter, self.camera, self.frame.pose, 0.0, 0.0)


class SpeedPlot(QWidget):
    """按实际秒数对齐的速度图，竖线标记各点，支持拖动定位。"""

    seek = Signal(float)

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(93)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setToolTip("点击或拖动定位时间，竖线对应航点")
        self.preview: Preview | None = None
        self.time = 0.0
        self._curve = None

    def paintEvent(self, event):
        p = self.preview
        if not p:
            return
        area = QRectF(self.rect()).adjusted(42, 12, -18, -22)
        x = lambda t: area.left() + area.width() * t / p.duration
        y = lambda v: area.bottom() - v * area.height() / p.peak_speed
        with QPainter(self) as painter:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.setPen(QColor(COLORS["border"]))
            for speed in (0.0, p.peak_speed / 2, p.peak_speed):
                painter.drawLine(QPointF(area.left(), y(speed)), QPointF(area.right(), y(speed)))
                painter.setPen(QColor(COLORS["muted"]))
                painter.drawText(QPointF(2, y(speed) + 5), f"{speed:.2f}")
                painter.setPen(QColor(COLORS["border"]))
            last = -100
            for i, t in enumerate(p.times):
                if x(t) - last < 25:
                    continue
                last = x(t)
                painter.setPen(QPen(QColor(COLORS["border_strong"]), 1, Qt.PenStyle.DashLine))
                painter.drawLine(QPointF(last, area.top()), QPointF(last, area.bottom()))
                painter.setPen(QColor(COLORS["text"] if p.marks[i].stop else COLORS["accent"]))
                painter.drawText(
                    QRectF(last - 18, area.bottom(), 36, 21), Qt.AlignmentFlag.AlignCenter, str(i + 1)
                )
            if self._curve is None or self._curve[:2] != (p, self.size()):
                curve = QPainterPath(QPointF(x(0), y(0)))
                for t, _, speed, _ in p.samples:
                    curve.lineTo(x(t), y(speed))
                self._curve = (p, self.size(), curve)
            painter.setBrush(QColor("#1909679e"))
            painter.setPen(QPen(QColor(COLORS["accent"]), 2))
            painter.drawPath(self._curve[2])
            painter.setPen(QPen(QColor("#df8526"), 2))
            painter.drawLine(QPointF(x(self.time), 2), QPointF(x(self.time), area.bottom()))
            painter.setBrush(QColor("white"))
            painter.drawEllipse(QPointF(x(self.time), y(p.sample(self.time).speed)), 4, 4)

    def mousePressEvent(self, event):
        if self.preview and event.buttons() & Qt.MouseButton.LeftButton:
            self.seek.emit(self.preview.duration * (event.position().x() - 42) / (self.width() - 60))

    mouseMoveEvent = mousePressEvent
