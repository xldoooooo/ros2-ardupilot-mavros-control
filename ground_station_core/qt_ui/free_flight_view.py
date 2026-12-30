"""离线航线与误差、速度时间轴。复用地面站正交相机、选点和机体图层，不接收遥测。"""

from __future__ import annotations

import math
from itertools import pairwise

from PySide6.QtCore import QLineF, QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from trajectory_validation.tracking import Prediction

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
        self.prediction: Prediction | None = None
        self.predicted = None
        self.amplify = False
        self.frame = None
        self.layers["plan"] = False
        self.set_view("俯视")

    def set_preview(self, preview: Preview | None, prediction: Prediction | None = None):
        self.preview = preview
        self.prediction = prediction
        self.predicted = None
        self.frame = None
        self.set_route(tuple(m.point for m in preview.marks) if preview else ())
        self.invalidate()

    def _display(self, planned, predicted):
        """放大模式只对绘图坐标应用偏差倍率。"""
        return planned + 10 * (predicted - planned) if self.amplify else predicted

    def _track(self):
        q = self.prediction
        indices = q.display_indices()
        return self._display(q.reference[indices], q.positions[indices])

    def resizeEvent(self, event):
        super().resizeEvent(event)
        # 首次布局后才有实际视口。用户手动缩放或旋转后保持其选择。
        self.fit_new_route()

    def fit_route(self):
        """额外纳入预测轨迹，避免大偏差超出视口。"""
        if not self.points:
            return
        self.camera.resize(self.size())
        self.camera.fit([*self.points, *self._track()] if self.prediction else self.points)
        self.camera.adjusted = False
        self.invalidate()

    def _draw_route(self, painter):
        if self.preview:
            centers = [self.camera.project(*p[:3]) for p in self.points]
            painter.setPen(QPen(QColor("#8b9fb0"), 1.6, Qt.PenStyle.DashLine))
            painter.drawLines([QLineF(a, b) for a, b in pairwise(centers)])
            path = [self.camera.project(*s[1]) for s in self.preview.samples]
            if self.prediction:
                q = self.prediction
                painter.setPen(QPen(QColor("#1457bc"), 5))
                painter.drawPolyline(QPolygonF(path))
                track = [self.camera.project(*pos) for pos in self._track()]
                painter.setPen(QPen(QColor("#ff921e"), 3, Qt.PenStyle.DashLine))
                painter.drawPolyline(QPolygonF(track))
                i = q.peak_index
                peak = self.camera.project(*self._display(q.reference[i], q.positions[i]))
                painter.setPen(QPen(QColor("white"), 1.5))
                painter.setBrush(QColor("#b33414"))
                painter.drawPolygon(
                    QPolygonF([peak + QPointF(x, y) for x, y in ((-7, 0), (0, 7), (7, 0), (0, -7))])
                )
            else:
                groups = {}
                for i, (a, b) in enumerate(pairwise(path)):
                    speed = self.preview.samples[i][2]
                    key = round(32 * speed / self.preview.peak_speed)
                    groups.setdefault(key, []).append(QLineF(a, b))
                for key, lines in groups.items():
                    painter.setPen(
                        QPen(speed_color(key / 32), 4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
                    )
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
                if self.predicted is not None:
                    painter.setPen(QPen(QColor("white"), 1.5))
                    painter.setBrush(QColor("#e87209"))
                    point = self._display(self.frame.pose[:3], self.predicted)
                    painter.drawEllipse(self.camera.project(*point), 5, 5)


class SpeedPlot(QWidget):
    """按实际秒数对齐的误差或速度图，竖线标记各点，支持拖动定位。"""

    seek = Signal(float)

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(93)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setToolTip("点击或拖动定位时间，竖线对应航点")
        self.preview: Preview | None = None
        self.prediction: Prediction | None = None
        self.show_error = True
        self.time = 0.0
        self._curve = None

    def paintEvent(self, event):
        p = self.preview
        if not p:
            self._curve = None
            return
        q = self.prediction if self.show_error else None
        maximum = max(0.01, 100 * q.peak) if q else p.peak_speed
        area = QRectF(self.rect()).adjusted(42, 12, -18, -22)
        x = lambda t: area.left() + area.width() * t / p.duration
        y = lambda v: area.bottom() - v * area.height() / maximum
        with QPainter(self) as painter:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.setPen(QColor(COLORS["border"]))
            for speed in (0.0, maximum / 2, maximum):
                painter.drawLine(QPointF(area.left(), y(speed)), QPointF(area.right(), y(speed)))
                painter.setPen(QColor(COLORS["muted"]))
                painter.drawText(QPointF(2, y(speed) + 5), f"{speed:.3g}")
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
            key = (p, self.size(), self.show_error)
            if self._curve is None or self._curve[0] != key:
                curve = QPainterPath(QPointF(x(0), y(0)))
                if q:
                    for i in q.display_indices():
                        curve.lineTo(x(q.times[i]), y(100 * q.errors[i]))
                else:
                    for t, _, speed, _ in p.samples:
                        curve.lineTo(x(t), y(speed))
                self._curve = (key, curve)
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.setPen(QPen(QColor("#c25205" if q else COLORS["accent"]), 2))
            painter.drawPath(self._curve[1])
            if q:
                painter.setBrush(QColor("#b33414"))
                painter.drawEllipse(QPointF(x(q.peak_time), y(100 * q.peak)), 3, 3)
            painter.setPen(QPen(QColor("#df8526"), 2))
            painter.drawLine(QPointF(x(self.time), 2), QPointF(x(self.time), area.bottom()))
            painter.setBrush(QColor("white"))
            frame = p.sample(self.time)
            value = 100 * math.dist(q.position(self.time), frame.pose[:3]) if q else frame.speed
            painter.drawEllipse(QPointF(x(self.time), y(value)), 4, 4)

    def mousePressEvent(self, event):
        if self.preview and event.buttons() & Qt.MouseButton.LeftButton:
            self.seek.emit(self.preview.duration * (event.position().x() - 42) / (self.width() - 60))

    mouseMoveEvent = mousePressEvent
