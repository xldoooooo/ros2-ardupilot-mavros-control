"""航线预览的米制正交相机与地面。只有明确的相机操作能改变观察中心或比例。"""

from __future__ import annotations

import math
from collections.abc import Sequence

from PySide6.QtCore import QLineF, QPointF, QSize
from PySide6.QtGui import QColor, QPainter, QPen

from .theme import COLORS

# 按首次可用宽度设置约 12 米视场。后续窗口尺寸变化只扩大或裁去视野边缘。
_INITIAL_SPAN = 12.0
# 轨道相机每个逻辑像素对应的旋转角度（弧度）。
_ORBIT_RATE = 0.005
# 侧视时地面沿纵向压缩，间距不足两像素的网格无法分辨。
_MIN_GRID_PIXELS = 2
# 初始主格 1 m，细分为五格。以逻辑像素为单位，仅在主动缩放后换挡。
_MINOR_COUNT = 5


def _grid_step(scale: float) -> float:
    """使用 1、2、5 系列刻度，使主格保持在容易辨识的范围内。"""
    base = 10 ** math.floor(math.log10(48 / scale))
    return min((base, 2 * base, 5 * base, 10 * base), key=lambda step: abs(scale * step - 48))


class WorldCamera:
    """独立保存一个世界视图的焦点、方向和每米逻辑像素数。"""

    def __init__(self, overhead: bool) -> None:
        self.overhead = overhead
        self.center = QPointF()
        self.reset()

    def _initial_scale(self) -> float:
        return self.center.x() * 2 / _INITIAL_SPAN

    def reset(self) -> None:
        self.yaw = math.radians(0 if self.overhead else 23)
        self.tilt = math.radians(90 if self.overhead else 34)
        self.scale = self._initial_scale()
        self.focus = (0.0, 0.0, 0.0)
        self.adjusted = False
        self.grid_step = 1.0
        self._basis()

    def resize(self, size: QSize) -> None:
        self.center = QPointF(max(1, size.width()) / 2, max(1, size.height()) / 2)
        if not self.scale:
            self.scale = self._initial_scale()
            self._basis()

    def _basis(self) -> None:
        """ENU 世界坐标的屏幕基向量，Y 轴朝上、俯视忽略高度。"""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        pitch = math.sin(self.tilt)
        self._grid_pixels = self.scale * self.grid_step * abs(pitch)
        self.x_axis = QPointF(c, s * pitch) * self.scale
        self.y_axis = QPointF(s, -c * pitch) * self.scale
        self.z_axis = QPointF(0, 0 if self.overhead else -math.cos(self.tilt) * self.scale)

    def project(self, x: float, y: float, z: float = 0.0) -> QPointF:
        fx, fy, fz = self.focus
        return self.center + self.x_axis * (x - fx) + self.y_axis * (y - fy) + self.z_axis * (z - fz)

    def ground_at(self, pos: QPointF) -> tuple[float, float, float] | None:
        """反解 Z=0 交点。接近平视时避免除零或拾取到极远处。"""
        if self._grid_pixels < _MIN_GRID_PIXELS:
            return None
        delta = pos - self.project(0, 0)
        x, y = self.x_axis, self.y_axis
        det = x.x() * y.y() - x.y() * y.x()
        return (
            (delta.x() * y.y() - delta.y() * y.x()) / det,
            (delta.y() * x.x() - delta.x() * x.y()) / det,
            0.0,
        )

    def orbit(self, delta: QPointF) -> None:
        """保留空间焦点和尺度，向左拖动时从俯视方向看顺时针旋转。"""
        self.yaw -= delta.x() * _ORBIT_RATE
        self.tilt += delta.y() * _ORBIT_RATE
        self.adjusted = True
        self._basis()

    def pan(self, delta: QPointF) -> None:
        """将屏幕位移沿相机正交基反投影，移动焦点而不改变观察深度。"""
        self.focus = tuple(
            value - QPointF.dotProduct(delta, axis) / self.scale**2
            for value, axis in zip(self.focus, (self.x_axis, self.y_axis, self.z_axis))
        )
        self.adjusted = True

    def _set_scale(self, scale: float) -> None:
        # 仅限制数值极端范围，防止连续滚轮导致投影失去精度。
        self.scale = max(1e-5, min(1e5, scale))
        if not 24 <= self.scale * self.grid_step <= 90:
            self.grid_step = _grid_step(self.scale)
        self.adjusted = True
        self._basis()

    def zoom(self, factor: float, anchor: QPointF) -> None:
        """补偿以视口中心缩放造成的光标漂移，同一射线上的点都保持不动。"""
        old = self.scale
        self._set_scale(old * factor)
        self.pan((anchor - self.center) * (1 - self.scale / old))

    def fit(self, points: Sequence) -> None:
        """只对航点的实际投影取包围盒，排除标记、飞机、历史和地面网格。"""
        if not points:
            return
        self.focus = tuple(sum(p[i] for p in points) / len(points) for i in range(3))
        self.adjusted = True
        if len(points) == 1:
            return
        projected = [self.project(*p[:3]) for p in points]
        xs, ys = [p.x() for p in projected], [p.y() for p in projected]
        width, height = (max(xs) - min(xs)) / self.scale, (max(ys) - min(ys)) / self.scale
        self.pan(self.center - QPointF((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2))
        if width or height:
            # 为端点编号、投影线和角落辅助信息留白。窄窗压缩边距以保留可用视场。
            w, h = self.center.x() * 2, self.center.y() * 2
            pad_x = min(90, w * 0.14)
            pad_y = min(58, max(20, h * 0.14))
            self._set_scale(min(
                max(1, w - pad_x * 2) / max(0.5, width),
                max(1, h - pad_y * 2) / max(0.5, height),
            ))

    def draw_grid(self, painter: QPainter, margin: int = 0) -> None:
        """网格固定在世界原点。只绘制当前视口四角在地面上覆盖的整数格。"""
        corners = []
        for x in (-margin, self.center.x() * 2 + margin):
            for y in (-margin, self.center.y() * 2 + margin):
                corner = self.ground_at(QPointF(x, y))
                if corner is None:
                    return
                corners.append(corner)
        xs, ys, _ = zip(*corners)
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(ys), max(ys)
        minor, major = [], []
        divisions = _MINOR_COUNT if self._grid_pixels >= _MIN_GRID_PIXELS * _MINOR_COUNT else 1
        step = self.grid_step / divisions
        for i in range(math.floor(x0 / step), math.ceil(x1 / step) + 1):
            bucket = minor if i % divisions else major
            bucket.append(QLineF(self.project(i * step, y0), self.project(i * step, y1)))
        for i in range(math.floor(y0 / step), math.ceil(y1 / step) + 1):
            bucket = minor if i % divisions else major
            bucket.append(QLineF(self.project(x0, i * step), self.project(x1, i * step)))
        painter.setPen(QPen(QColor("#e4ebf2"), 0.7))
        painter.drawLines(minor)
        painter.setPen(QPen(QColor("#cbd9e6"), 1))
        painter.drawLines(major)
        painter.setPen(QPen(QColor("#cb9b8f"), 1.2))
        painter.drawLine(self.project(x0, 0), self.project(x1, 0))
        painter.setPen(QPen(QColor("#74ac9f"), 1.2))
        painter.drawLine(self.project(0, y0), self.project(0, y1))
        origin = self.project(0, 0)
        painter.setPen(QPen(QColor(COLORS["muted"]), 1.4))
        painter.setBrush(QColor(COLORS["surface"]))
        painter.drawEllipse(origin, 4, 4)
