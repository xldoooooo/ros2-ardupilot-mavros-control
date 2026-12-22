"""只读航线画布。Qt 正交投影、累计航程剖面、旋转和选点不修改任务。"""

from __future__ import annotations

import math
from collections import deque
from itertools import accumulate, pairwise
from typing import TYPE_CHECKING

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPixmap, QPolygonF
from PySide6.QtWidgets import QApplication, QSizePolicy, QWidget

from ..waypoint_io import WaypointCollection

if TYPE_CHECKING:
    from correction_service.config import TagPose

# 与任务表共用蓝色选中，实测轨迹、校准点和地面标记另用线型与形状区分。
_BLUE = "#146ba7"
_TEAL = "#047964"
_AMBER = "#aa6007"
_PURPLE = "#7351ae"
_MUTED = "#516b84"
# 10 Hz 下最多保留约两分钟，定位无效或切换会话时立即清空。
_TRACE_LENGTH = 1200


def _pen(color: str, width: float = 1, style=Qt.PenStyle.SolidLine) -> QPen:
    return QPen(QColor(color), width, style, Qt.PenCapStyle.RoundCap)


def _label(painter: QPainter, center: QPointF, text: str, color: str) -> None:
    width = painter.fontMetrics().horizontalAdvance(text) + 3
    painter.setPen(QColor(color))
    painter.drawText(
        QRectF(center.x() - width / 2, center.y() - 11, width, 22),
        Qt.AlignmentFlag.AlignCenter, text,
    )


class RouteCanvas(QWidget):
    """计划连线使用独立缓存，遥测只刷新实测位置及其连续历史。"""

    point_clicked = Signal(int)
    tag_clicked = Signal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(100)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Expanding)
        self.setAccessibleName("航线预览，点击选择航点或标记，拖动旋转，滚轮缩放")
        self.points: WaypointCollection = ()
        self.distances = (0.0,)
        self.tags: dict[int, TagPose] = {}
        self.selected = self.current = -1
        self.completed = 0
        self.selected_tag = None
        self.trace = deque(maxlen=_TRACE_LENGTH)
        self.pose = None
        self._cache = None
        self._press = None
        self.centers = []
        self._tag_hits = {}
        self.set_view("3D")

    def invalidate(self) -> None:
        self._cache = None
        self.update()

    def set_view(self, mode: str) -> None:
        """重选当前视图可恢复原点、比例与相机角。"""
        self.mode = mode
        self._yaw = math.radians(23 if mode == "3D" else 0)
        self._tilt = math.radians(34 if mode == "3D" else 90)
        self._pan = QPointF()
        self._zoom = 1.0
        self.setToolTip(
            ("拖动旋转，按住 Shift 拖动平移" if mode == "3D" else "拖动平移")
            + f" · 滚轮缩放 · 点击 {mode} 复位\n虚线仅表示计划连线。重合点可重复点击切换。"
        )
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.invalidate()

    def set_route(self, points: WaypointCollection) -> None:
        """剖面按三维航段累计长度排列，垂直航段也占据横轴空间。"""
        if self.points == points:
            return
        self.points = points
        self.distances = tuple(accumulate(
            (math.dist(a[:3], b[:3]) for a, b in pairwise(points)), initial=0.0
        ))
        self.invalidate()

    def set_tags(self, tags: dict[int, TagPose]) -> None:
        if self.tags is not tags and self.tags != tags:
            self.tags = tags
            self.invalidate()

    def set_pose(self, pose: tuple | None) -> None:
        """只连接同一有效坐标系下的实测数据，不从目标值或航点反推轨迹。"""
        if self.pose == pose:
            return
        self.pose = pose
        if pose is None:
            self.trace.clear()
            self.invalidate()
            return
        if not self.trace:
            self.invalidate()
        if not self.trace or self.trace[-1] != pose[:3]:
            self.trace.append(pose[:3])
        if self.mode != "高度剖面":
            if self._cache is not None and self._zoom == 1 and self._pan.isNull():
                center = self._project(*pose[:3])
                if not self.rect().adjusted(14, 14, -14, -14).contains(center.toPoint()):
                    self._cache = None
            self.update()

    def _project(self, x: float, y: float, z: float = 0.0) -> QPointF:
        """用同一正交基向量映射航点、Tag、地面和实测轨迹。"""
        return self._origin + self._axis_x * x + self._axis_y * y + self._axis_z * z

    def _fit(self) -> tuple[float, float, float, float]:
        """绕航线旋转，以米为单位等比适配。Tag 的世界 Z 不参与任务高度投影。"""
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        self._axis_x = QPointF(c, s * math.sin(self._tilt))
        self._axis_y = QPointF(s, -c * math.sin(self._tilt))
        self._axis_z = QPointF(0, -math.cos(self._tilt) if self.mode == "3D" else 0)
        self._origin = QPointF()
        positions = [p[:3] for p in self.points]
        positions.extend((tag.x, tag.y, 0.0) for tag in self.tags.values())
        positions.extend(self.trace)
        if not positions:
            positions = [(0, 0, 0)]
        xs, ys, _ = zip(*positions)
        left, right = min(xs), max(xs)
        low, high = min(ys), max(ys)
        # 细长航线也要保留可见的地面网格，避免一条线没有参照。
        span = max(right - left, high - low, 1)
        dx = max(span * 0.035, (span * 0.24 - right + left) / 2)
        dy = max(span * 0.035, (span * 0.24 - high + low) / 2)
        bounds = left - dx, right + dx, low - dy, high + dy
        vertices = [self._project(*position) for position in positions]
        vertices.extend(self._project(x, y) for x in bounds[:2] for y in bounds[2:])
        area = QPolygonF(vertices).boundingRect()
        self._scale = self._zoom * min(
            max(1, self.width() - 70) / max(0.5, area.width()),
            max(1, self.height() - 72) / max(0.5, area.height()),
        )
        self._origin = QRectF(self.rect()).center() + self._pan - area.center() * self._scale
        self._axis_x *= self._scale
        self._axis_y *= self._scale
        self._axis_z *= self._scale
        return bounds

    def _draw_world(self, painter: QPainter) -> None:
        """地面用等间距线，俯视图保留比例尺与 ENU 朝向。"""
        x0, x1, y0, y1 = self._fit()
        empty = not (self.points or self.pose or self.tags)
        painter.setPen(_pen("#e0e9f2" if empty else "#d2dfeb"))
        count = 10
        span = max(x1 - x0, y1 - y0)
        for i in range(count + 1):
            x, y = x0 + i * span / count, y0 + i * span / count
            if x <= x1:
                painter.drawLine(self._project(x, y0), self._project(x, y1))
            if y <= y1:
                painter.drawLine(self._project(x0, y), self._project(x1, y))
        painter.drawLine(self._project(x1, y0), self._project(x1, y1))
        painter.drawLine(self._project(x0, y1), self._project(x1, y1))
        self.centers = [self._project(*point[:3]) for point in self.points]
        origin = QPointF(32, 32)
        axes = [("X", self._axis_x), ("Y", self._axis_y)]
        if self.mode == "3D":
            axes.append(("Z", self._axis_z))
        for title, axis in axes:
            unit = axis / self._scale
            painter.setPen(_pen(_MUTED, 1.4))
            painter.drawLine(origin, origin + unit * 16)
            _label(painter, origin + unit * 25, title, _MUTED)
        if self.mode == "俯视":
            step = 10 ** math.floor(math.log10(80 / self._scale))
            if step * self._scale < 16:
                step *= 5
            end = QPointF(self.width() - 15, self.height() - 10)
            start = end - QPointF(step * self._scale, 0)
            painter.setPen(_pen(_MUTED, 2))
            painter.drawLine(start, end)
            _label(painter, (start + end) / 2 - QPointF(0, 11), f"{step:g} m", _MUTED)
        if self.mode == "3D":
            for row, (point, center) in enumerate(zip(self.points, self.centers)):
                if len(self.points) > 32 and row not in (self.current, self.selected):
                    continue
                ground = self._project(point.x, point.y)
                painter.setPen(_pen("#869eb6", 1.3, Qt.PenStyle.DotLine))
                painter.drawLine(center, ground)
                painter.setPen(_pen(_MUTED, 4))
                painter.drawPoint(ground)
                if point.is_calibration and (tag := self.tags.get(point.calibration_tag_id)):
                    painter.setPen(_pen(_PURPLE, 1.6, Qt.PenStyle.DashLine))
                    painter.drawLine(center, self._project(tag.x, tag.y))

    def _draw_profile(self, painter: QPainter) -> None:
        """实测点没有与计划航程的一一映射，不向剖面塞入飞机或地面标记。"""
        self.centers = []
        if not self.points:
            return
        low = min(p.z for p in self.points)
        high = max(p.z for p in self.points)
        if high == low:
            low, high = low - 0.5, high + 0.5
        length = self.distances[-1]
        span_x = max(1, self.width() - 106)
        left = 68
        top, height = 30, max(1, self.height() - 74)
        # 允许对密集的航点放大查看。坐标轴刻度仍对应未缩放的任务值。
        origin = QPointF(left + span_x / 2, top + height / 2) + self._pan
        self.centers = [
            origin + QPointF(
                (distance / length - 0.5) * span_x if length else 0,
                ((high - point.z) / (high - low) - 0.5) * height,
            ) * self._zoom
            for point, distance in zip(self.points, self.distances)
        ]
        divisions = min(4, max(1, int(height / 28)))
        for i in range(divisions + 1):
            y = origin.y() + (i / divisions - 0.5) * height * self._zoom
            painter.setPen(_pen("#ccdce9"))
            painter.drawLine(QPointF(left - 10, y), QPointF(self.width() - 20, y))
            _label(painter, QPointF(30, y), f"{high - i / divisions * (high - low):.2f}", _MUTED)
        _label(painter, QPointF(31, 10), "Z / m", _MUTED)
        _label(painter, QPointF(self.width() / 2, self.height() - 13),
               f"三维累计航程  {length:.2f} m", _MUTED)

    def _draw_tag(self, painter: QPainter, tag: TagPose, occupied: list[QRectF]) -> None:
        """图案上方为 +X，用短线指示方向；实际边长小于可点击尺寸时放大符号。"""
        center = self._project(tag.x, tag.y)
        c, s = math.cos(tag.yaw_rad), math.sin(tag.yaw_rad)
        half = max(tag.size_m, 15 / self._scale) / 2
        dx = (self._axis_x * c + self._axis_y * s) * half
        dy = (self._axis_y * c - self._axis_x * s) * half
        corners = QPolygonF([center + dx + dy, center - dx + dy, center - dx - dy, center + dx - dy])
        painter.setPen(_pen(_PURPLE, 2))
        painter.setBrush(Qt.GlobalColor.white)
        painter.drawPolygon(corners)
        painter.setBrush(QColor(_PURPLE))
        painter.drawPolygon(QPolygonF([center + (p - center) * 0.48 for p in corners]))
        painter.drawLine(center + dx, center + dx * 1.5)
        hit = QRectF(center.x() - 11, center.y() - 11, 22, 22)
        self._tag_hits[tag.tag_id] = [hit]
        text = f"Tag {tag.tag_id}"
        width = painter.fontMetrics().horizontalAdvance(text) + 10
        active = tag.tag_id == self.selected_tag
        for delta in ((0, 21), (width / 2 + 14, 0), (-width / 2 - 14, 0), (0, -21)):
            pos = center + QPointF(*delta)
            rect = QRectF(pos.x() - width / 2, pos.y() - 10, width, 20)
            if self.rect().contains(rect.toAlignedRect()) and not any(rect.intersects(o) for o in occupied):
                painter.setBrush(QColor(_PURPLE if active else "#ffffff"))
                painter.setPen(_pen(_PURPLE if active else "#c6b4e9"))
                painter.drawRoundedRect(rect, 4, 4)
                _label(painter, pos, text, "#ffffff" if active else _PURPLE)
                self._tag_hits[tag.tag_id].append(rect)
                occupied.append(rect)
                break

    def _draw_route(self, painter: QPainter) -> None:
        """优先放置目标和选中行。密集点只画点心，缩放或选中后显示序号。"""
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.setPen(_pen(_BLUE, 2, Qt.PenStyle.DashLine))
        if self.centers:
            painter.drawPolyline(QPolygonF(self.centers))
        occupied = []
        numbered = []
        order = sorted(range(len(self.centers)), key=lambda i: (i != self.selected, i != self.current))
        for i in order:
            center = self.centers[i]
            if not self.rect().adjusted(-16, -16, 16, 16).contains(center.toPoint()):
                continue
            radius = 11 if i < 99 else 14
            rect = QRectF(center.x() - radius, center.y() - radius, 2 * radius, 2 * radius)
            if i != self.selected and any(rect.intersects(o) for o in occupied):
                painter.setPen(_pen(_TEAL if i < self.completed else _BLUE, 6))
                painter.drawPoint(center)
                continue
            occupied.append(rect.adjusted(-3, -3, 3, 3))
            numbered.append((i, center, radius))
        if self.mode != "高度剖面":
            for tag in sorted(self.tags.values(), key=lambda t: t.tag_id != self.selected_tag):
                self._draw_tag(painter, tag, occupied)
        # 文字层在实测轨迹上方绘制，避免轨迹横穿航点序号。
        self._labels = QPixmap(self._cache.size())
        self._labels.setDevicePixelRatio(self._cache.devicePixelRatio())
        self._labels.fill(Qt.GlobalColor.transparent)
        with QPainter(self._labels) as labels:
            labels.setRenderHint(QPainter.RenderHint.Antialiasing)
            font = painter.font()
            font.setWeight(QFont.Weight.DemiBold)
            labels.setFont(font)
            self._draw_labels(labels, numbered, occupied)

    def _draw_labels(self, painter: QPainter, numbered: list, occupied: list[QRectF]) -> None:
        for i, center, r in reversed(numbered):
            calibration = self.points[i].is_calibration
            color = _AMBER if calibration else _BLUE
            done = i < self.completed
            if i == self.selected:
                painter.setPen(_pen(_BLUE, 1.2, Qt.PenStyle.DashLine))
                painter.setBrush(QColor("#dfedfb"))
                painter.drawEllipse(center, r + 6, r + 6)
                if self.mode == "3D":
                    height = f"{self.points[i].z:g} m"
                    width = painter.fontMetrics().horizontalAdvance(height) + 6
                    pos = center - QPointF(0, r + 16)
                    rect = QRectF(pos.x() - width / 2, pos.y() - 9, width, 18)
                    if self.rect().contains(rect.toAlignedRect()) and not any(rect.intersects(o) for o in occupied):
                        painter.fillRect(rect, QColor("#eef5fc"))
                        _label(painter, pos, height, _BLUE)
            if i == self.current:
                painter.setPen(_pen(_BLUE, 3.2))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(center, r + 4, r + 4)
            painter.setPen(_pen(_TEAL if done else color, 2))
            painter.setBrush(QColor(_TEAL if done else _BLUE if i == self.current else "#ffffff"))
            if calibration:
                d = r + 2
                painter.drawPolygon(QPolygonF([
                    center + QPointF(0, -d), center + QPointF(d, 0),
                    center + QPointF(0, d), center + QPointF(-d, 0),
                ]))
            else:
                painter.drawEllipse(center, r, r)
            _label(painter, center, str(i + 1), "#ffffff" if done or i == self.current else "#153650")

    def _draw_heading(self, painter: QPainter) -> None:
        """飞机箭头位于最上层，使用实际任务航向。"""
        x, y, z, yaw = self.pose
        center = self._project(x, y, z)
        direction = self._axis_x * math.cos(yaw) + self._axis_y * math.sin(yaw)
        direction /= math.hypot(direction.x(), direction.y())
        normal = QPointF(-direction.y(), direction.x())
        painter.setPen(_pen("white", 1.7))
        painter.setBrush(QColor("#01557c"))
        painter.drawPolygon(QPolygonF([
            center + direction * 14, center - direction * 10 + normal * 8,
            center - direction * 6, center - direction * 10 - normal * 8,
        ]))

    def paintEvent(self, event) -> None:
        """几何、视角与选择不变时沿用缓存，避免实时重复排布标签。"""
        ratio = self.devicePixelRatioF()
        if self._cache is None or self._cache.size() != self.size() * ratio or self._cache.devicePixelRatio() != ratio:
            self._cache = QPixmap(self.size() * ratio)
            self._cache.setDevicePixelRatio(ratio)
            self._cache.fill(Qt.GlobalColor.transparent)
            self._tag_hits = {}
            with QPainter(self._cache) as painter:
                painter.setRenderHint(QPainter.RenderHint.Antialiasing)
                painter.setPen(Qt.PenStyle.NoPen)
                painter.setBrush(QColor("#f1f5f9"))
                painter.drawRoundedRect(QRectF(self.rect()), 6, 6)
                font = self.font()
                font.setPixelSize(12)
                painter.setFont(font)
                if self.mode == "高度剖面":
                    self._draw_profile(painter)
                else:
                    self._draw_world(painter)
                self._draw_route(painter)
                if not self.points and (self.mode == "高度剖面" or not (self.pose or self.tags)):
                    pos = QRectF(self.rect()).center()
                    painter.setPen(Qt.PenStyle.NoPen)
                    painter.setBrush(QColor("#f1f5f9"))
                    painter.drawRoundedRect(QRectF(pos.x()-92, pos.y()-14, 184, 28), 4, 4)
                    _label(painter, pos, "添加航点或导入 CSV 预览航线", _MUTED)
        with QPainter(self) as painter:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.drawPixmap(0, 0, self._cache)
            show_actual = self.pose and self.mode != "高度剖面"
            if show_actual and len(self.trace) > 1:
                painter.setPen(_pen(_TEAL, 2.8))
                painter.drawPolyline(QPolygonF([self._project(*point) for point in self.trace]))
            painter.drawPixmap(0, 0, self._labels)
            if show_actual:
                self._draw_heading(painter)

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.MouseButton.LeftButton:
            self._press = event.position()
            self._dragging = False
            self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseMoveEvent(self, event) -> None:
        if self._press is None:
            return
        delta = event.position() - self._press
        if not self._dragging and delta.manhattanLength() < QApplication.startDragDistance():
            return
        self._press = event.position()
        self._dragging = True
        if self.mode == "3D" and not event.modifiers() & Qt.KeyboardModifier.ShiftModifier:
            self._yaw += delta.x() / 120
            self._tilt = min(1.38, max(0.14, self._tilt - delta.y() / 140))
        else:
            self._pan += delta
        self.invalidate()

    def mouseReleaseEvent(self, event) -> None:
        """只把单击作为选点，同位置点按列表顺序循环。"""
        if self._press is None or event.button() != Qt.MouseButton.LeftButton:
            return
        self._press = None
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        if self._dragging:
            return
        pos = event.position()
        for tag_id, rects in self._tag_hits.items():
            if any(rect.contains(pos) for rect in rects[1:]):
                self.tag_clicked.emit(tag_id)
                return
        distances = [math.hypot(p.x() - pos.x(), p.y() - pos.y()) for p in self.centers]
        nearest = min(distances, default=math.inf)
        if nearest <= 16:
            rows = [i for i, d in enumerate(distances) if d < nearest + 1]
            self.point_clicked.emit(next((i for i in rows if i > self.selected), rows[0]))
            return
        for tag_id, rects in self._tag_hits.items():
            if rects[0].contains(pos):
                self.tag_clicked.emit(tag_id)
                return

    def wheelEvent(self, event) -> None:
        """围绕鼠标位置缩放，便于在密集点中选择。"""
        delta = event.angleDelta().y()
        if not delta:
            return
        zoom = max(0.25, min(20, self._zoom * (1.2 if delta > 0 else 1 / 1.2)))
        offset = event.position() - QRectF(self.rect()).center()
        self._pan = offset + (self._pan - offset) * (zoom / self._zoom)
        self._zoom = zoom
        self.invalidate()
