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
from .theme import BODY_FONT, COLORS, CONTROL_RADIUS

if TYPE_CHECKING:
    from correction_service.config import TagPose

# 与任务表共用蓝色选中，实测轨迹、校准点和地面标记另用线型与形状区分。
_BLUE = COLORS["accent"]
_TEAL = COLORS["success"]
_AMBER = COLORS["warning"]
_MUTED = COLORS["muted"]
_WHITE = COLORS["surface"]
# 紫色只用于独立的地面 Tag 图层，和航点的执行状态区分。
_PURPLE = "#7351ae"
_TAG_BORDER = "#c6b4e9"
# 10 Hz 下最多保留约两分钟，定位无效或切换会话时立即清空。
_TRACE_LENGTH = 1200
# 轨道相机每个逻辑像素的角度增量（rad），缩放锚点为画布中心。
_ORBIT_RATE = 0.005
_MAX_TILT = math.pi / 2 - 0.001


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
        # 高 DPI 矮屏中，图表与复位、详情入口仍需同时可见。
        self.setMinimumHeight(56)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Expanding)
        self.setAccessibleName("航线预览，点击选择航点或标记")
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
        self._button = Qt.MouseButton.NoButton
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
        self._orbit_locked = False
        hint = (
            ("左键旋转 · 中键或 Shift + 左键平移" if mode == "3D" else "左键或中键平移")
            + " · 右键上下拖动或滚轮缩放\n"
            + f"点击「复位」或「{mode}」还原视角。虚线表示计划连线，重复点击切换重合点。"
        )
        self.setToolTip(hint)
        self.setAccessibleDescription(hint)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.invalidate()

    def set_route(self, points: WaypointCollection) -> None:
        """剖面按三维航段累计长度排列，垂直航段也占据横轴空间。"""
        if self.points == points:
            return
        # 替换航线后按新范围重新定焦，避免沿用上一条航线的世界坐标中心。
        self._orbit_locked = False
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
            if self._cache is not None and not self._orbit_locked and self._zoom == 1 and self._pan.isNull():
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
        xs, ys, zs = zip(*positions)
        left, right = min(xs), max(xs)
        low, high = min(ys), max(ys)
        # 细长航线也要保留可见的地面网格，避免一条线没有参照。
        span = max(right - left, high - low, 1)
        dx = max(span * 0.035, (span * 0.24 - right + left) / 2)
        dy = max(span * 0.035, (span * 0.24 - high + low) / 2)
        bounds = left - dx, right + dx, low - dy, high + dy
        if not self._orbit_locked:
            vertices = [self._project(*position) for position in positions]
            vertices.extend(self._project(x, y) for x in bounds[:2] for y in bounds[2:])
            area = QPolygonF(vertices).boundingRect()
            margin = min(34, max(18, self.height() * 0.16))
            self._fit_scale = min(
                max(1, self.width() - 70) / max(0.5, area.width()),
                max(1, self.height() - margin * 2) / max(0.5, area.height()),
            )
            # 用包围盒中点确定深度，再将屏幕中心反投影到同一深度。
            # 开始拖动后锁定焦点和尺度，旋转时不随外接矩形反复缩放。
            self._focus = ((left + right) / 2, (low + high) / 2, (min(zs) + max(zs)) / 2)
            self._move_focus(self._project(*self._focus) - area.center(), 1.0)
        self._scale = self._zoom * self._fit_scale
        self._origin = QRectF(self.rect()).center() + self._pan - self._project(*self._focus) * self._scale
        self._axis_x *= self._scale
        self._axis_y *= self._scale
        self._axis_z *= self._scale
        return bounds

    def _move_focus(self, delta: QPointF, scale: float) -> None:
        """按正交投影基向量将屏幕平移量换算为任务系焦点偏移。"""
        self._focus = tuple(
            value - QPointF.dotProduct(delta, axis) / (scale * scale)
            for value, axis in zip(self._focus, (self._axis_x, self._axis_y, self._axis_z))
        )

    def _draw_world(self, painter: QPainter) -> None:
        """地面用等间距线，俯视图保留比例尺与 ENU 朝向。"""
        x0, x1, y0, y1 = self._fit()
        self.centers = [self._project(*point[:3]) for point in self.points]
        if not (self.points or self.pose or self.tags):
            return
        painter.setPen(_pen(COLORS["border"]))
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
        self._draw_axes(painter)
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
                painter.setPen(_pen(COLORS["disabled"], 1.3, Qt.PenStyle.DotLine))
                painter.drawLine(center, ground)
                painter.setPen(_pen(_MUTED, 4))
                painter.drawPoint(ground)
                if point.is_calibration and (tag := self.tags.get(point.calibration_tag_id)):
                    painter.setPen(_pen(_PURPLE, 1.6, Qt.PenStyle.DashLine))
                    painter.drawLine(center, self._project(tag.x, tag.y))

    def _draw_axes(self, painter: QPainter) -> None:
        """显示任务坐标方向，投影接近平行时错开字母。"""
        extent = min(27, self.height() / 2 - 10)
        origin = QPointF(34, extent + 10)
        axes = (("X", self._axis_x, _MUTED), ("Y", self._axis_y, _TEAL), ("Z", self._axis_z, _BLUE))
        anchors = []
        for title, axis, color in axes:
            length = math.hypot(axis.x(), axis.y())
            if length < self._scale * 0.08:
                continue
            unit = axis / length
            painter.setPen(_pen(color, 1.6))
            painter.drawLine(origin, origin + unit * (extent - 10))
            normal = QPointF(-unit.y(), unit.x())
            for offset in (0, 14, -14, 22, -22):
                label = origin + unit * extent + normal * offset
                if not self.rect().adjusted(6, 9, -6, -9).contains(label.toPoint()):
                    continue
                if any(abs(p.x() - label.x()) < 13 and abs(p.y() - label.y()) < 16 for p in anchors):
                    continue
                anchors.append(label)
                _label(painter, label, title, color)
                break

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
        metrics = painter.fontMetrics()
        short = self.height() < 110
        unit = " m" if short else ""
        tick_width = max(metrics.horizontalAdvance(f"{value:.2f}{unit}") for value in (low, high))
        left = max(68, tick_width + 24)
        span_x = max(1, self.width() - left - 38)
        top = 18 if short else 30
        height = max(1, self.height() - top - (18 if short else 44))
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
            painter.setPen(_pen(COLORS["border"]))
            painter.drawLine(QPointF(left - 10, y), QPointF(self.width() - 20, y))
            tick = f"{high - i / divisions * (high - low):.2f}"
            _label(painter, QPointF((left - 10) / 2, y), tick + unit, _MUTED)
        if not short:
            _label(painter, QPointF((left - 10) / 2, 10), "Z / m", _MUTED)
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
        painter.setBrush(QColor(_WHITE))
        painter.drawPolygon(corners)
        painter.setBrush(QColor(_PURPLE))
        painter.drawPolygon(QPolygonF([center + (p - center) * 0.48 for p in corners]))
        painter.drawLine(center + dx, center + dx * 1.5)
        hit = QRectF(center.x() - 11, center.y() - 11, 22, 22)
        self._tag_hits[tag.tag_id] = [hit]
        text = f"Tag {tag.tag_id}"
        width = painter.fontMetrics().horizontalAdvance(text) + 10
        active = tag.tag_id == self.selected_tag
        # 同一投影上叠有高度不同的航点时，再尝试放在标记外圈之外。
        near, far = width / 2 + 14, width / 2 + 28
        for delta in ((0, 21), (near, 0), (-near, 0), (0, -21), (far, 0), (-far, 0), (0, 37), (0, -37)):
            pos = center + QPointF(*delta)
            rect = QRectF(pos.x() - width / 2, pos.y() - 10, width, 20)
            if self.rect().contains(rect.toAlignedRect()) and not any(rect.intersects(o) for o in occupied):
                painter.setBrush(QColor(_PURPLE if active else _WHITE))
                painter.setPen(_pen(_PURPLE if active else _TAG_BORDER))
                painter.drawRoundedRect(rect, CONTROL_RADIUS, CONTROL_RADIUS)
                _label(painter, pos, text, _WHITE if active else _PURPLE)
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
        # 目标先占位、最后绘制。俯视垂直航段时，选中的旧点不能遮住目标。
        order = sorted(range(len(self.centers)), key=lambda i: (i != self.current, i != self.selected))
        for i in order:
            center = self.centers[i]
            if not self.rect().adjusted(-16, -16, 16, 16).contains(center.toPoint()):
                continue
            radius = 11 if i < 99 else 14
            rect = QRectF(center.x() - radius, center.y() - radius, 2 * radius, 2 * radius)
            if any(rect.intersects(o) for o in occupied):
                painter.setPen(_pen(_TEAL if i < self.completed else _BLUE, 6))
                painter.drawPoint(center)
                continue
            occupied.append(rect.adjusted(-3, -3, 3, 3))
            numbered.append((i, center, radius))
        # 文字层在实测轨迹上方绘制，先保留选中旁注的位置再排布 Tag。
        self._labels = QPixmap(self._cache.size())
        self._labels.setDevicePixelRatio(self._cache.devicePixelRatio())
        self._labels.fill(Qt.GlobalColor.transparent)
        with QPainter(self._labels) as labels:
            labels.setRenderHint(QPainter.RenderHint.Antialiasing)
            font = painter.font()
            font.setWeight(QFont.Weight.DemiBold)
            labels.setFont(font)
            self._draw_labels(labels, numbered, occupied)
        if self.mode != "高度剖面":
            for tag in sorted(self.tags.values(), key=lambda t: t.tag_id != self.selected_tag):
                self._draw_tag(painter, tag, occupied)

    def _draw_labels(self, painter: QPainter, numbered: list, occupied: list[QRectF]) -> None:
        if (0 <= self.selected < len(self.centers)
                and self.rect().contains(self.centers[self.selected].toPoint())
                and not any(i == self.selected for i, _, _ in numbered)):
            # 选中点与目标冲突时保留原位置的虚线外圈和旁注，目标编号始终在前。
            pos = self.centers[self.selected]
            painter.setPen(_pen(_BLUE, 1.5, Qt.PenStyle.DashLine))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawEllipse(pos, 21, 21)
            occupied.append(QRectF(pos.x() - 22, pos.y() - 22, 44, 44))
            text = f"选中 {self.selected + 1}"
            width = painter.fontMetrics().horizontalAdvance(text) + 10
            for delta in ((0, -34), (0, 34), (width / 2 + 24, 0), (-width / 2 - 24, 0)):
                anchor = pos + QPointF(*delta)
                rect = QRectF(anchor.x() - width / 2, anchor.y() - 10, width, 20)
                if self.rect().contains(rect.toAlignedRect()) and not any(rect.intersects(o) for o in occupied):
                    painter.setPen(Qt.PenStyle.NoPen)
                    painter.setBrush(QColor(COLORS["accent_soft"]))
                    painter.drawRoundedRect(rect, CONTROL_RADIUS, CONTROL_RADIUS)
                    _label(painter, anchor, text, _BLUE)
                    occupied.append(rect)
                    break
        for i, center, r in reversed(numbered):
            calibration = self.points[i].is_calibration
            color = _AMBER if calibration else _BLUE
            done = i < self.completed and i != self.current
            if i == self.selected:
                painter.setPen(_pen(_BLUE, 1.2, Qt.PenStyle.DashLine))
                painter.setBrush(QColor(COLORS["accent_soft"]))
                painter.drawEllipse(center, r + 6, r + 6)
                if self.mode == "3D":
                    height = f"{self.points[i].z:g} m"
                    width = painter.fontMetrics().horizontalAdvance(height) + 6
                    pos = center - QPointF(0, r + 16)
                    rect = QRectF(pos.x() - width / 2, pos.y() - 9, width, 18)
                    if self.rect().contains(rect.toAlignedRect()) and not any(rect.intersects(o) for o in occupied):
                        painter.fillRect(rect, QColor(COLORS["surface_alt"]))
                        _label(painter, pos, height, _BLUE)
                        occupied.append(rect)
            if i == self.current:
                painter.setPen(_pen(_BLUE, 3.2))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(center, r + 4, r + 4)
            painter.setPen(_pen(_TEAL if done else color, 2))
            painter.setBrush(QColor(_TEAL if done else _BLUE if i == self.current else _WHITE))
            if calibration:
                d = r + 2
                painter.drawPolygon(QPolygonF([
                    center + QPointF(0, -d), center + QPointF(d, 0),
                    center + QPointF(0, d), center + QPointF(-d, 0),
                ]))
            else:
                painter.drawEllipse(center, r, r)
            _label(painter, center, str(i + 1), _WHITE if done or i == self.current else COLORS["text"])

    def _draw_heading(self, painter: QPainter) -> None:
        """飞机箭头位于最上层，使用实际任务航向。"""
        x, y, z, yaw = self.pose
        center = self._project(x, y, z)
        direction = self._axis_x * math.cos(yaw) + self._axis_y * math.sin(yaw)
        length = math.hypot(direction.x(), direction.y())
        ring = 0
        if 0 <= self.current < len(self.centers):
            offset = self.centers[self.current] - center
            distance = math.hypot(offset.x(), offset.y())
            if distance < 22:
                # 用真实位姿作为航向环圆心，偏离目标时给编号留出完整空间。
                ring = max(19, 12 + distance)
                painter.setPen(_pen(_TEAL, 2))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(center, ring, ring)
        if length < self._scale * 1e-6:
            # 水平视角正对机头时航向没有可见投影。
            if not ring:
                painter.setPen(_pen(_TEAL, 7))
                painter.drawPoint(center)
            return
        direction /= length
        normal = QPointF(-direction.y(), direction.x())
        if ring:
            painter.setBrush(QColor(_TEAL))
            base = center + direction * (ring - 2)
            painter.drawPolygon(QPolygonF([base + direction * 10, base + normal * 5, base - normal * 5]))
            return
        painter.setPen(_pen(_WHITE, 1.7))
        painter.setBrush(QColor(COLORS["accent_hover"]))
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
                painter.setBrush(QColor(COLORS["surface_alt"]))
                painter.drawRoundedRect(QRectF(self.rect()), CONTROL_RADIUS, CONTROL_RADIUS)
                font = self.font()
                font.setPixelSize(BODY_FONT)
                painter.setFont(font)
                if self.mode == "高度剖面":
                    self._draw_profile(painter)
                else:
                    self._draw_world(painter)
                self._draw_route(painter)
                if not self.points and (self.mode == "高度剖面" or not (self.pose or self.tags)):
                    pos = QRectF(self.rect()).center()
                    _label(painter, pos - QPointF(0, 11), "添加航点或导入 CSV 预览航线", COLORS["text"])
                    hint = "左键旋转 · 中键平移" if self.mode == "3D" else "拖动平移"
                    _label(painter, pos + QPointF(0, 11), f"{hint} · 右键或滚轮缩放", _MUTED)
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
        """以第一次按下的按钮确定手势，忽略拖动中的其他按钮。"""
        buttons = Qt.MouseButton
        valid = (buttons.LeftButton, buttons.MiddleButton, buttons.RightButton)
        if self._press is not None or event.button() not in valid:
            return
        self._button = event.button()
        self._press = event.position()
        self._dragging = False
        cursor = Qt.CursorShape.SizeVerCursor if self._button == buttons.RightButton else Qt.CursorShape.ClosedHandCursor
        self.setCursor(cursor)

    def _zoom_by(self, amount: float, anchor: QPointF) -> None:
        """3D 沿轨道焦点缩放，平面视图围绕鼠标缩放。"""
        factor = math.exp(max(-5.0, min(5.0, amount)))
        zoom = max(0.25, min(20, self._zoom * factor))
        if self.mode != "3D":
            offset = anchor - QRectF(self.rect()).center()
            self._pan = offset + (self._pan - offset) * (zoom / self._zoom)
        self._zoom = zoom

    def _lock_orbit(self) -> None:
        """用户开始操作后，保持绕同一个空间焦点旋转，直到视图复位。"""
        if self.mode == "3D" and not self._orbit_locked:
            if self._cache is None:
                self._fit()
            self._orbit_locked = True

    def mouseMoveEvent(self, event) -> None:
        """左键绕焦点旋转，中键或 Shift+左键平移，右键上推放大。"""
        if self._press is None:
            return
        delta = event.position() - self._press
        if not self._dragging and delta.manhattanLength() < QApplication.startDragDistance():
            return
        self._press = event.position()
        self._dragging = True
        self._lock_orbit()
        if self._button == Qt.MouseButton.RightButton:
            self._zoom_by(-delta.y() * 0.01, event.position())
        elif self.mode != "3D":
            self._pan += delta
        elif self._button == Qt.MouseButton.MiddleButton or event.modifiers() & Qt.KeyboardModifier.ShiftModifier:
            self._move_focus(delta, self._scale)
        else:
            self._yaw -= delta.x() * _ORBIT_RATE
            self._tilt = min(_MAX_TILT, max(-_MAX_TILT, self._tilt + delta.y() * _ORBIT_RATE))
        self.invalidate()

    def mouseReleaseEvent(self, event) -> None:
        """只把单击作为选点，同位置点按列表顺序循环。"""
        if self._press is None or event.button() != self._button:
            return
        self._press = None
        self._button = Qt.MouseButton.NoButton
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        if self._dragging or event.button() != Qt.MouseButton.LeftButton:
            return
        pos = event.position()
        for tag_id, rects in self._tag_hits.items():
            if any(rect.contains(pos) for rect in rects[1:]):
                self.tag_clicked.emit(tag_id)
                return
        distances = [math.hypot(p.x() - pos.x(), p.y() - pos.y()) for p in self.centers]
        nearest = min(distances, default=math.inf)
        if nearest <= 16:
            # 同一点附近几像素内的短航段也允许连续点击切换，避免只能点到外层编号。
            rows = [i for i, d in enumerate(distances) if d <= min(16, nearest + 4)]
            self.point_clicked.emit(next((i for i in rows if i > self.selected), rows[0]))
            return
        for tag_id, rects in self._tag_hits.items():
            if rects[0].contains(pos):
                self.tag_clicked.emit(tag_id)
                return

    def wheelEvent(self, event) -> None:
        """兼容滚轮和高分辨率触摸板，向前滚动放大。"""
        delta = event.angleDelta().y() or event.pixelDelta().y()
        if not delta:
            event.ignore()
            return
        self._lock_orbit()
        self._zoom_by(delta * 0.001, event.position())
        event.accept()
        self.invalidate()
