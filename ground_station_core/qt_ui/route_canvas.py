"""只读航线画布。Qt 正交投影、累计航程剖面、旋转和选点不修改任务。"""

from __future__ import annotations

import math
from collections import deque
from itertools import accumulate, pairwise
from time import monotonic
from typing import TYPE_CHECKING

from PySide6.QtCore import QLineF, QPointF, QRect, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import (
    QColor,
    QFont,
    QPainter,
    QPen,
    QPicture,
    QPixmap,
    QPolygonF,
    QRegion,
    QStaticText,
)
from PySide6.QtWidgets import QApplication, QSizePolicy, QWidget

from ..waypoint_io import WaypointCollection
from .theme import BODY_FONT, COLORS, CONTROL_RADIUS, ENVIRONMENT_THEMES
from .world_camera import WorldCamera
from .world_layers import draw_cloud, draw_cylinders, draw_track, draw_vehicle

if TYPE_CHECKING:
    from correction_service.config import TagPose

    from .preview_scene import SceneFrame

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
# 长航迹缓存已通过的部分，末尾保留足够的点供整个播放队列插值。
_RASTER_TRACE_MIN = 256
_SAMPLE_COUNT = 6
# 10 Hz 状态留一帧和约两次绘制的抖动余量。只插值，不预测机体位置。
_PLAYBACK_DELAY = 0.135
_MAX_SAMPLE_GAP = 0.3
_FRAME_MS = 16
# 跟随相机只做平移，底图为视口四周预留少量平移空间。
_MAP_MARGIN = 80
# 单个刷新周期内相隔两米以上视为坐标跳变，仅影响绘制过渡。
_MAX_BLEND_DISTANCE = 2.0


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

    before_frame = Signal()
    point_clicked = Signal(int)
    tag_clicked = Signal(int)
    follow_changed = Signal(bool)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(56)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Expanding)
        self.setAccessibleName("航线预览，点击选择航点或标记")
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.setMouseTracking(True)
        self.points: WaypointCollection = ()
        self.distances = (0.0,)
        self.tags: dict[int, TagPose] = {}
        self.tags_aligned = False
        self.selected = self.current = -1
        self.completed = 0
        self.selected_tag = None
        self.trace = deque(maxlen=_TRACE_LENGTH)
        self.pose = None
        self.roll = self.pitch = 0.0
        self._display_pose = None
        self._samples: deque[tuple[float, tuple]] = deque(maxlen=_SAMPLE_COUNT)
        self._received = 0.0
        self._stamp_ns = 0
        self._motion = QTimer(self)
        self._motion.setTimerType(Qt.TimerType.PreciseTimer)
        self._motion.setInterval(_FRAME_MS)
        self._motion.timeout.connect(self._advance_motion)
        self.scene: SceneFrame | None = None
        self.layers = {
            "grid": True, "plan": True, "history": True,
            "obstacles": True, "avoidance": True, "tags": True, "cloud": False,
        }
        self.following = False
        self._cameras = {"3D": WorldCamera(False), "俯视": WorldCamera(True)}
        self._profile_zoom = 1.0
        self._profile_pan = QPointF()
        self._background = QColor(COLORS["surface_alt"])
        self._watermark = None
        self._watermark_color = QColor("#677684")
        self._watermark_color.setAlpha(100)
        self._cache = None
        self._map = self._grid = None
        self._history = self._trail = None
        self._press = None
        self._button = Qt.MouseButton.NoButton
        self._hover_row = -1
        self.centers = []
        self._tag_hits = {}
        self._edge_hits = []
        self._height_hint = None
        self.set_view("3D")

    @property
    def interacting(self) -> bool:
        return self._press is not None

    @property
    def _scale(self) -> float:
        return self.camera.scale

    def invalidate(self) -> None:
        self._cache = self._map = self._grid = None
        self._history = self._trail = None
        self.update()

    def set_environment(self, mode: str) -> None:
        """水印在底图上单独绘制，切换会话无须重建网格和航迹缓存。"""
        text = ENVIRONMENT_THEMES[mode].watermark
        self._watermark = QStaticText(text) if text else None
        self._watermark_font = self.font()
        self._watermark_font.setPixelSize(17)
        self._watermark_font.setBold(True)
        if self._watermark is not None:
            self._watermark.prepare(font=self._watermark_font)
        self.update()

    def set_view(self, mode: str) -> None:
        """切换独立视角。重复点击不复位，避免丢失已调好的观察中心。"""
        self.mode = mode
        if mode == "高度剖面":
            self.set_follow(False)
            self._finish_motion()
            controls = "左键或中键平移"
        else:
            self.camera = self._cameras[mode]
            if self.isVisible():
                self.camera.resize(self.size())
            if self.following:
                self.locate_vehicle()
            controls = "左键旋转 · 中键或 Shift + 左键平移" if mode == "3D" else "左键或中键平移"
            controls += " · 双击航点或地面居中"
        self._hint = (
            controls + "\n滚轮围绕光标缩放 · 右键上下拖动缩放 · 画布聚焦时空格复位"
            + "\n悬停查看航点信息，单击选点，重复点击切换重合点"
        )
        self.setAccessibleDescription(self._hint)
        self._clear_hover()
        self.invalidate()

    def resizeEvent(self, event) -> None:
        """视口尺寸只影响可见范围，保持已建立的世界相机不变。"""
        super().resizeEvent(event)
        if self.mode != "高度剖面":
            self.camera.resize(event.size())
        self.invalidate()

    def reset_view(self) -> None:
        """复位当前视角，其他视角及任务数据不受影响。"""
        self.set_follow(False)
        if self.mode == "高度剖面":
            self._profile_zoom = 1.0
            self._profile_pan = QPointF()
        else:
            self.camera.resize(self.size())
            self.camera.reset()
        self.invalidate()

    def fit_route(self) -> None:
        """仅将当前航线纳入视野，不改变三维观察角度。"""
        if not self.points:
            return
        if self.mode == "高度剖面":
            self.reset_view()
            return
        self.set_follow(False)
        self.camera.resize(self.size())
        self.camera.fit(self.points)
        self.invalidate()

    def fit_new_route(self) -> None:
        """仅供显式导入时调用，不打断跟随、拖动或已调整的视角。"""
        if self.mode == "高度剖面" or self.interacting or self.following or self.camera.adjusted:
            return
        self.fit_route()
        self.camera.adjusted = False

    def locate_vehicle(self) -> None:
        """只居中有效飞机坐标，保留尺度、俯仰和方位角。"""
        if self._display_pose is not None and self.mode != "高度剖面":
            self.camera.focus = self._display_pose[:3]
            self.camera.adjusted = True
            self.invalidate()

    def set_follow(self, enabled: bool) -> None:
        """跟随只平移，控制权和任务状态与这个开关无关。"""
        enabled = enabled and self.pose is not None and self.mode != "高度剖面"
        if self.following == enabled:
            return
        self.following = enabled
        if enabled:
            self.locate_vehicle()
        else:
            self.invalidate()
        self.follow_changed.emit(enabled)

    def set_layer(self, name: str, enabled: bool) -> None:
        if self.layers[name] != enabled:
            self.layers[name] = enabled
            self.invalidate()

    def set_route(self, points: WaypointCollection) -> None:
        """剖面按三维航段长度排列。世界视角不因增删改、清空或切表而移动。"""
        if self.points == points:
            return
        self.points = points
        self.centers = []
        self.distances = tuple(accumulate(
            (math.dist(a[:3], b[:3]) for a, b in pairwise(points)), initial=0.0
        ))
        self._clear_hover()
        self.invalidate()

    def set_tags(self, tags: dict[int, TagPose], *, aligned: bool) -> None:
        """同一标记表的对齐状态也会变化，须一起刷新底图与关联线。"""
        if self.tags_aligned != aligned or self.tags != tags:
            self.tags = tags
            self.tags_aligned = aligned
            self.invalidate()

    def set_scene(self, scene: SceneFrame | None) -> None:
        """静态障碍与点云进入底图缓存，路径独立更新。"""
        old = self.scene
        if old == scene:
            return
        self.scene = scene
        if old is None or scene is None or (
            self.layers["obstacles"] and old.obstacles != scene.obstacles
        ) or (self.layers["cloud"] and old.cloud != scene.cloud):
            # 场景变化不影响跟随底图的米制网格或实测航迹。
            self._cache = self._map = None
            self.update()
        elif self.layers["avoidance"] and old.path != scene.path:
            self.update()

    def set_pose(
        self, pose: tuple | None, roll: float = 0.0, pitch: float = 0.0, *, smooth: bool = False,
        received: float | None = None, stamp_ns: int = 0,
    ) -> None:
        """实测值立即生效。仅显示层按源时间差播放，不比较两台主机的绝对时钟。"""
        if pose is not None and not all(math.isfinite(v) for v in (*pose, roll, pitch)):
            pose = None
        previous = self.pose
        self.pose, self.roll, self.pitch = pose, roll, pitch
        if pose is None:
            self.trace.clear()
            self._history = self._trail = None
            self.set_follow(False)
        elif not self.trace or self.trace[-1] != pose[:3]:
            if len(self.trace) == _TRACE_LENGTH and self.layers["history"] and not self.following:
                # 滚动历史窗口时同步抹去最早的一段。
                self.update(self._segment_bounds(self.trace[0], self.trace[1], 5))
            self.trace.append(pose[:3])
            self._history = None

        target = (*pose, roll, pitch) if pose else None
        if not (smooth and pose and self.isVisible() and self.mode != "高度剖面"):
            self._samples.clear()
            self._motion.stop()
            self._show_pose(target)
            return

        now = monotonic() if received is None else received
        gap = now - self._received
        interval = (stamp_ns - self._stamp_ns) * 1e-9 if stamp_ns and self._stamp_ns else gap
        self._received, self._stamp_ns = now, stamp_ns
        if self._samples and previous:
            # 延续首次接收时建立的时间轴。断流、时钟跳变或重定位后从当前实测值重建。
            at = self._samples[-1][0] + interval
            if (0 < gap <= _MAX_SAMPLE_GAP and 0 < interval <= _MAX_SAMPLE_GAP
                    and abs(at - now) < _MAX_SAMPLE_GAP
                    and math.dist(previous[:3], pose[:3]) < _MAX_BLEND_DISTANCE):
                self._samples.append((at, target))
                if not self._motion.isActive() and target != self._display_pose:
                    self._motion.start()
                return
        self._samples.clear()
        self._samples.append((now, target))
        self._motion.stop()
        self._show_pose(target)

    def _motion_pose(self, at: float) -> tuple:
        """按播放时间保留包围当前帧的两个样本，航向及姿态走短弧。"""
        while len(self._samples) > 1 and self._samples[1][0] <= at:
            self._samples.popleft()
        start_at, start = self._samples[0]
        if len(self._samples) == 1 or at <= start_at:
            return start
        end_at, end = self._samples[1]
        fraction = (at - start_at) / (end_at - start_at)
        xyz = (a + (b - a) * fraction for a, b in zip(start[:3], end))
        angles = (a + math.remainder(b - a, math.tau) * fraction
                  for a, b in zip(start[3:], end[3:]))
        return (*xyz, *angles)

    def _advance_motion(self) -> None:
        self.before_frame.emit()
        if not self._motion.isActive():
            return
        self._show_pose(self._motion_pose(monotonic() - _PLAYBACK_DELAY))
        if len(self._samples) == 1:
            self._motion.stop()

    def _finish_motion(self) -> None:
        self._samples.clear()
        self._motion.stop()
        if self.pose:
            self._show_pose((*self.pose, self.roll, self.pitch))

    def hideEvent(self, event) -> None:
        self._finish_motion()
        super().hideEvent(event)

    def _segment_bounds(self, a, b, margin: int) -> QRect:
        rect = QRectF(self._project(*a[:3]), self._project(*b[:3])).normalized()
        return rect.adjusted(-margin, -margin, margin, margin).toAlignedRect()

    def _show_pose(self, pose: tuple | None) -> None:
        """定焦时仅重绘机体、投影和新航迹。边缘提示可能换位时刷新整个视口。"""
        if self._display_pose == pose:
            return
        old, self._display_pose = self._display_pose, pose
        if self.mode == "高度剖面":
            return
        if self.following and old and pose:
            self.camera.focus = tuple(c + new - prev for c, new, prev in zip(self.camera.focus, pose, old))
        elif old and pose and not self._edge_hits:
            dirty = self._segment_bounds(old, pose, 40)
            if self.rect().adjusted(80, 76, -80, -76).contains(dirty):
                if not self.camera.overhead:
                    dirty |= self._segment_bounds(old[:2], pose[:2], 5)
                if self._height_hint:
                    dirty |= self._height_hint[0].toAlignedRect()
                self.update(dirty)
                return
        self.update()

    def _project(self, x: float, y: float, z: float = 0.0) -> QPointF:
        return self.camera.project(x, y, z)

    def _draw_scene(self, painter: QPainter) -> None:
        """点云、障碍和航点垂线只随投影或数据源变化。"""
        if self.scene:
            if self.layers["cloud"] and self.scene.cloud:
                draw_cloud(painter, self.camera, self.scene.cloud)
            if self.layers["obstacles"] and self.scene.obstacles:
                draw_cylinders(painter, self.camera, self.scene.obstacles)

        if self.mode != "3D":
            return
        for row, point in enumerate(self.points):
            highlighted = row in (self.current, self.selected)
            if not highlighted and len(self.points) > 32:
                continue
            center = self._project(*point[:3])
            ground = self._project(point.x, point.y)
            color = _BLUE if highlighted else COLORS["disabled"]
            painter.setPen(_pen(color, 2 if highlighted else 1.1, Qt.PenStyle.DotLine))
            painter.drawLine(center, ground)
            painter.setPen(_pen(color, 6 if highlighted else 3))
            painter.drawPoint(ground)
            if self.tags_aligned and point.is_calibration and (tag := self.tags.get(point.calibration_tag_id)):
                painter.setPen(_pen(_PURPLE, 1.6, Qt.PenStyle.DashLine))
                painter.drawLine(center, self._project(tag.x, tag.y))

    def _scroll_grid(self, origin: QPointF, ratio: float) -> None:
        """按物理像素滚动网格，只补画新露出的窄条，保留分数像素余量。"""
        margin = _MAP_MARGIN
        bounds = self.rect().adjusted(-margin, -margin, margin, margin)
        if self._grid is None or self._grid.devicePixelRatio() != ratio:
            self._grid = QPixmap(bounds.size() * ratio)
            self._grid.setDevicePixelRatio(ratio)
            self._grid_origin = origin
            exposed = QRegion(self._grid.rect())
        else:
            shift = ((origin - self._grid_origin) * ratio).toPoint()
            if shift.isNull():
                return
            pixels = self._grid.rect()
            self._grid.scroll(shift.x(), shift.y(), pixels)
            self._grid_origin += QPointF(shift) / ratio
            exposed = QRegion(pixels).subtracted(QRegion(pixels.translated(shift)))
        with QPainter(self._grid) as layer:
            layer.setRenderHint(QPainter.RenderHint.Antialiasing)
            for pixels in exposed:
                strip = QRectF(
                    pixels.x() / ratio, pixels.y() / ratio, pixels.width() / ratio, pixels.height() / ratio,
                )
                layer.save()
                layer.setClipRect(strip)
                layer.fillRect(strip, self._background)
                if self.layers["grid"]:
                    layer.translate(QPointF(margin, margin) + self._grid_origin - origin)
                    self.camera.draw_grid(layer, margin + 1)
                layer.restore()

    def _follow_map(self, painter: QPainter, ratio: float) -> None:
        """跟随只改变平移，网格和场景共用一个偏移量。"""
        origin = self._project(0, 0)
        if self._map is not None:
            delta = origin - self._grid_origin
            if max(abs(delta.x()), abs(delta.y())) > _MAP_MARGIN or self._map.devicePixelRatio() != ratio:
                self._map = None
        if self._map is None:
            self._scroll_grid(origin, ratio)
            self._map = QPixmap(self._grid)
            with QPainter(self._map) as layer:
                layer.setRenderHint(QPainter.RenderHint.Antialiasing)
                layer.translate(QPointF(_MAP_MARGIN, _MAP_MARGIN) + self._grid_origin - origin)
                self._draw_scene(layer)
        painter.drawPixmap(origin - self._grid_origin - QPointF(_MAP_MARGIN, _MAP_MARGIN), self._map)

    def _free_corner(
        self, occupied: list[QRectF], width: float, height: float, bottom: bool = False,
    ) -> QRectF | None:
        """尽量沿用原角落，冲突时换边。四角均被占用时让位给飞机和航点。"""
        right, lower = self.width() - width, self.height() - height
        if right < 0 or lower < 0:
            return None
        corners = [(0, 0), (right, 0), (0, lower), (right, lower)]
        if bottom:
            corners.reverse()
            corners.append((right / 2, lower))
        for x, y in corners:
            rect = QRectF(x, y, width, height)
            if not any(rect.intersects(o) for o in occupied):
                occupied.append(rect)
                return rect
        return None

    def _draw_axes(self, painter: QPainter, occupied: list[QRectF]) -> None:
        """显示任务坐标方向，投影接近平行时错开字母。"""
        area = self._free_corner(occupied, 72, min(74, self.height()))
        if area is None:
            return
        extent = min(27, self.height() / 2 - 10)
        origin = area.topLeft() + QPointF(36, extent + 10)
        axes = (("X", self.camera.x_axis, "#a75540"), ("Y", self.camera.y_axis, _TEAL), ("Z", self.camera.z_axis, _BLUE))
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
                if not area.adjusted(6, 9, -6, -9).contains(label):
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
        origin = QPointF(left + span_x / 2, top + height / 2) + self._profile_pan
        self.centers = [
            origin + QPointF(
                (distance / length - 0.5) * span_x if length else 0,
                ((high - point.z) / (high - low) - 0.5) * height,
            ) * self._profile_zoom
            for point, distance in zip(self.points, self.distances)
        ]
        divisions = min(4, max(1, int(height / 28)))
        for i in range(divisions + 1):
            y = origin.y() + (i / divisions - 0.5) * height * self._profile_zoom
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
        dx = (self.camera.x_axis * c + self.camera.y_axis * s) * half
        dy = (self.camera.y_axis * c - self.camera.x_axis * s) * half
        corners = QPolygonF([center + dx + dy, center - dx + dy, center - dx - dy, center + dx - dy])
        # 未对齐时仅以虚线空框示意表内位置，不暗示已完成定位修正。
        border = _pen(_PURPLE, 2)
        if not self.tags_aligned:
            border.setDashPattern([1.5, 1.5])
            border.setCapStyle(Qt.PenCapStyle.FlatCap)
        painter.setPen(border)
        painter.setBrush(QColor(_WHITE))
        painter.drawPolygon(corners)
        painter.setPen(_pen(_PURPLE, 2))
        if self.tags_aligned:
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
        if self.mode != "高度剖面":
            # 点位与命中区保持当前帧精度，不随底图取整。
            self.centers = [self._project(*point[:3]) for point in self.points]
        painter.setBrush(Qt.BrushStyle.NoBrush)
        if self.centers and self.layers["plan"]:
            # 各航段独立起笔，避免 Qt 为密集虚线一次性构造庞大的描边轮廓。
            painter.setPen(QPen(QColor(_BLUE), 2, Qt.PenStyle.DashLine, Qt.PenCapStyle.FlatCap))
            painter.drawLines([QLineF(a, b) for a, b in pairwise(self.centers)])
        occupied = []
        self._height_hint = None
        numbered = []
        # 目标先占位、最后绘制。俯视垂直航段时，选中的旧点不能遮住目标。
        order = sorted(range(len(self.centers)), key=lambda i: (i != self.current, i != self.selected))
        for i in order:
            center = self.centers[i]
            if not self.rect().adjusted(-16, -16, 16, 16).contains(center.toPoint()):
                continue
            radius = 11 if i < 99 else 14
            rect = QRectF(center.x() - radius, center.y() - radius, 2 * radius, 2 * radius)
            if not self.rect().contains(rect.toAlignedRect()) or any(rect.intersects(o) for o in occupied):
                painter.setPen(_pen(_TEAL if i < self.completed else _BLUE, 6))
                painter.drawPoint(center)
                continue
            occupied.append(rect.adjusted(-3, -3, 3, 3))
            numbered.append((i, center, radius))
        # 文字层在实测轨迹上方绘制，先保留选中旁注的位置再排布 Tag。
        # 跟随时只记录可见文字的绘制指令，避免每帧分配整窗透明位图。
        if self.following:
            self._labels = QPicture()
        else:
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
        self._occupied = occupied

    def _draw_labels(self, painter: QPainter, numbered: list, occupied: list[QRectF]) -> None:
        if (0 <= self.selected < len(self.centers)
                and self.rect().adjusted(12, 12, -12, -12).contains(self.centers[self.selected].toPoint())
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
                        # 高度旁注为动态飞机让位，任务编号仍在飞机上层。
                        self._height_hint = (rect, height)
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

    def _draw_scale(self, painter: QPainter, occupied: list[QRectF]) -> None:
        """比例尺沿相机屏幕水平方向测量，刻度与地面主格同步。"""
        step = self.camera.grid_step
        if self.width() < 290 and step * self._scale > 70:
            step /= 2
        length = step * self._scale
        text = f"{step:g} m"
        width = max(length, painter.fontMetrics().horizontalAdvance(text))
        area = self._free_corner(occupied, width + 22, 38, bottom=True)
        if area is None:
            return
        mid = QPointF(area.center().x(), area.bottom() - 9)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(255, 255, 255, 200))
        rect = QRectF(mid.x() - width / 2 - 6, mid.y() - 24, width + 12, 29)
        painter.drawRoundedRect(rect, CONTROL_RADIUS, CONTROL_RADIUS)
        painter.setPen(_pen(_MUTED, 1.6))
        a, b = mid - QPointF(length / 2, 0), mid + QPointF(length / 2, 0)
        painter.drawPolyline(QPolygonF([a - QPointF(0, 4), a, b, b - QPointF(0, 4)]))
        _label(painter, mid - QPointF(0, 13), text, _MUTED)

    def _edge_hint(self, painter: QPainter, point: QPointF, action: str, occupied: list[QRectF]) -> None:
        """方向沿视口中心到出界点的射线，短窗放不下说明时退为可点击箭头。"""
        center = self.camera.center
        delta = point - center
        length = math.hypot(delta.x(), delta.y())
        if length < 1:
            return
        direction = delta / length
        side = QPointF(-direction.y(), direction.x())
        color = _TEAL if action == "定位飞机" else _BLUE
        for compact in (False, True):
            width = 24 if compact else painter.fontMetrics().horizontalAdvance(action) + 30
            k = min(
                (center.x() - width / 2 - 6) / max(1, abs(delta.x())),
                (center.y() - 16) / max(1, abs(delta.y())),
            )
            if k <= 0:
                continue
            pos = center + delta * k
            rect = QRectF(pos.x() - width / 2, pos.y() - 12, width, 24)
            shifts = ((0, 0), (width + 4, 0), (-width - 4, 0), (0, 28), (0, -28), (0, 56), (0, -56))
            for dx, dy in shifts:
                hit = rect.translated(dx, dy)
                if not self.rect().contains(hit.toAlignedRect()) or any(hit.intersects(o) for o in occupied):
                    continue
                painter.setPen(_pen(color))
                painter.setBrush(QColor(255, 255, 255, 232))
                painter.drawRoundedRect(hit, CONTROL_RADIUS, CONTROL_RADIUS)
                arrow = QPointF(hit.left() + 12, hit.center().y())
                painter.setBrush(QColor(color))
                painter.drawPolygon(QPolygonF([
                    arrow + direction * 6, arrow - direction * 5 + side * 4,
                    arrow - direction * 3, arrow - direction * 5 - side * 4,
                ]))
                if not compact:
                    _label(painter, hit.center() + QPointF(9, 0), action, color)
                self._edge_hits.append((hit, action))
                occupied.append(hit)
                return

    def _draw_watermark(self, painter: QPainter, occupied: list[QRectF]) -> None:
        """优先使用右上角，小视口为航点和可点击的边缘提示让位。"""
        if self._watermark is None:
            return
        size = self._watermark.size()
        width, height = size.width() + 20, size.height() + 4
        area = QRectF(self.width() - width, 0, width, height)
        if not self.rect().contains(area.toAlignedRect()) or any(area.intersects(o) for o in occupied):
            area = self._free_corner(occupied, width, height)
            if area is None:
                return
        painter.save()
        painter.setFont(self._watermark_font)
        painter.setPen(self._watermark_color)
        painter.drawStaticText(area.topLeft() + QPointF(10, 2), self._watermark)
        painter.restore()

    def _draw_indicators(self, painter: QPainter) -> None:
        """先保留飞机、航点与出界提示，最后在剩余角落放坐标轴和比例尺。"""
        occupied = [o.adjusted(-5, -5, 5, 5) for o in self._occupied]
        occupied.extend(hits[0] for hits in self._tag_hits.values())
        vehicle = None
        if self._display_pose:
            vehicle = self._project(*self._display_pose[:3])
            if not self.rect().adjusted(3, 3, -3, -3).contains(vehicle.toPoint()):
                self._edge_hint(painter, vehicle, "定位飞机", occupied)
            else:
                occupied.append(QRectF(vehicle.x() - 28, vehicle.y() - 28, 56, 56))
        if self._height_hint and self._hover_row != self.selected:
            rect, text = self._height_hint
            if vehicle is None or not rect.adjusted(-22, -22, 22, 22).contains(vehicle):
                painter.fillRect(rect, self._background)
                _label(painter, rect.center(), text, _BLUE)
        # 只为真正需要定位的目标、选中点或完全出界的航线显示入口。
        inner = self.rect().adjusted(12, 12, -12, -12)
        for i in (self.current, self.selected):
            if 0 <= i < len(self.centers) and not inner.contains(self.centers[i].toPoint()):
                self._edge_hint(painter, self.centers[i], "全航线", occupied)
                break
        else:
            if self.centers and not any(inner.contains(p.toPoint()) for p in self.centers):
                self._edge_hint(painter, self.centers[0], "全航线", occupied)
        self._draw_axes(painter, occupied)
        self._draw_scale(painter, occupied)
        self._draw_watermark(painter, occupied)
        if self.layers["grid"]:
            origin = self._project(0, 0)
            rect = QRectF(origin.x() + 5, origin.y() + 1, 16, 19)
            if self.rect().contains(rect.toAlignedRect()) and not any(rect.intersects(o) for o in occupied):
                _label(painter, rect.center(), "0", _MUTED)

    def _draw_tracks(self, painter: QPainter) -> None:
        """按实测采样更新历史折线，跟随时平移，末段止于当前播放位置。"""
        if self.layers["avoidance"] and self.scene and len(self.scene.path) > 1:
            draw_track(painter, QPolygonF([self._project(*p) for p in self.scene.path]), "#d17611")
        if not self.layers["history"] or not self._display_pose or len(self.trace) < 2:
            return
        origin = self._project(0, 0)
        # 已经过的长折线按采样节奏缓存，末端少量点保留给插值和转弯。
        if self._history is None:
            self._history_origin = origin
            line = [self._project(*p) for p in self.trace]
            self._trail = None
            if len(line) > _RASTER_TRACE_MIN:
                margin = _MAP_MARGIN if self.following else 0
                ratio = self.devicePixelRatioF()
                size = self.rect().adjusted(-margin, -margin, margin, margin).size()
                self._trail = QPixmap(size * ratio)
                self._trail.setDevicePixelRatio(ratio)
                self._trail.fill(Qt.GlobalColor.transparent)
                with QPainter(self._trail) as trail:
                    trail.setRenderHint(QPainter.RenderHint.Antialiasing)
                    trail.translate(margin, margin)
                    draw_track(trail, QPolygonF(line[:-_SAMPLE_COUNT]), _TEAL)
                line = line[-_SAMPLE_COUNT - 1:]
            self._history = QPolygonF(line)
        offset = origin - self._history_origin
        if self._trail is not None:
            margin = _MAP_MARGIN if self.following else 0
            painter.drawPixmap(offset - QPointF(margin, margin), self._trail)
        line = QPolygonF(self._history)
        # 缓冲中的未来样本不能画到机体前方后再折回。
        for (_, a), (_, b) in pairwise(self._samples):
            if a[:3] != b[:3] and len(line) > 1:
                line.removeLast()
        tip = self._project(*self._display_pose[:3]) - offset
        if self._samples:
            line.append(tip)
        else:
            line[-1] = tip
        painter.save()
        painter.translate(offset)
        draw_track(painter, line, _TEAL)
        painter.restore()

    def paintEvent(self, event) -> None:
        """底图与编号独立缓存。动态实测图层不能遮住选中的航点和当前目标。"""
        ratio = self.devicePixelRatioF()
        if not self.following and (
            self._cache is None or self._cache.size() != self.size() * ratio
            or self._cache.devicePixelRatio() != ratio
        ):
            self._cache = QPixmap(self.size() * ratio)
            self._cache.setDevicePixelRatio(ratio)
            self._cache.fill(Qt.GlobalColor.transparent)
            self._tag_hits = {}
            with QPainter(self._cache) as painter:
                painter.setRenderHint(QPainter.RenderHint.Antialiasing)
                painter.setPen(Qt.PenStyle.NoPen)
                painter.setBrush(self._background)
                painter.drawRoundedRect(QRectF(self.rect()), CONTROL_RADIUS, CONTROL_RADIUS)
                font = self.font()
                font.setPixelSize(BODY_FONT)
                painter.setFont(font)
                if self.mode == "高度剖面":
                    self._draw_profile(painter)
                    if not self.points:
                        _label(painter, QRectF(self.rect()).center(), "添加航点或导入 CSV 查看高度剖面", _MUTED)
                else:
                    self.camera.resize(self.size())
                    if self.layers["grid"]:
                        self.camera.draw_grid(painter)
                    self._draw_scene(painter)
                self._draw_route(painter)
        self._edge_hits = []
        with QPainter(self) as painter:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            if self.following:
                self._tag_hits = {}
                painter.save()
                font = self.font()
                font.setPixelSize(BODY_FONT)
                painter.setFont(font)
                self._follow_map(painter, ratio)
                self._draw_route(painter)
                painter.restore()
            else:
                painter.drawPixmap(0, 0, self._cache)
            if self.mode != "高度剖面":
                pose = self._display_pose
                self._draw_tracks(painter)
                if pose:
                    draw_vehicle(painter, self.camera, pose[:4], pose[4], pose[5])
                self._draw_indicators(painter)
            else:
                self._draw_watermark(painter, self._occupied.copy())
            if self.following:
                painter.drawPicture(0, 0, self._labels)
            else:
                painter.drawPixmap(0, 0, self._labels)
            self._draw_hover(painter)

    def _rows_at(self, pos: QPointF) -> list[int]:
        """重合与短间距点均可轮换选择，避免远处密集点被意外选中。"""
        distances = [math.hypot(p.x() - pos.x(), p.y() - pos.y()) for p in self.centers]
        nearest = min(distances, default=math.inf)
        return [i for i, d in enumerate(distances) if d <= min(16, nearest + 4)]

    def _edge_action(self, pos: QPointF) -> str:
        return next((action for hit, action in self._edge_hits if hit.contains(pos)), "")

    def _clear_hover(self) -> None:
        self._hover_row = -1
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setToolTip(self._hint)
        self.update()

    def _hover(self, pos: QPointF) -> None:
        action = self._edge_action(pos)
        rows = [] if action else self._rows_at(pos)
        row = next((i for i in (self.current, self.selected) if i >= 0 and i in rows), rows[0] if rows else -1)
        self.setCursor(Qt.CursorShape.PointingHandCursor if row >= 0 or action else Qt.CursorShape.OpenHandCursor)
        if self._hover_row != row:
            self._hover_row = row
            self.update()
        self.setToolTip(action or ("" if row >= 0 else self._hint))

    def _draw_hover(self, painter: QPainter) -> None:
        if not 0 <= self._hover_row < min(len(self.centers), len(self.points)):
            return
        point = self.points[self._hover_row]
        pos = self.centers[self._hover_row]
        title = f"航点 {self._hover_row + 1}  ·  航向 {math.degrees(point.yaw):.1f}°"
        coords = f"X {point.x:.2f}   Y {point.y:.2f}   Z {point.z:.2f} m"
        width = max(painter.fontMetrics().horizontalAdvance(text) for text in (title, coords)) + 18
        x = min(max(4, pos.x() - width / 2), self.width() - width - 4)
        y = pos.y() - 72 if pos.y() >= 76 else pos.y() + 24
        if y + 48 > self.height():
            y = min(max(4, pos.y() - 23), self.height() - 50)
            x = self.width() - width - 4 if pos.x() < self.width() / 2 else 4
        rect = QRectF(x, y, width, 46)
        painter.setPen(_pen(COLORS["border_strong"]))
        painter.setBrush(QColor(255, 255, 255, 245))
        painter.drawRoundedRect(rect, CONTROL_RADIUS, CONTROL_RADIUS)
        _label(painter, rect.center() - QPointF(0, 10), title, _BLUE)
        _label(painter, rect.center() + QPointF(0, 10), coords, COLORS["text"])

    def leaveEvent(self, event) -> None:
        if not self.interacting:
            self._clear_hover()
        super().leaveEvent(event)

    def keyPressEvent(self, event) -> None:
        """仅画布聚焦时用空格复位当前视角。"""
        if event.key() == Qt.Key.Key_Space and event.modifiers() == Qt.KeyboardModifier.NoModifier:
            if not event.isAutoRepeat():
                self.reset_view()
            event.accept()
            return
        super().keyPressEvent(event)

    def mousePressEvent(self, event) -> None:
        """以第一次按下的按钮确定手势，忽略拖动中的其他按钮。"""
        buttons = Qt.MouseButton
        valid = (buttons.LeftButton, buttons.MiddleButton, buttons.RightButton)
        if self.interacting or event.button() not in valid:
            return
        self._clear_hover()
        self._button = event.button()
        self._pan_gesture = self._button == buttons.MiddleButton or bool(
            event.modifiers() & Qt.KeyboardModifier.ShiftModifier
        )
        self._press = event.position()
        self._dragging = False
        cursor = Qt.CursorShape.SizeVerCursor if self._button == buttons.RightButton else Qt.CursorShape.ClosedHandCursor
        self.setCursor(cursor)

    def _zoom_by(self, amount: float, anchor: QPointF) -> None:
        factor = math.exp(max(-5.0, min(5.0, amount)))
        if self.mode == "高度剖面":
            zoom = max(0.25, min(20, self._profile_zoom * factor))
            offset = anchor - QRectF(self.rect()).center()
            self._profile_pan = offset + (self._profile_pan - offset) * (zoom / self._profile_zoom)
            self._profile_zoom = zoom
        else:
            self.camera.zoom(factor, anchor)

    def mouseMoveEvent(self, event) -> None:
        """左键旋转，中键或 Shift+左键平移并退出跟随，右键上推放大。"""
        if not self.interacting:
            self._hover(event.position())
            return
        delta = event.position() - self._press
        if not self._dragging and delta.manhattanLength() < QApplication.startDragDistance():
            return
        self._press = event.position()
        self._dragging = True
        if self._button == Qt.MouseButton.RightButton:
            self._zoom_by(-delta.y() * 0.01, QRectF(self.rect()).center())
        elif self.mode == "高度剖面":
            self._profile_pan += delta
        elif (self.mode == "俯视" or self._pan_gesture
              or event.modifiers() & Qt.KeyboardModifier.ShiftModifier):
            self.set_follow(False)
            self.camera.pan(delta)
        else:
            self.camera.orbit(delta)
        self.invalidate()

    def mouseDoubleClickEvent(self, event) -> None:
        """以航点真实高度或鼠标所在的地面交点为新旋转中心。"""
        if event.button() != Qt.MouseButton.LeftButton or self.mode == "高度剖面":
            return
        self._press = None
        self._button = Qt.MouseButton.NoButton
        self._clear_hover()
        self.set_follow(False)
        rows = self._rows_at(event.position())
        if rows:
            row = self.selected if self.selected in rows else rows[0]
            self.camera.focus = self.points[row][:3]
        else:
            ground = self.camera.ground_at(event.position())
            if ground is None:
                # 平视时无法确定地面深度，保留当前观察深度并将点击处平移到中心。
                self.camera.pan(self.camera.center - event.position())
            else:
                self.camera.focus = ground
        self.camera.adjusted = True
        self.invalidate()

    def mouseReleaseEvent(self, event) -> None:
        """只把单击作为选点，同位置点按列表顺序循环。"""
        if not self.interacting or event.button() != self._button:
            return
        self._press = None
        self._button = Qt.MouseButton.NoButton
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        if self._dragging or event.button() != Qt.MouseButton.LeftButton:
            return
        pos = event.position()
        action = self._edge_action(pos)
        if action:
            if action == "定位飞机":
                self.locate_vehicle()
            else:
                self.fit_route()
            return
        for tag_id, rects in self._tag_hits.items():
            if any(rect.contains(pos) for rect in rects[1:]):
                self.tag_clicked.emit(tag_id)
                return
        rows = self._rows_at(pos)
        if rows:
            self.point_clicked.emit(next((i for i in rows if i > self.selected), rows[0]))
            return
        for tag_id, rects in self._tag_hits.items():
            if rects[0].contains(pos):
                self.tag_clicked.emit(tag_id)
                return

    def wheelEvent(self, event) -> None:
        """滚轮与触摸板都以光标为缩放锚点。"""
        delta = event.angleDelta().y() or event.pixelDelta().y()
        if not delta:
            event.ignore()
            return
        self._clear_hover()
        self.setFocus(Qt.FocusReason.MouseFocusReason)
        self._zoom_by(delta * 0.001, event.position())
        event.accept()
        self.invalidate()
