"""Metric top view with reversible scene handles, measured tracks and time picking."""

from __future__ import annotations

import math

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QMenu, QWidget

from ..geometry import boxes_at, room_bounds
from ..ground import Ground
from ..line.overlay import virtual_segment
from ..metrics import truth_xy
from ..scene import line_paths, segment_paths
from .planning import PlanningReplay
from .ui import ACCENT, INK, STREAMS, button, combo, image_bgr, label, row

# Split observed paths across missing telemetry instead of smoothing over a dropout.
GAP_S = .25
LAYERS = {
    "background": "底图纹理", "grid": "坐标网格", "waypoints": "航点与航段",
    "lines": "地面线段", "tags": "Tag", "occluders": "遮挡物", "fov": "相机视场",
    "extension": "巡线延长线", "boxes": "碰撞体", "targets": "巡检目标",
    **{key: item[0] for key, item in STREAMS.items()},
}


def _arrow(painter, position, yaw, size, color):
    """The apex marks +X forward. Screen Y runs down."""
    painter.save()
    painter.translate(position)
    painter.rotate(-math.degrees(yaw))
    painter.setPen(QPen(QColor("white"), 1.4))
    painter.setBrush(QColor(color))
    painter.drawPolygon(QPolygonF([QPointF(*p) for p in (
        (size, 0), (-size*.7, -size*.66), (-size*.38, 0), (-size*.7, size*.66))]))
    painter.restore()


def _chip(painter, pos, text, *, color=INK, bg="#edffffff"):
    """Keep coordinate labels readable over both real imagery and a flat floor."""
    width = painter.fontMetrics().horizontalAdvance(text) + 12
    rect = QRectF(pos.x(), pos.y(), width, 21)
    painter.setPen(Qt.PenStyle.NoPen)
    painter.setBrush(QColor(bg))
    painter.drawRoundedRect(rect, 4, 4)
    painter.setPen(QColor(color))
    painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)


def prepare_track(rows):
    """Keep full samples for picking, and compress the drawn polyline by distance."""
    samples = []
    discontinuities = []
    previous = None
    for sample in rows:
        if not sample.get("valid", True) or sample.get("pose") is None:
            previous = None
            continue
        if samples and (previous is None or sample["t"] - previous > GAP_S):
            discontinuities.append(len(samples))
        samples.append((sample["t"], *sample["pose"][:2]))
        previous = sample["t"]
    if not samples:
        return None
    points = np.array(samples, dtype=float)
    path = QPainterPath()
    # 1 mm is below the spatial resolution of normal map views. Keep stationary
    # dwell periods in the original array to resolve forward/return picks.
    sections = np.split(points, discontinuities)
    for section in sections:
        length = np.linalg.norm(np.diff(section[:, 1:], axis=0), axis=1).cumsum()
        keep = np.r_[True, np.diff(np.r_[0, np.floor(length * 1000)]) > 0]
        keep[-1] = True
        path.moveTo(*section[0, 1:])
        for _, x, y in section[keep][1:]:
            path.lineTo(x, y)
    return points, path


class MapView(QWidget):
    """Render through the same ground layers as the camera. Only the annotations are UI-only."""

    seek = Signal(float)
    moved = Signal(float, float)
    selected = Signal(str, int)
    dragged = Signal(str, int, int, object)
    warning = Signal(str)
    centre_changed = Signal(object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(310, 160)
        self.setMouseTracking(True)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.centre = np.zeros(2)
        self.scale = 100.0
        self.auto_fit = True
        self.scene = None
        self.layout_data = None
        self.lanes = []
        self.ground = None
        self.error = ""
        self.background = None
        self.paths = []
        self.record = None
        self.other = None
        self.tracks = {}
        self.track_layer = None
        self.rows, self.other_rows = {}, {}
        self.origins = {}
        self.t = 0.
        self.fov = []
        self.active = ("waypoints", -1)
        self.read_only = False
        self.preview = None
        self.planning = PlanningReplay()
        self.grabbed = None
        self.ruler_points = []
        self.drag_start = None
        self.mouse_at = None
        self.measure = button("量距", self.clear_ruler, checkable=True,
                              tip="在地图选择两个点读出直线距离，右键拖动平移")
        self.follow = button("跟随", self.follow_pose, checkable=True, tip="将机体保持在地图中心")
        self.zoom_fit = button("全景", self.fit)
        self.factor = combo(["×1", "×2", "×5", "×10", "×20", "×50"],
                            tip="仅放大相对真值的当前水平偏差矢量，数值和轨迹保留原比例")
        self.factor.currentIndexChanged.connect(self.update)
        self.layers = button("图层")
        self.layers.setProperty("hasMenu", True)
        self.menu = QMenu(self.layers)
        self.layers.setMenu(self.menu)
        self.show_layer = {}
        for key, name in LAYERS.items():
            if key == "truth":
                self.menu.addSeparator()
            action = self.menu.addAction(name)
            action.setCheckable(True)
            action.setChecked(True)
            action.toggled.connect(lambda _checked, k=key: self._toggle(k))
            self.show_layer[key] = action
        self.factor_label = label("偏差矢量")
        self.toolbar = row(label("俯视图", "section"), self.layers, self.measure, self.follow,
                           self.zoom_fit, None, self.factor_label, self.factor)
        self.legend = row()
        self.readouts = {}
        for key, (name, color) in STREAMS.items():
            dot = label("●  " + name)
            dot.setStyleSheet(f"color:{color}; font-weight:600;")
            self.legend.addWidget(dot)
            self.readouts[key] = dot
            if key != "reference":
                self.legend.addStretch()

    def _toggle(self, key):
        if key in ("background", "tags", "lines", "occluders"):
            self._prepare_ground()
        if key in self.readouts:
            self.readouts[key].setVisible(self.visible_layer(key))
        self.update()

    def visible_layer(self, key):
        return self.show_layer[key].isChecked()

    def clear_ruler(self):
        self.ruler_points.clear()
        self.setCursor(Qt.CursorShape.CrossCursor if self.measure.isChecked()
                       else Qt.CursorShape.OpenHandCursor)
        self.update()

    def set_scene(self, scene, *, reset=True):
        self.scene = scene
        self.layout_data = scene.get("world", {}).get("layout")
        if self.layout_data:
            from ..layout import aisle_specs

            self.lanes = aisle_specs(self.layout_data)
        self.show_layer["boxes"].setText("架排与厂房" if self.layout_data else LAYERS["boxes"])
        self.paths = line_paths(scene)
        self._prepare_ground()
        if reset:
            self.ruler_points.clear()
            self.fit()
        self.update()

    def _prepare_ground(self):
        """Only the displayed map responds to layer toggles. Camera and records are unchanged."""
        if self.scene is None:
            return
        scene = self.scene.copy()
        if self.layout_data:
            # Use the resolved print plane only. Hiding a layer or following a ground_station
            # route is a view operation, never a proposed layout revision.
            scene = {k: scene[k] for k in ("ground_z", "background", "tags", "lines", "occluders")}
        if not self.visible_layer("background"):
            scene["background"] = {"color": [244, 242, 239]}
        for key in ("lines", "tags", "occluders"):
            if not self.visible_layer(key):
                scene[key] = []
        if not self.visible_layer("occluders"):
            scene["tags"] = [dict(t, occlusion=0) for t in scene["tags"]]
        self.error = ""
        try:
            self.ground = Ground(scene)
        except (OSError, ValueError) as exc:
            self.ground = None
            self.error = str(exc)
            self.warning.emit(self.error)
        self.background = None

    def set_records(self, record, other=None, prepared=None):
        self.record, self.other = record, other
        flight = bool(record and record.manifest.get("flight"))
        self.factor_label.setVisible(not flight)
        self.factor.setVisible(not flight)
        for key in ("waypoints", "truth", "raw", "reference", "extension"):
            self.show_layer[key].setVisible(not flight)
        self.tracks = {}
        self.track_layer = None
        for run in (record, other):
            if run is not None:
                for key in STREAMS:
                    track = prepared[key] if prepared is not None and run is record else prepare_track(
                        run.streams.get(key, ()))
                    if track is not None:
                        self.tracks[run, key] = track
        if self.auto_fit and flight:
            self.fit()
        self.update()

    def display(self, t, rows, fov, other_rows=None):
        self.t, self.rows, self.fov = t, rows, fov
        try:
            if not self.read_only:
                self.planning.seek(self.record, t)
        except (ValueError, OSError, TypeError, KeyError, IndexError, AttributeError, EOFError) as exc:
            self.warning.emit(f"点云或规划数据不可用  {exc}")
        self.other_rows = other_rows or {}
        self.origins = {}
        flight = self.record is not None and self.record.manifest["mode"] == "flight"
        for k, widget in self.readouts.items():
            name = STREAMS[k][0]
            text = ""
            if flight and rows.get(k):
                x, y = rows[k]["pose"][:2]
                text = f" ({x:.2f}, {y:.2f}) m"
            elif self.record is not None and k != "truth":
                value = rows.get(k)
                # Pair each estimate with truth at its own source time. Comparing
                # to the cursor's newer pose adds spurious errors during motion.
                xy = truth_xy(self.record, value["t"]) if value else None
                if xy is not None:
                    self.origins[k] = xy
                    distance = math.dist(xy, value["pose"][:2])
                    text = f" {distance:.3f} m"
                else:
                    text = " —"
            widget.setText("●  " + name + text)
            widget.setVisible(self.visible_layer(k) and (not flight or k in ("ekf", "extnav")))
        self.follow_pose()
        self.update()

    def follow_pose(self):
        pose = self.rows.get(self.record.pose_stream if self.record else "truth")
        if self.follow.isChecked() and pose:
            self.auto_fit = False
            self.set_centre(pose["pose"][:2])

    def set_selection(self, layer, index):
        self.active = layer, index
        self.update()

    def set_centre(self, xy):
        self.centre = np.array(xy, dtype=float)
        self.centre_changed.emit(self.centre.round(4).tolist())
        self.background = None
        self.update()

    def fit(self):
        """Fit the content with space around the route for orientation and controls."""
        self.auto_fit = True
        self.follow.setChecked(False)
        points = [[p["x"], p["y"]] for key in ("waypoints", "tags") for p in self.scene[key]]
        for path in self.paths:
            points.extend(path)
        if self.layout_data:
            hall = self.layout_data["hall"]
            points.extend(((hall["west_x_m"], hall["south_y_m"]), (hall["east_x_m"], hall["north_y_m"])))
        else:
            if demo := self.scene.get("world", {}).get("cylinder_demo"):
                points.extend((demo["lower"][:2], demo["upper"][:2]))
            for layer in ("boxes", "targets"):
                for item in self.scene.get("world", {}).get(layer, []):
                    center, size = np.array(item["center"][:2]), np.array(item["size"][:2])
                    points.extend((center - size / 2, center + size / 2))
        for item in self.scene["occluders"]:
            points.extend(item["points"])
        bounds = self.scene["background"].get("bounds")
        if bounds:
            points.extend((bounds[:2], bounds[2:]))
        for record in (self.record, self.other):
            if record and record.manifest.get("flight"):
                x, y, _ = record.manifest["flight"]["bounds_m"]
                points.extend(zip(x, y))
        lo = np.min(points or [[0, 0]], axis=0)
        hi = np.max(points or [[0, 0]], axis=0)
        space = np.maximum(hi - lo + .85, [2, 1.5])
        self.scale = max(.01, min((self.width()-40)/space[0], (self.height()-64)/space[1]))
        self.set_centre((lo + hi) / 2)

    def resizeEvent(self, event):
        if self.scene and self.auto_fit:
            self.fit()
        self.background = None
        super().resizeEvent(event)

    def screen(self, xy):
        return QPointF(self.width()/2 + (xy[0]-self.centre[0])*self.scale,
                       self.height()/2 - (xy[1]-self.centre[1])*self.scale)

    def world(self, point):
        return self.centre + np.array([point.x() - self.width()/2,
                                       self.height()/2 - point.y()]) / self.scale

    def bounds(self):
        size = np.array([self.width(), self.height()]) / (2*self.scale)
        return (*self.centre-size, *self.centre+size)

    def wheelEvent(self, event):
        self.auto_fit = False
        point = event.position()
        original = self.world(point)
        self.scale = min(25000, max(.5, self.scale * 1.22**(event.angleDelta().y()/120)))
        self.set_centre(self.centre + original - self.world(point))
        self.follow.setChecked(False)
        event.accept()

    def _handles(self):
        """Only show and move the selected layer, so coincident Tag/waypoint centres are unambiguous."""
        if self.read_only or self.record is not None or self.scene is None:
            return
        layer, _ = self.active
        if self.layout_data and layer in ("racks", "boxes"):
            if layer == "racks" and self.visible_layer("boxes"):
                for i, rack in enumerate(self.layout_data["racks"]):
                    yield (layer, i, 0), [rack["x"], rack["y"]]
            return
        if layer in ("boxes", "targets") and self.visible_layer(layer):
            for i, item in enumerate(self.scene.get("world", {}).get(layer, [])):
                yield (layer, i, 0), item["center"][:2]
            return
        if layer not in ("waypoints", "tags", "lines", "occluders") or not self.visible_layer(layer):
            return
        for i, item in enumerate(self.scene[layer]):
            if layer in ("tags", "waypoints"):
                yield (layer, i, 0), [item["x"], item["y"]]
            elif "points" in item:
                for j, point in enumerate(item["points"]):
                    yield (layer, i, j), point
            else:
                yield (layer, i, 0), self.paths[i][0]
                yield (layer, i, 1), self.paths[i][-1]

    def _pick_handle(self, point):
        handles = sorted(((self.screen(xy)-point).manhattanLength(), key[:2] != self.active, key)
                         for key, xy in self._handles())
        if handles and handles[0][0] < 14:
            return handles[0][2]
        return None

    def _pick_time(self, point):
        """Tie coincident paths to the nearest playback time to distinguish out and return legs."""
        target = self.world(point)
        candidate = (12., None)
        for (run, key), (data, _) in self.tracks.items():
            if run is not self.record or not self.visible_layer(key):
                continue
            distance = np.linalg.norm(data[:, 1:] - target, axis=1) * self.scale
            score = distance + np.minimum(abs(data[:, 0]-self.t), 1000)*.0005
            i = score.argmin()
            if score[i] < candidate[0]:
                candidate = score[i], float(data[i, 0])
        if candidate[1] is not None:
            self.seek.emit(candidate[1])

    def mousePressEvent(self, event):
        point = event.position()
        if self.measure.isChecked() and event.button() == Qt.MouseButton.LeftButton:
            if len(self.ruler_points) == 2:
                self.ruler_points.clear()
            self.ruler_points.append(self.world(point))
            self.update()
            return
        self.drag_start = point
        self.drag_origin = self.centre.copy()
        self.grabbed = None
        if event.button() == Qt.MouseButton.LeftButton and self.record is None and not self.read_only:
            if event.modifiers() & Qt.KeyboardModifier.ShiftModifier:
                self.grabbed = "pose"
            else:
                self.grabbed = self._pick_handle(point)
                if self.grabbed is not None:
                    self.selected.emit(*self.grabbed[:2])
        self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseMoveEvent(self, event):
        self.mouse_at = event.position()
        if self.drag_start is not None:
            if self.grabbed == "pose":
                self.moved.emit(*self.world(self.mouse_at))
            elif self.grabbed is None:
                self.auto_fit = False
                self.follow.setChecked(False)
                delta = self.drag_start - self.mouse_at
                self.set_centre(self.drag_origin + [delta.x()/self.scale, -delta.y()/self.scale])
        self.update()

    def mouseReleaseEvent(self, event):
        if self.drag_start is None:
            return
        point = event.position()
        if self.grabbed == "pose":
            self.moved.emit(*self.world(point))
        elif (point - self.drag_start).manhattanLength() >= 3:
            if self.grabbed is not None:
                self.dragged.emit(*self.grabbed, self.world(point))
        elif self.record is not None and event.button() == Qt.MouseButton.LeftButton:
            self._pick_time(point)
        self.drag_start = None
        self.grabbed = None
        self.setCursor(Qt.CursorShape.CrossCursor if self.measure.isChecked()
                       else Qt.CursorShape.OpenHandCursor)
        self.update()

    def mouseDoubleClickEvent(self, event):
        if self.record is None and not self.read_only and not self.measure.isChecked():
            self.moved.emit(*self.world(event.position()))
            self.drag_start = None
            self.grabbed = None
            self.setCursor(Qt.CursorShape.OpenHandCursor)

    def leaveEvent(self, event):
        self.mouse_at = None
        self.update()

    def _grid(self, p):
        xmin, ymin, xmax, ymax = self.bounds()
        # Pick readable 1, 2, 5 decade ticks at any zoom.
        minimum = 60 / self.scale
        base = 10 ** math.floor(math.log10(minimum))
        tick = next(i*base for i in (1, 2, 5, 10) if i*base >= minimum)
        if self.visible_layer("grid"):
            for vertical, a, b in ((True, xmin, xmax), (False, ymin, ymax)):
                for k in range(math.ceil(a/tick), math.floor(b/tick)+1):
                    p.setPen(QPen(QColor("#6330506c" if k == 0 else "#2830506c"), 1))
                    if vertical:
                        p.drawLine(self.screen((k*tick, ymin)), self.screen((k*tick, ymax)))
                    else:
                        p.drawLine(self.screen((xmin, k*tick)), self.screen((xmax, k*tick)))
        return tick

    def _floor_plan(self, p):
        """Draw one footprint per row. Stacked shelves, plants and roof would hide each aisle."""
        layout = self.layout_data
        hall = layout["hall"]
        p.setPen(QPen(QColor("#52677a"), 2))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawRect(QRectF(self.screen((hall["west_x_m"], hall["north_y_m"])),
                          self.screen((hall["east_x_m"], hall["south_y_m"]))))
        pad = layout["pad"]
        radius = pad["radius_m"] * self.scale
        p.setBrush(QColor("#65e6ffef"))
        p.setPen(QPen(QColor(ACCENT), 1.5, Qt.PenStyle.DashLine))
        p.drawEllipse(self.screen((pad["x"], pad["y"])), radius, radius)
        for i, rack in enumerate(layout["racks"]):
            selected = ("racks", i) == self.active and not self.record
            x, y = rack["x"], rack["y"]
            depth = rack["depth_m"]
            length = rack["bay_length_m"] * rack["bays"]
            rect = QRectF(self.screen((x, y + depth/2)), self.screen((x + length, y - depth/2)))
            p.setPen(QPen(QColor("#056c60" if selected else "#375f57"), 2 if selected else 1))
            p.setBrush(QColor("#11967c" if selected else "#42745f"))
            p.drawRect(rect)
            p.setPen(QPen(QColor("#90d7efe4"), 1))
            for b in range(1, rack["bays"]):
                col = rect.x() + b * rack["bay_length_m"] * self.scale
                p.drawLine(QPointF(col, rect.top()), QPointF(col, rect.bottom()))
            if rect.height() >= 13:
                p.setPen(QColor("white"))
                label_area = QRectF(rect.x(), rect.y(), rect.width()/rack["bays"], rect.height())
                if label_area.width() >= p.fontMetrics().horizontalAdvance(rack["id"]) + 4:
                    p.drawText(label_area, Qt.AlignmentFlag.AlignCenter, rack["id"])
        for i, lane in enumerate(self.lanes):
            y = lane["center_y_m"]
            half = lane["width_m"]/2
            for side, x in (("west_open", lane["start_x_m"]), ("east_open", lane["end_x_m"])):
                if not lane[side]:
                    p.setPen(QPen(QColor("#bc3b32"), 4))
                    p.drawLine(self.screen((x, y-half)), self.screen((x, y+half)))
            if 2 * half * self.scale > 14:
                active = ("aisles", i) == self.active and not self.record
                pos = self.screen((lane["end_x_m"], y)) + QPointF(18, -10)
                _chip(p, pos, lane["id"], color="white" if active else INK, bg=ACCENT if active else "#edffffff")

    def _route(self, p):
        """Repeated tier passes share XY. Keep the exact selected index and height visible."""
        drawn = set()
        for a, b in segment_paths(self.scene):
            leg = tuple(a), tuple(b)
            if leg in drawn:
                continue
            drawn.add(leg)
            p.setPen(QPen(QColor("#bc346694"), 1.4, Qt.PenStyle.DashLine))
            p.drawLine(self.screen(a), self.screen(b))
            if math.dist(a, b)*self.scale > 90:
                _arrow(p, self.screen(a*.67+b*.33), math.atan2(*(b-a)[::-1]), 7, "#32638d")
        labels = {}
        for i, wp in enumerate(self.scene["waypoints"]):
            labels.setdefault((wp["x"], wp["y"]), []).append(i)
        for point, ids in labels.items():
            pos = self.screen(point)
            if not self.layout_data:
                _chip(p, pos+QPointF(-17, 21), "W" + "/".join(map(str, ids)), color="#234d74")
            elif self.active[0] == "waypoints" and self.active[1] in ids and not self.record:
                wp = self.scene["waypoints"][self.active[1]]
                _chip(p, pos+QPointF(8, -29), f"W{wp.get('index', self.active[1]+1)}  ·  {wp['z']:g} m",
                      color="white", bg="#255782")

    def _geometry(self, p):
        for layer, edge, fill in (("boxes", "#677d96", "#475b80a0"), ("targets", "#be7825", "#80ffb738")):
            if not self.visible_layer(layer):
                continue
            if self.layout_data and layer == "boxes":
                self._floor_plan(p)
                continue
            p.setPen(QPen(QColor(edge), 1))
            p.setBrush(QColor(fill))
            objects = self.scene.get("world", {}).get(layer, [])
            for obj in boxes_at(objects, self.t) if self.record or self.read_only else objects:
                center, size = np.array(obj["center"][:2]), np.array(obj["size"][:2])
                if self.layout_data and max(size)*self.scale < 4:
                    p.drawEllipse(self.screen(center), 1.6, 1.6)
                else:
                    p.drawRect(QRectF(self.screen(center - size / 2), self.screen(center + size / 2)).normalized())
        demo = self.scene.get("world", {}).get("cylinder_demo")
        if demo and self.visible_layer("boxes"):
            low, high = room_bounds(demo, self.planning.anchor or (0, 0, 0))
            p.setPen(QPen(QColor("#677d96"), 2))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawRect(QRectF(self.screen(low), self.screen(high)).normalized())
            if pole := self.planning.cylinder:
                radius = pole["size"][0] * self.scale / 2
                p.setBrush(QColor("#dc4935"))
                p.drawEllipse(self.screen(pole["center"]), radius, radius)
        if self.planning.xyz is not None:
            p.setPen(QPen(QColor("#00abc5"), 2))
            p.drawPoints(QPolygonF([self.screen(point) for point in self.planning.xyz]))
        if self.planning.lines is not None:
            p.setPen(QPen(QColor("#ce36b2"), 3))
            for a, b in self.planning.lines.reshape(-1, 2, 3):
                p.drawLine(self.screen(a), self.screen(b))
        if self.preview is not None:
            pos = self.screen(self.preview)
            _arrow(p, pos, self.preview[5], 13, "#994174c1")
            _chip(p, pos + QPointF(10, 0), "预览", color=ACCENT)
        # Scene waypoints are not evidence of the real mission plan.
        if self.visible_layer("waypoints") and not (self.record and self.record.manifest.get("flight")):
            self._route(p)
        if self.visible_layer("tags"):
            for tag in self.scene["tags"]:
                pos = self.screen((tag["x"], tag["y"]))
                offset = QPointF(-61, -11) if self.layout_data else QPointF(-18, -45)
                _chip(p, pos + offset, "T" + str(tag["id"]))
        if self.visible_layer("fov") and len(self.fov) >= 3:
            p.setPen(QPen(QColor("#098964"), 1.6, Qt.PenStyle.DashLine))
            p.setBrush(QColor("#2600a383"))
            p.drawPolygon(QPolygonF([self.screen(xy) for xy in self.fov]))
        for key, xy in self._handles():
            pos = self.screen(xy)
            selected = key[:2] == self.active
            p.setPen(QPen(QColor(ACCENT), 2 if selected else 1))
            p.setBrush(QColor(ACCENT) if selected else QColor("#d4ffffff"))
            p.drawEllipse(pos, 5 if selected else 3, 5 if selected else 3)
        if isinstance(self.grabbed, tuple) and self.mouse_at is not None:
            p.setPen(QPen(QColor(ACCENT), 2, Qt.PenStyle.DashLine))
            p.drawLine(self.drag_start, self.mouse_at)
            p.drawEllipse(self.mouse_at, 5, 5)

    def _track_image(self):
        """Rasterize long A/B paths once per view. Picking still uses the full time series."""
        ratio = self.devicePixelRatioF()
        visible = tuple(k for k in STREAMS if self.visible_layer(k))
        view = (self.size(), ratio, self.scale, *self.centre, visible)
        if self.track_layer is None or self.track_layer[0] != view:
            image = QImage(self.size() * ratio, QImage.Format.Format_ARGB32_Premultiplied)
            image.setDevicePixelRatio(ratio)
            image.fill(Qt.GlobalColor.transparent)
            with QPainter(image) as painter:
                painter.setRenderHint(QPainter.RenderHint.Antialiasing)
                painter.translate(self.screen([0, 0]))
                painter.scale(self.scale, -self.scale)
                for (run, key), (_, path) in self.tracks.items():
                    if key in visible:
                        style = Qt.PenStyle.SolidLine if run is self.record else Qt.PenStyle.DashLine
                        pen = QPen(QColor(STREAMS[key][1]), 1.7, style)
                        pen.setCosmetic(True)
                        painter.setPen(pen)
                        painter.drawPath(path)
            self.track_layer = view, image
        return self.track_layer[1]

    def _trajectories(self, p):
        if self.tracks:
            p.drawImage(0, 0, self._track_image())
        if self.visible_layer("extension"):
            segment = virtual_segment(self.record, self.t)
            if segment is not None:
                p.setPen(QPen(QColor("#9840cd"), 2.1, Qt.PenStyle.DashLine))
                p.drawLine(self.screen(segment[0]), self.screen(segment[1]))
        factor = int(self.factor.currentText()[1:])
        for key, (_, color) in reversed(STREAMS.items()):
            sample = self.rows.get(key)
            if not self.visible_layer(key) or not sample:
                continue
            xy = np.array(sample["pose"][:2])
            if key in self.origins:
                origin = np.array(self.origins[key])
                xy = origin + (xy-origin) * factor
                p.setPen(QPen(QColor(color), 1.8))
                p.drawLine(self.screen(origin), self.screen(xy))
            _arrow(p, self.screen(xy), sample["pose"][5], 13 if key == "truth" else 8, color)
        key = self.other.pose_stream if self.other else "truth"
        if self.other_rows.get(key) and self.visible_layer(key):
            point = self.screen(self.other_rows[key]["pose"])
            p.setPen(QPen(QColor(STREAMS[key][1]), 2, Qt.PenStyle.DashLine))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(point, 12, 12)
            _chip(p, point+QPointF(10, 7), "B")
        if factor > 1:
            _chip(p, QPointF(10, 10), f"偏差 ×{factor}  ·  轨迹原比例", color=ACCENT)

    def _ruler(self, p, tick):
        chip_y = self.height()-31
        end = 18 + tick*self.scale
        p.setBrush(QColor("#ebffffff"))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawRoundedRect(QRectF(8, chip_y, end+75, 23), 4, 4)
        p.setPen(QPen(QColor(INK), 2))
        p.drawLine(QPointF(18, chip_y+14), QPointF(end, chip_y+14))
        for x in (18, end):
            p.drawLine(QPointF(x, chip_y+9), QPointF(x, chip_y+17))
        p.drawText(QPointF(end+8, chip_y+17), f"{tick:g} m")
        if self.mouse_at:
            x, y = self.world(self.mouse_at)
            _chip(p, QPointF(self.width()-205, chip_y), f"X {x:.3f}    Y {y:.3f} m")
        if self.ruler_points:
            a = self.ruler_points[0]
            b = self.ruler_points[-1] if len(self.ruler_points) == 2 else self.world(self.mouse_at or self.screen(a))
            p.setPen(QPen(QColor("#084b8a"), 2, Qt.PenStyle.DashLine))
            p.drawLine(self.screen(a), self.screen(b))
            _chip(p, self.screen((a+b)/2)+QPointF(5, 5), f"{math.dist(a,b):.4f} m")
        _chip(p, QPointF(self.width()-100, 9), "+Y ↑    +X →")
        ref = self.rows.get("reference")
        if ref and ref.get("waypoint") is not None and ref["waypoint"] >= 0:
            target = ref["waypoint"]
            direction = f"W{target-1} → W{target}" if target else "W0"
            if ref.get("progress") is not None:
                direction += f"    {ref['progress']:.1%}"
            _chip(p, QPointF(self.width()-158, 33), direction)

    def paintEvent(self, _event):
        if self.scene is None:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        if self.ground is not None:
            if self.background is None:
                self.background = image_bgr(self.ground.map_image(self.bounds(), self.width(), self.height()))
            p.drawImage(0, 0, self.background)
        else:
            p.fillRect(self.rect(), QColor("#edf1f5"))
            _chip(p, QPointF(12, 22), self.error, color="#9e3a23")
        tick = self._grid(p)
        self._geometry(p)
        self._trajectories(p)
        self._ruler(p, tick)
        if self.ground and self.ground.scene["background"].get("baked"):
            _chip(p, QPointF(8, 34), "原貌底图  ·  编辑黑线或 Tag 将切换到分层纹理", color="#915200")
        p.end()
