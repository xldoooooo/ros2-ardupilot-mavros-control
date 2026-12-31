"""Optional Qt Quick 3D observer. No control, ROS or sensor publication.

A scene unit is one centimetre, so Qt's built-in 100-unit cube has metre
dimensions at unit scale. The same conversion applies to FCU-local geometry.
"""

from __future__ import annotations

from itertools import pairwise, product
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from PySide6.QtCore import QUrl, Signal
from PySide6.QtGui import QMatrix3x3, QQuaternion, QVector3D
from PySide6.QtQuick3D import QQuick3DGeometry
from PySide6.QtQuickWidgets import QQuickWidget

from .camera import camera_transform
from .factory import checked_asset, fixed_boxes
from .geometry import boxes_at, room_bounds
from .ground import Ground, tag_extent
from .inspection_media.gimbal import HEIGHT, WIDTH, _plate
from .scanner import DEFAULT_BODY
from .scene import line_paths

# ENU to right-handed Qt (+Y up, -Z forward). Optical cameras look down +Z.
BASIS = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
OPTICAL = np.diag([1, -1, -1])
CENTIMETRES = 100


def position(xyz):
    """Map a world or body-local point to Qt scene units."""
    return QVector3D(*(CENTIMETRES * (BASIS @ xyz)))


def _quaternion(rotation):
    return QQuaternion.fromRotationMatrix(QMatrix3x3(rotation.flatten().tolist()))


def aircraft(pose):
    """Rotate the FLU airframe once, including all child optics."""
    if pose is None:
        return None
    rotation, center = camera_transform(pose, np.eye(4))
    return {"at": position(center), "rotation": _quaternion(BASIS @ rotation @ BASIS.T)}


def frustum(width, height, k, mount):
    """Asymmetric pinhole bounds at depth one, including the pixel-centre shift."""
    fx, fy = k[0][0], k[1][1]
    cx, cy = k[0][2] + 0.5, k[1][2] + 0.5
    mount = np.asarray(mount)
    return {
        "at": position(mount[:3, 3]),
        "rotation": _quaternion(BASIS @ mount[:3, :3] @ OPTICAL),
        "aspect": width / height,
        "left": -cx / fx,
        "right": (width - cx) / fx,
        "top": cy / fy,
        "bottom": (cy - height) / fy,
    }


def _gimbal(options):
    # Default optical right, down, forward in a forward-facing FLU mount.
    rotation, _ = camera_transform([0.0, 0.0, 0.0, *np.radians(options["rpy_deg"])], np.eye(4))
    mount = np.eye(4)
    mount[:3, 3] = options["offset"]
    mount[:3, :3] = rotation @ [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    focal = float((WIDTH / 2) / np.tan(np.radians(options["hfov_deg"]) / 2))
    return frustum(WIDTH, HEIGHT, [[focal, 0, WIDTH / 2], [0, focal, HEIGHT / 2]], mount)


def solid(center, size, color, *, shape="#Cube", lit=True):
    return {
        "at": position(center),
        "scale": QVector3D(size[0], size[2], size[1]),
        "color": color,
        "shape": shape,
        "rotation": QQuaternion(),
        "lit": lit,
    }


def _beam(a, b, width, color):
    delta = b - a
    rotate = QQuaternion.rotationTo(QVector3D(1, 0, 0), delta)
    return {
        "at": (a + b) * 0.5,
        "scale": QVector3D(delta.length() / CENTIMETRES, width, width),
        "rotation": rotate,
        "shape": "#Cube",
        "color": color,
        "lit": False,
    }


def _frustum_edges(camera, color):
    """A one-metre-length wire frame for each mounted camera."""
    origin = camera["at"]
    corners = []
    for side, edge in (("left", "top"), ("right", "top"), ("right", "bottom"), ("left", "bottom")):
        ray = QVector3D(camera[side], camera[edge], -1)
        end = origin + camera["rotation"].rotatedVector(ray) * CENTIMETRES
        corners.append(end)
        yield _beam(origin, end, 0.007, color)
    for a, b in pairwise(corners + [corners[0]]):
        yield _beam(a, b, 0.007, color)


def _body(world):
    shape = {**DEFAULT_BODY, **world.get("body", {})}
    hub = shape["hub_xy_m"]
    diameter = 2 * shape["rotor_radius_m"]
    yield solid([0, 0, 0], [0.29, 0.18, 0.11], "#203346")
    yield solid([0.15, 0, 0.015], [0.05, 0.15, 0.07], "#fc6037", lit=False)
    for x in (-hub, hub):
        for y in (-hub, hub):
            yield _beam(position([0, 0, 0]), position([x, y, 0.04]), 0.032, "#203346")
            yield solid([x, y, 0.06], [diameter, diameter, 0.015], "#018a83", shape="#Cylinder")


def _optics(down, gimbal):
    if down:
        yield from _frustum_edges(down, "#009c67")
    if gimbal:
        yield from _frustum_edges(gimbal, "#ef8523")


def _envelope(world):
    """Use the same FCU-local bounding spheres as the independent clearance evaluator."""
    shape = {**DEFAULT_BODY, **world.get("body", {})}
    hub = shape["hub_xy_m"]
    yield solid([0, 0, 0], [2 * shape["body_radius_m"]] * 3, "#ec3551", shape="#Sphere", lit=False)
    for x in (-hub, hub):
        for y in (-hub, hub):
            yield solid([x, y, 0], [2 * shape["rotor_radius_m"]] * 3, "#ec3551", shape="#Sphere", lit=False)
    if world.get("crop"):
        from .factory.propeller import guard_rails

        for _, center, size in guard_rails(shape):
            yield solid(center, size, "#ffac39", lit=False)


def _section(box):
    kind = box.get("kind")
    aisle = kind in ("rack", "foliage", "post", "trough", "blower", "light")
    return {"aisle": aisle, "roof": kind == "ceiling", "fixed": not aisle and kind != "wall"}


def _section_key(box):
    # RuntimeLoader strips names. Match a translated mesh by its centre rounded to millimetres.
    return ",".join(str(int(np.floor(v*1000 + .51))) for v in BASIS @ box["center"])


def _building(boxes):
    for box in boxes:
        for block in _structure(box):
            block.update(_section(box))
            yield block


def _demo_room(demo, anchor, cylinder):
    """Draw the inner edges instead of opaque walls that would hide the aircraft."""
    low, high = room_bounds(demo, anchor or (0, 0, 0))
    for corner in product(*zip(low, high, strict=True)):
        for i in range(3):
            if corner[i] == low[i]:
                end = list(corner)
                end[i] = high[i]
                yield _beam(position(corner), position(end), .018, "#677d96")
    if cylinder:
        yield solid(cylinder["center"], cylinder["size"], "#dc4935", shape="#Cylinder")


def _structure(item):
    """Simplified visual rack details inside the declared collision bounds."""
    x, y, z = item["center"]
    w, d, h = item["size"]
    if item.get("kind") != "rack":
        color = "#628337" if item.get("kind") == "foliage" else "#91a6b9"
        yield solid([x, y, z], [w, d, h], color)
        return
    count = max(1, round(w / 2))
    pitch = w / count
    height = h / 4
    for level in range(4):
        base = z - h / 2 + height * level
        yield solid([x, y, base + 0.05 * height], [w, d, 0.1 * height], "#da7435")
        for i in range(count):
            center = [x - w / 2 + (i + 0.5) * pitch, y, base + 0.47 * height]
            color = ("#cbac79", "#a0b8c9", "#577b98", "#d7c2a5")[(i + level) % 4]
            yield solid(center, [0.88 * pitch, 0.92 * d, 0.69 * height], color)
    for i in range(count + 1):
        yield solid([x + (w - 0.04 * pitch) * (i / count - 0.5), y, z], [0.04 * pitch, d, h], "#214969")


def _bounds(scene):
    points = [[p["x"], p["y"]] for key in ("waypoints", "tags") for p in scene[key]]
    if demo := scene.get("world", {}).get("cylinder_demo"):
        points.extend((demo["lower"][:2], demo["upper"][:2]))
    for path in line_paths(scene):
        points.extend(path)
    for item in scene.get("world", {}).get("boxes", []):
        center = np.array(item["center"][:2])
        size = np.array(item["size"][:2])
        points.extend((center - size / 2, center + size / 2))
    if bounds := scene["background"].get("bounds"):
        if scene.get("world", {}).get("model") == "factory":
            return np.array(bounds[:2]), np.array(bounds[2:])
        points.extend((bounds[:2], bounds[2:]))
    points = points or [[0, 0]]
    return np.min(points, axis=0) - 1, np.max(points, axis=0) + 1


def _guides(scene):
    z = scene["ground_z"]
    origin = position([0.0, 0.0, z + 0.03])
    for axis, color in zip(np.eye(3), ("#ce4149", "#198556", "#2069ce")):
        yield _beam(origin, origin + position(axis * 0.7), 0.02, color)
    points = [[p["x"], p["y"], p["z"]] for p in scene["waypoints"]]
    for point in points:
        yield solid(point, [0.14] * 3, "#ffc630", shape="#Sphere", lit=False)
    for i, j in scene.get("segments", pairwise(range(len(points)))):
        if points[i] != points[j]:
            yield _beam(position(points[i]), position(points[j]), 0.027, "#148bd1")
    for tag in scene["tags"]:
        x, y = tag["x"], tag["y"]
        h = tag.get("z", z) + 0.002
        r = tag_extent(tag) * 0.8
        corners = [position([x + i * r, y + j * r, h]) for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        for a, b in pairwise(corners + [corners[0]]):
            yield _beam(a, b, 0.015, "#1ba377")


def _plate_backing(target):
    """Recess only the displayed support. Keep the calibrated print and rear face fixed."""
    x, y, z = target["center"]
    w, d, h = target["size"]
    normal = target.get("normal_y", -1)
    gap = min(0.0005, d / 4)  # Depth separation prevents coplanar flicker even on a thin plate.
    return solid([x, y - normal * gap / 2, z], [w, d - gap, h], "#26364a")


def _textures(scene, lower, upper, folder):
    """Rasterize the same physical ground layers, oversampling each print locally."""
    # ground_station and playback can overlay a different route. Its waypoints must never
    # be interpreted as edits to the frozen L1 survey when drawing textures.
    physical = scene
    if scene.get("layout_hash"):
        physical = {k: scene[k] for k in ("ground_z", "background", "lines", "tags", "occluders")}
    floor = Ground(physical)
    z = scene["ground_z"]
    tilt = QQuaternion.fromAxisAndAngle(1, 0, 0, -90)

    def plane(name, image, center, scale, rotation=tilt):
        path = folder / f"{name}.png"
        if not cv2.imwrite(str(path), image):
            raise OSError(f"无法生成三维纹理 {path}")
        return {
            "plate": name.startswith("target-"),
            "ground": name == "floor",
            "at": position(center),
            "scale": QVector3D(*scale, 1),
            "rotation": rotation,
            "url": QUrl.fromLocalFile(str(path)),
        }

    size = upper - lower
    pixels = np.ceil(size * min(100, 4096 / max(size))).astype(int)
    yield plane("floor", floor.map_image([*lower, *upper], *pixels), [*(0.5 * (lower + upper)), z - 0.0005], size)
    for i, tag in enumerate(scene["tags"]):
        center = np.array([tag["x"], tag["y"]])
        half = tag_extent(tag) * 0.72  # Keep the entire print at any yaw.
        image = floor.map_image([*(center - half), *(center + half)], 512, 512)
        yield plane(f"tag-{i}", image, [*center, tag.get("z", z)], [2 * half] * 2)
    for i, target in enumerate(scene.get("world", {}).get("targets", [])):
        x, y, h = target["center"]
        w, d, height = target["size"]
        board = _plate(target["id"])
        # A Qt +Z rectangle faces ENU -Y. Reverse both normal and reading order on the opposite rack.
        normal = target.get("normal_y", -1)
        rotation = QQuaternion.fromAxisAndAngle(0, 1, 0, 180) if normal > 0 else QQuaternion()
        yield plane(f"target-{i}", board, [x, y + normal * d/2, h], [w, height], rotation)


class _Vertices(QQuick3DGeometry):
    """Pack registered points or trajectory line pairs in a single GPU buffer."""

    def __init__(self, primitive):
        super().__init__()
        self.samples = None
        self.setStride(12)  # XYZ float32.
        self.setPrimitiveType(primitive)
        self.addAttribute(self.Attribute.Semantic.PositionSemantic, 0, self.Attribute.ComponentType.F32Type)

    def display(self, points):
        if self.samples is not points:
            self.samples = points
            if points is not None and len(points):
                xyz = (points @ BASIS.T * CENTIMETRES).astype(np.float32)
                self.setVertexData(xyz.tobytes())
                self.setBounds(QVector3D(*xyz.min(axis=0)), QVector3D(*xyz.max(axis=0)))
                self.update()
        return self if points is not None and len(points) else None


class WorldView(QQuickWidget):
    """Qt Quick observer sharing its physical scene with the dual-camera benchmark."""

    warning = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.folder = None
        self.dynamic = []
        self.dynamic_time = -1.
        self.farm = self.demo = None
        self.wind = [_Vertices(QQuick3DGeometry.PrimitiveType.Lines) for _ in range(4)]
        self.setResizeMode(self.ResizeMode.SizeRootObjectToView)
        self.setSource(QUrl.fromLocalFile(str(Path(__file__).with_name("workbench") / "World.qml")))
        if self.status() != self.Status.Ready:
            raise RuntimeError(" ".join(e.toString() for e in self.errors()))
        self.root = self.rootObject()
        self.cloud = _Vertices(QQuick3DGeometry.PrimitiveType.Points)
        self.trajectory = _Vertices(QQuick3DGeometry.PrimitiveType.Lines)
        self.track_a = _Vertices(QQuick3DGeometry.PrimitiveType.Lines)
        self.track_b = _Vertices(QQuick3DGeometry.PrimitiveType.Lines)
        self.root.loadErrorChanged.connect(self._asset_error)
        self.setToolTip("左键旋转 · 右键平移 · 滚轮缩放 · 双击复位。绿框下视，橙框云台，蓝线航线。")

    def _asset_error(self):
        message = self.root.property("loadError")
        if message:
            self.warning.emit(f"GLB 加载失败，显示简化几何  {message}")

    def set_scene(self, scene, camera, *, fit=True):
        """Refresh physical surfaces independently from the calibration table."""
        world = scene.get("world", {})
        down = frustum(camera["width"], camera["height"], camera["K"], camera["T_fcu_camera"]) if camera else None
        camera_options = world.get("cameras", {}).get("gimbal") if camera else None
        gimbal = _gimbal(camera_options) if camera_options else None
        lower, upper = _bounds(scene)
        center = position([*(0.5 * (lower + upper)), scene["ground_z"] + 1.5])
        folder = TemporaryDirectory(prefix="world-textures-")
        textures = list(_textures(scene, lower, upper, Path(folder.name)))
        asset = world.get("asset")
        factory = world.get("model") == "factory"
        plane = None
        if factory:
            try:
                asset = checked_asset(world, "hall")
            except (KeyError, ValueError, TypeError) as exc:
                self.warning.emit(f"厂房已切换到简化几何  {exc}")
                asset = None
            try:
                plane = checked_asset(world, "aircraft")
            except (KeyError, ValueError, TypeError) as exc:
                self.warning.emit(f"飞机已切换到简化几何  {exc}")
        elif asset and not Path(asset).is_file():
            self.warning.emit(f"GLB 不存在，显示简化几何  {asset}")
            asset = None
        static = fixed_boxes(world)
        self.demo = world.get("cylinder_demo")
        self._room_state = None
        self.dynamic = [b for b in world.get("boxes", []) if b.get("active_s") or b.get("velocity_m_s")]
        self.dynamic_time = -1.
        self.root.setProperty("moving", list(_building(self.dynamic)))
        labels = [
            {"at": position([t["x"], t["y"], t.get("z", scene["ground_z"])]), "text": f"Tag {t['id']}"}
            for t in scene["tags"]
        ]
        data = {
            "labels": labels,
            "building": list(_building(static)),
            "factory": bool(factory and asset),
            "plants": bool(world.get("crop")),
            "sections": {_section_key(b): _section(b) for b in static},
            "guides": list(_guides(scene)),
            "targets": [_plate_backing(i) for i in world.get("targets", [])],
            "origin": position(world.get("origin", [0, 0, 0])),
            "asset": QUrl.fromLocalFile(str(asset)) if asset else "",
            "plane": QUrl.fromLocalFile(str(plane)) if plane else "",
            "focus": center,
            "range": float(max(4, max(upper - lower) * 0.88) * CENTIMETRES),
            "body": list(_body(world)),
            "frusta": list(_optics(down, gimbal)),
            "envelope": list(_envelope(world)),
            "textures": textures,
            "down": down,
            "gimbal": gimbal,
        }
        farm = None
        if world.get("crop") and asset and world.get("quality") != "light":
            from .factory.quick import Greenhouse
            from .factory.rig import brackets

            try:
                farm = Greenhouse(world, asset, plane, Path(folder.name))
                data["crop"] = farm.data
                data["targets"].extend(solid(c, s, "#707a82") for c, s in brackets(world))
            except (OSError, KeyError, RuntimeError, ValueError) as exc:
                self.warning.emit(f"动态效果不可用，保留静态模型  {exc}")
        self.root.setProperty("scene", data)
        self.farm = farm
        self.root.setProperty("windGlyphs", [])
        self.root.setProperty("rotors", [])
        self.folder = folder
        if fit:
            self.root.resetView()

    def set_view(self, mode):
        changed = self.root.property("mode") != mode
        self.root.setProperty("mode", mode)
        if changed and mode == "机体":
            self.root.resetView()

    def tracks(self, a, b):
        self.root.setProperty("trackA", self.track_a.display(a))
        self.root.setProperty("trackB", self.track_b.display(b))

    def planning(self, t, xyz, lines, *, anchor=None, cylinder=None):
        if self.demo and self._room_state != (anchor, cylinder):
            self._room_state = anchor, cylinder
            self.root.setProperty("moving", list(_demo_room(self.demo, anchor, cylinder)))
        elif self.dynamic and self.dynamic_time != t:
            moving = boxes_at(self.dynamic, t) if t >= 0 else self.dynamic
            self.root.setProperty("moving", list(_building(moving)))
            self.dynamic_time = t
        self.root.setProperty("cloud", self.cloud.display(xyz))
        self.root.setProperty("trajectory", self.trajectory.display(lines))

    def animate(self, pose, t, *, record=None, inputs=None, timeline=None):
        """Use the same recorded drive stream as EGL, including pre-roll before a seek."""
        if not self.farm or pose is None:
            return
        motion = self.farm.motion
        if record is not None:
            timeline = record.streams.get("drive") or record.streams.get(record.pose_stream, [])
        if timeline is not None:
            motion.seek(timeline, t)
        else:
            motion.advance(inputs or {"pose": pose, "t": t})
        self.farm.sync(self.root, pose)
        if self.root.property("windDebug"):
            diagrams = [buf.display(data) for buf, data in zip(self.wind, self.farm.vectors())]
            points = np.linspace(0, np.pi*2, 65)
            radius = motion.plants.radius
            circle = np.column_stack((np.cos(points), np.sin(points), np.zeros_like(points))) * radius
            rotation, center = camera_transform(pose, np.eye(4))
            # Illustrate the Gaussian wake width (one sigma), not a contact boundary.
            rings = [circle + hub for hub in motion.plants.hubs]
            if motion.plants.rpm.max() > 10:
                for depth in (.25, .5, .75):
                    spread = .81 + .15*depth/radius
                    rings.extend(circle * spread + hub - [0, 0, depth] for hub in motion.plants.hubs)
            rings = np.asarray(rings)
            lines = np.stack((rings[:, :-1], rings[:, 1:]), axis=2).reshape(-1, 3)
            diagrams.append(self.wind[3].display(lines @ rotation.T + center))
            self.root.setProperty("windGlyphs", diagrams)

    def display(self, pose, preview=None, marks=()):
        """Accept observer poses only. Missing samples hide the aircraft."""
        self.root.setProperty("vehicle", aircraft(pose))
        if self.farm and pose is not None and self.farm.motion.plants.t is None:
            self.farm.sync(self.root, pose)
        self.root.setProperty("preview", aircraft(preview))
        self.root.setProperty("marks", list(marks))
