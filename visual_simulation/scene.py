"""Metric ground geometry shared by the headless runner and scene editor.

World X/Y are east/north. Distances are metres and YAML angles are degrees.
This module needs neither camera assets nor ROS, SITL, Qt or OpenCV.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
from itertools import pairwise
from pathlib import Path

import numpy as np
import yaml

SCENES = Path(__file__).with_name("scenes")
DEFAULT_WIDTH = 0.015  # Measured tape width (m).
TAG_FAMILIES = {"tag16h5": 30, "tag25h9": 35, "tag36h10": 2320, "tag36h11": 587}


def read_document(path):
    """Accept UE's optional UTF-8 BOM and parse exponent-form JSON numbers as numbers."""
    data = path.read_text(encoding="utf-8-sig")
    return json.loads(data) if path.suffix.lower() == ".json" else yaml.safe_load(data)


def _asset_paths(scene, base, *, saving):
    """Resolve against the scene file, including when saving a copy elsewhere."""
    world = scene.get("world", {})
    if world.get("asset"):
        path = Path(world["asset"]).expanduser()
        world["asset"] = os.path.relpath(path, base) if saving else str((base / path).resolve())
    for layer in (scene["background"], *scene["tags"], *scene.get("configured_tags", [])):
        for key in ("texture", "editable_texture"):
            if not layer.get(key):
                continue
            path = Path(layer[key]).expanduser()
            if saving:
                layer[key] = os.path.relpath(path, base)
            else:
                layer[key] = str((base / path).resolve())


def tag_texture(tag):
    """A photographed code cannot be relabeled by editing its numeric ID."""
    family = tag.get("family", "tag36h11")
    if tag.get("texture_id", tag["id"]) != tag["id"] or tag.get("texture_family", family) != family:
        return None
    return tag.get("texture")


def geometry_signature(scene):
    """Identify baked features by actual geometry, independent of asset location."""
    def physical_mark(mark):
        # Empty editor fields and disabled patches leave baked pixels unchanged.
        result = dict(mark)
        defects = [d for d in result.pop("defects", []) if d.get("strength", 1) > 0]
        if defects:
            result["defects"] = defects
        return result

    tags = []
    for tag in scene.get("tags", []):
        physical = physical_mark(tag)
        physical.pop("texture_id", None)
        physical.pop("texture_family", None)
        physical["texture"] = Path(tag_texture(tag) or "").name
        tags.append(physical)
    lines = [physical_mark(line) for line in _line_specs(scene)]
    # Sub-nanometre interpolation differences across NumPy builds are not edits.
    geometry = [tags, lines, [path.round(9).tolist() for path in line_paths(scene)]]
    return hashlib.sha256(json.dumps(geometry, sort_keys=True).encode()).hexdigest()


def _recorded_mesh(path, layout):
    """A portable L1 omits the generator revision. The recording beside it freezes that choice."""
    if path is None or path.name != "scene.yaml":
        return None
    manifest = path.with_name("manifest.json")
    if not manifest.is_file():
        return None
    from .layout import layout_hash

    frozen = read_document(manifest)["scene"]
    world = frozen["world"]
    digest = layout_hash(layout)
    if digest != layout_hash(world["layout"]) or digest != frozen.get("layout_hash", digest):
        raise ValueError("scene.yaml 与冻结布局不符，请将编辑后的布局另存到航次外")
    revision = world["crop"].get("mesh_version", 1)
    if revision is None:
        raise ValueError("存档场景的原生几何版本不能为空")
    return revision


def load_scene(name_or_path="standard", *, rig=None) -> dict:
    """Read a named example or a YAML/JSON scene. Asset paths become absolute."""
    if isinstance(name_or_path, dict):
        path = None
        scene, base = copy.deepcopy(name_or_path), Path.cwd()
    else:
        path = Path(name_or_path).expanduser()
        if not path.exists() and path.name == str(path) and not path.suffix:
            path = SCENES / f"{path}.yaml"
        scene, base = read_document(path), path.parent
    if not isinstance(scene, dict):
        raise TypeError("场景须为 YAML 或 JSON 对象")
    if "schema_version" in scene or "layout_id" in scene or "racks" in scene:
        from .layout import layout_scene

        return layout_scene(scene, mesh_version=_recorded_mesh(path, scene), rig=rig)
    if isinstance(scene.get("world"), dict) and "layout" in scene["world"]:
        from .layout import layout_scene, scene_layout

        # A layout has a single source of truth. Never substitute single-aisle
        # beds for the shared rows or silently keep a route from an old revision.
        if scene.get("version") != 1:
            raise ValueError(f"不支持的场景版本 {scene.get('version')}")
        # A missing revision on an expanded archive means v1. A new L1 above uses today's default.
        version = scene["world"]["crop"].setdefault("mesh_version", 1)
        if version is None:
            raise ValueError("存档场景的原生几何版本不能为空")
        rebuilt = layout_scene(scene_layout(scene), mesh_version=version, rig=rig)
        for key in ("body", "boxes", "crop", "origin"):
            if scene["world"].get(key) != rebuilt["world"].get(key):
                raise ValueError(f"world.{key} 与布局不符，请编辑布局后重新生成物理场景")
        return rebuilt
    scene.setdefault("version", 1)
    scene.setdefault("name", "untitled")
    scene.setdefault("ground_z", 0.0)
    scene.setdefault("background", {})
    for key in ("waypoints", "lines", "tags", "occluders"):
        scene.setdefault(key, [])
    world = scene.get("world")
    if isinstance(world, dict) and "crop" in world:
        from .factory.crops import beds

        authored = [b for b in world.get("boxes", []) if b.get("generated") != "crop"]
        world["boxes"] = [*authored, *beds(world["crop"])]
    validate_scene(scene)
    scene["lines"] = _line_specs(scene)
    _asset_paths(scene, base, saving=False)
    background = scene["background"]
    if (background.get("baked") and background.get("editable_texture")
            and background.get("baked_geometry") != geometry_signature(scene)):
        # The original photo already contains the old features. Never paint
        # edits over it or leave a removed print visible in the background.
        background.update(texture=background["editable_texture"], baked=False)
    return scene


def save_scene(scene, path) -> None:
    """Save editable geometry and portable paths without changing the live scene."""
    target = Path(path).expanduser()
    snapshot = load_scene(scene)
    snapshot = editable_scene(snapshot)
    if "schema_version" in snapshot:
        from .layout import save_layout

        save_layout(snapshot, target)
        return
    _asset_paths(snapshot, target.parent, saving=True)
    if target.suffix.lower() == ".json":
        data = json.dumps(snapshot, indent=2, ensure_ascii=False, allow_nan=False)
    else:
        data = yaml.safe_dump(snapshot, sort_keys=False, allow_unicode=True)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(data, encoding="utf-8")


def editable_scene(scene):
    """Keep procedural planting parameters, not hundreds of derived AABBs, in the YAML editor."""
    world = scene.get("world", {})
    if "layout" in world:
        from .layout import scene_layout

        return scene_layout(scene)
    if world.get("crop"):
        boxes = [b for b in world["boxes"] if b.get("generated") != "crop"]
        return dict(scene, world=dict(world, boxes=boxes))
    return scene


def _number(value, name, *, positive=False):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or (positive and value <= 0)):
        raise ValueError(f"{name} 须为{'正' if positive else ''}有限数值")
    return float(value)


def _points(value, name, minimum=2):
    points = np.asarray(value, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 2 or len(points) < minimum
            or not np.isfinite(points).all()):
        raise ValueError(f"{name} 至少需要 {minimum} 个有限 [x, y] 坐标")
    return points


def _index(value, limit, name):
    if not isinstance(value, int) or isinstance(value, bool) or not 0 <= value < limit:
        raise ValueError(f"{name} 索引无效 {value}，共有 {limit} 项，从 0 开始")
    return value


def segment_paths(scene) -> list[np.ndarray]:
    """Return directed waypoint segments. An explicit empty list means no legs."""
    wp = scene.get("waypoints", [])
    legs = scene.get("segments", zip(range(len(wp) - 1), range(1, len(wp))))
    paths = []
    for start, end in legs:
        points = [wp[_index(i, len(wp), "航点")] for i in (start, end)]
        paths.append(np.array([[p["x"], p["y"]] for p in points], dtype=float))
    return paths


def tag_corners(tag) -> np.ndarray:
    """Return official TL/TR/BR/BL, +X towards the print top and +Y left."""
    theta = math.radians(tag.get("yaw_deg", 0.0))
    c, s = math.cos(theta), math.sin(theta)
    x, y = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]).T * (tag["size"] / 2)
    return np.column_stack((tag["x"] + c * x - s * y, tag["y"] + s * x + c * y,
                            np.full(4, tag.get("z", 0.0))))


def _line_specs(scene):
    """[start_m, end_m] is shorthand for an interval on segment zero."""
    items = scene.get("lines", [])
    if len(items) == 2 and all(isinstance(n, (float, int)) for n in items):
        items = [items]
    lines = []
    for item in items:
        if isinstance(item, (tuple, list)) and len(item) == 2:
            item = {"segment": 0, "start": item[0], "end": item[1], "width": DEFAULT_WIDTH}
        if not isinstance(item, dict):
            raise TypeError("黑线段须为对象或 [起点距离, 终点距离]")
        lines.append(item)
    return lines


def _route_interval(legs, line):
    key = line["segment"]
    indices = key if isinstance(key, list) else [key]
    pieces = [legs[_index(i, len(legs), "航段")] for i in indices]
    if not pieces or any(np.linalg.norm(a[1] - b[0]) > 1e-9 for a, b in pairwise(pieces)):
        raise ValueError("跨航段定义需给出首尾连续的有向航段")
    vertices = np.vstack([pieces[0][0], *[leg[1] for leg in pieces]])
    distances = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(vertices, axis=0), axis=1))]
    start, end = (_number(line.get(key), key) for key in ("start", "end"))
    lo, hi = sorted((start, end))
    if lo < 0 or hi > distances[-1] + 1e-9 or np.any(np.diff(distances) <= 0):
        raise ValueError(f"起止距离超出航段 [0, {distances[-1]:g}] m 或航段为零长")
    d = np.r_[lo, distances[(distances > lo) & (distances < hi)], hi]
    result = np.column_stack([np.interp(d, distances, axis) for axis in vertices.T])
    return result if end >= start else result[::-1]


def offset_path(points, offset):
    """Miter adjacent left normals, with a bounded join for a reversing route."""
    vectors = np.diff(points, axis=0)
    normals = vectors[:, ::-1] * [-1, 1] / np.linalg.norm(vectors, axis=1)[:, None]
    joins = (normals[:-1] + normals[1:]) / 2
    joins /= np.maximum(np.sum(joins ** 2, axis=1, keepdims=True), 0.25)
    return points + np.vstack((normals[0], joins, normals[-1])) * np.asarray(offset)[..., None]


def line_paths(scene) -> list[np.ndarray]:
    """Resolve paths to world coordinates. Bend is the midpoint sagitta in metres."""
    legs = segment_paths(scene)
    result = []
    for line in _line_specs(scene):
        _number(line.get("width", DEFAULT_WIDTH), "width", positive=True)
        if "segment" in line:
            points = _route_interval(legs, line)
        else:
            points = _points(line.get("points", [line.get("start"), line.get("end")]), "lines")
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if (lengths <= 0).any():
            raise ValueError("线段起止点应不同，空场景请设 lines: []")
        offset = _number(line.get("offset", 0.0), "offset")
        bend = _number(line.get("bend", 0.0), "bend")
        if bend:
            d = np.r_[0.0, np.cumsum(lengths)] / lengths.sum()
            u = np.unique(np.r_[d, np.linspace(0.0, 1.0, 33)])
            u = u[np.r_[True, np.diff(u) > 1e-12]]
            points = np.column_stack([np.interp(u, d, axis) for axis in points.T])
            points = offset_path(points, offset + 4 * bend * u * (1 - u))
        elif offset:
            points = offset_path(points, offset)
        result.append(points)
    return result


def _validate_world(world):
    """The optional model is decorative. Collision and camera geometry are metric."""
    def vector(values, key, positive=False):
        if not isinstance(values, list) or len(values) != 3:
            raise ValueError(f"world.{key} 需要三个分量")
        for value in values:
            _number(value, key, positive=positive)

    if not isinstance(world, dict):
        raise TypeError("world 须为对象")
    vector(world.get("origin", [0, 0, 0]), "origin")
    if world.get("asset") and Path(world["asset"]).suffix.lower() != ".glb":
        raise ValueError("world.asset 需要本地 GLB 文件")
    for group in ("boxes", "targets"):
        ids = set()
        for item in world.get(group, []):
            if not item.get("id") or item["id"] in ids:
                raise ValueError(f"world.{group} 需要唯一且非空的 id")
            ids.add(item["id"])
            vector(item.get("center"), "center")
            vector(item.get("size"), "size", positive=True)
            if "velocity_m_s" in item:
                if group != "boxes":
                    raise ValueError("移动几何仅支持 world.boxes")
                vector(item["velocity_m_s"], "velocity_m_s")
            if "active_s" in item:
                interval = item["active_s"]
                if (not isinstance(interval, list) or len(interval) != 2
                        or not 0 <= _number(interval[0], "开始秒") < _number(interval[1], "结束秒")):
                    raise ValueError("active_s 需要递增的非负秒数区间")
    for key, value in world.get("body", {}).items():
        if key not in {"hub_xy_m", "rotor_radius_m", "body_radius_m"}:
            raise ValueError(f"未知包络参数 {key}")
        _number(value, key, positive=True)
    if "cylinder_demo" in world:
        demo = world["cylinder_demo"]
        if (not isinstance(demo, dict) or not isinstance(demo.get("automatic"), bool)
                or "lidar" not in world or world.get("model") or world.get("crop") or world.get("boxes")):
            raise ValueError("圆柱演示需要独立扫描房间、world.lidar 和布尔值 automatic")
        for key in ("lower", "upper"):
            vector(demo.get(key), f"cylinder_demo.{key}")
        low, high = demo["lower"], demo["upper"]
        if any(not a < 0 < b for a, b in zip(low, high, strict=True)):
            raise ValueError("圆柱房间必须包围初始位置")
        radius = _number(demo.get("radius_m"), "radius_m", positive=True)
        xy = demo.get("center_xy")
        if (not isinstance(xy, list) or len(xy) != 2
                or any(not low[i] + radius <= _number(v, "center_xy") <= high[i] - radius
                       for i, v in enumerate(xy))):
            raise ValueError("圆柱中心需要房间内的 XY 偏移")
    if "lidar" in world:
        lidar = world["lidar"]
        vector(lidar.get("offset"), "lidar.offset")
        vector(lidar.get("rpy_deg"), "lidar.rpy_deg")
        for key in ("step_deg", "range_m", "hz"):
            _number(lidar.get(key), key, positive=True)
        fov = lidar.get("fov_deg")
        if (not isinstance(fov, list) or len(fov) != 2
                or not lidar["step_deg"] <= _number(fov[0], "水平视场") <= 360
                or not lidar["step_deg"] <= _number(fov[1], "垂直视场") <= 180
                or _number(lidar.get("noise_m"), "noise_m") < 0):
            raise ValueError("雷达视场、步长或测距噪声无效")
    for name, camera in world.get("cameras", {}).items():
        vector(camera.get("offset"), f"{name}.offset")
        vector(camera.get("rpy_deg"), f"{name}.rpy_deg")
        if name == "gimbal" and not 0 < _number(camera.get("hfov_deg"), "hfov_deg") < 180:
            raise ValueError("云台水平视场角应在 0 到 180 度之间")


def validate_scene(scene) -> None:
    """Check geometry independently of assets, SITL and the calibration table."""
    if scene.get("version", 1) != 1:
        raise ValueError(f"不支持的场景版本 {scene['version']}")
    _number(scene.get("ground_z", 0), "ground_z")
    _validate_world(scene.get("world", {}))
    for key in ("waypoints", "segments", "tags", "configured_tags", "occluders", "lines"):
        if not isinstance(scene.get(key, []), list):
            raise TypeError(f"{key} 须为列表，空列表请写 []")
    for obj in (*scene.get("tags", []), *_line_specs(scene)):
        if "defects" in obj:
            from .defects import validate_defects

            validate_defects(obj)
    for point in scene.get("waypoints", []):
        for key in ("x", "y", "z"):
            _number(point.get(key), f"waypoints.{key}")
        _number(point.get("yaw_deg", 0), "waypoints.yaw_deg")
        if not isinstance(point.get("inserted", False), bool):
            raise TypeError("inserted 应为 true 或 false")
        if not isinstance(point.get("inspection", False), bool):
            raise TypeError("inspection 应为 true 或 false")
        if point.get("tag_id") is not None:
            _index(point["tag_id"], 2**31, "tag_id")
        if not isinstance(point.get("continue_window", False), bool):
            raise TypeError("continue_window 应为 true 或 false")
    for tag in (*scene.get("tags", []), *scene.get("configured_tags", [])):
        for key in ("x", "y"):
            _number(tag.get(key), f"tags.{key}")
        for key in ("z", "yaw_deg", "border_cells"):
            _number(tag.get(key, 0), f"tags.{key}")
        _number(tag.get("size"), "tags.size", positive=True)
        family = tag.get("family", "tag36h11")
        if family not in TAG_FAMILIES:
            raise ValueError(f"不支持的 Tag 家族 {family}")
        _index(tag.get("id"), TAG_FAMILIES[family], family)
        if not 0 <= _number(tag.get("occlusion", 0), "occlusion") <= 1 or tag.get("border_cells", 0) < 0:
            raise ValueError("Tag 的遮挡比例须在 [0,1]，纹理留白格数不能为负")
    background = scene.get("background", {})
    if not isinstance(background, dict):
        raise TypeError("background 须为对象")
    if background.get("texture"):
        bounds = np.asarray(background.get("bounds"), dtype=float)
        if (bounds.shape != (4,) or not np.isfinite(bounds).all()
                or np.any(bounds[2:] <= bounds[:2])):
            raise ValueError("背景纹理需要 bounds: [xmin, ymin, xmax, ymax]")
    for obj in scene.get("occluders", []):
        _points(obj.get("points"), "occluders", minimum=3)
    for layer in (background, *scene.get("occluders", []), *_line_specs(scene)):
        if "color" in layer:
            color = np.asarray(layer["color"], dtype=float)
            if color.shape != (3,) or not np.all((0 <= color) & (color <= 255)):
                raise ValueError("color 应为 BGR 三个 0～255 分量")
    line_paths(scene)


def generate_lines(scene, *, coverage, length_range, gap_range, seed, segment=0,
                   width=DEFAULT_WIDTH) -> list[dict]:
    """Sample feasible lengths and internal gaps, retaining exact total coverage."""
    legs = segment_paths(scene)
    leg = legs[_index(segment, len(legs), "航段")]
    total = float(np.linalg.norm(leg[1] - leg[0]))
    shortest, longest = map(float, length_range)
    min_gap, max_gap = map(float, gap_range)
    _number(width, "width", positive=True)
    if (not 0 <= coverage <= 1 or not 0 < shortest <= longest < math.inf
            or not 0 <= min_gap <= max_gap < math.inf or total == 0):
        raise ValueError("需要覆盖率 [0,1]、非零航段、有序的正长度和非负间隔范围")
    if coverage == 0:
        return []
    target = total * coverage
    remaining = total - target
    low = max(1, math.ceil(target / longest - 1e-10))
    high = math.floor(target / shortest + 1e-10)
    if min_gap > 0:
        high = min(high, 1 + math.floor(remaining / min_gap + 1e-10))
    if high < low:
        raise ValueError("当前航段无法同时满足覆盖率、线长与间隔，请调整范围")

    rng = np.random.default_rng(seed)
    count = int(rng.integers(low, high + 1))

    def allocate(n, amount, minimum, maximum):
        # Keep enough room for all later pieces, including the final one.
        values = []
        for left in reversed(range(n)):
            a = max(minimum, amount - maximum * left)
            b = min(maximum, amount - minimum * left)
            size = float(rng.uniform(a, max(a, b)))
            values.append(size)
            amount -= size
        rng.shuffle(values)
        return values

    lengths = allocate(count, target, shortest, longest)
    minimum = min_gap * (count - 1)
    gap_total = float(rng.uniform(minimum, max(minimum, min(max_gap * (count - 1), remaining))))
    gaps = allocate(count - 1, gap_total, min_gap, max_gap)
    position = float(rng.uniform(0, max(0, remaining - gap_total)))
    result = []
    for length, gap in zip(lengths, gaps + [0.0]):
        result.append({"segment": segment, "start": position,
                       "end": min(position + length, total), "width": width})
        position += length + gap
    return result
