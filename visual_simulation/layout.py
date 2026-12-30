"""Portable factory plans shared by UE, the Qt editor and isolated simulation.

One row can serve two aisles. Distances are metres in ENU. The exchange file
contains editable inputs only, never machine paths or generated mesh data.
"""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
import re
import warnings
from copy import deepcopy
from pathlib import Path, PureWindowsPath
from tempfile import TemporaryDirectory
from typing import NamedTuple

import yaml

from .scene import DEFAULT_WIDTH, line_paths, read_document, tag_corners, validate_scene

SCHEMA_VERSION = 1  # Breaking changes to the exchange contract require a new version.
GENERATOR_VERSION = "farm-layout-v1"  # Also identifies the derivation of anchors and crop IDs.
FARMS = {"fuyang": (15, 1.00, 802), "jiande": (20, 0.90, 219)}  # Bays, clear width, crop seed.
# Nominal crop height and planting density. Tomato models are seedlings only.
SPECIES = {"strawberry": (0.287, 5), "lettuce": (0.22, 4), "basil": (0.25, 6), "tomato": (0.22, 4)}
# Existing five-sphere clearance model, including the furthest tip during turns.
TIP_RADIUS = math.hypot(0.16, 0.16) + 0.14
MARKERS = ("tags", "configured_tags", "lines", "occluders")
LAYOUTS = Path(__file__).resolve().with_name("layouts")  # Built-ins and the release allowlist.


class LayoutEntry(NamedTuple):
    """A source template and its optional Windows package names, never a second layout."""

    path: Path | None
    title: str
    publish: str | None
    fields: tuple[str, ...]


def layout_catalog():
    """Read only explicit templates and allowlisted Windows data stems."""
    def claim(name, seen):
        # The manifest crosses OS boundaries. Never interpret its names as relative paths.
        if (not isinstance(name, str) or not re.fullmatch(r"[a-z0-9][a-z0-9_-]*", name)
                or PureWindowsPath(name).is_reserved() or name in seen):
            raise ValueError(f"布局文件名无效或重复 {name!r}")
        seen.add(name)

    rows = yaml.safe_load((LAYOUTS / "catalog.yaml").read_text(encoding="utf-8"))
    if not isinstance(rows, list) or not rows:
        raise ValueError("布局目录必须是非空数组")
    entries = []
    sources, templates, fields = set(), set(), set()
    for row in rows:
        if not isinstance(row, dict) or row.keys() - {"source", "title", "publish", "fields"}:
            raise ValueError(f"布局目录条目无效 {row!r}")
        source, title = row.get("source"), row.get("title", "")
        key, names = row.get("publish"), row.get("fields", [])
        if (not isinstance(names, list) or not isinstance(title, str) or bool(source) != bool(title.strip())
                or (not key and (not source or names))):
            raise ValueError(f"布局目录缺少源、标题或发布名 {row!r}")
        if source is not None:
            claim(source, sources)
        if key is not None:
            claim(key, templates)
        for name in names:
            claim(name, fields)
        path = LAYOUTS / f"{source}.json" if source else None
        if path and path.resolve() != path:
            raise ValueError(f"布局源不能重定向 {path}")
        entries.append(LayoutEntry(path, title, key, tuple(names)))
    return tuple(entries)


def layout_choices():
    """Offer the same local L1 revisions to Qt and ground_station, independently of UE availability."""
    try:
        entries = layout_catalog()
    except (OSError, ValueError, yaml.YAMLError) as exc:
        warnings.warn(f"内置巡检布局目录不可用，请直接导入布局。{exc}", stacklevel=2)
        return ()
    choices = []
    for entry in entries:
        if entry.path is not None:
            try:
                revision = load_layout(entry.path)["revision"]
            except (OSError, TypeError, ValueError) as exc:
                warnings.warn(f"跳过不可用布局 {entry.title}。{exc}", stacklevel=2)
                continue
            choices.append((f"{entry.title} · r{revision}", entry.path))
    return tuple(choices)


def default_layout(farm="fuyang", aisles=5, *, bays=None, species="strawberry"):
    """Construct a connected hall with a west staging area separate from the rack length."""
    if farm not in FARMS or species not in SPECIES:
        raise ValueError(f"未知场地或作物 {farm} / {species}")
    default_bays, width, seed = FARMS[farm]
    bays = default_bays if bays is None else bays
    if any(type(n) is not int or n < 1 for n in (aisles, bays)):
        raise ValueError("走廊数和每排跨数须为正整数")
    height, density = SPECIES[species]
    start, depth, span = 2.0, 0.7, 2.0
    end = start + bays * span
    racks, lanes, tags, lines = [], [], [], []
    for i in range(aisles + 1):
        racks.append({"id": f"R{i + 1:02}", "x": start, "y": round((i - 0.5) * (width + depth), 8),
                      "yaw_deg": 0, "bays": bays, "bay_length_m": span, "depth_m": depth, "levels": 6,
                      "first_lip_m": 0.235, "pitch_m": 0.5})
    for i in range(aisles):
        key, y = f"A{i + 1:02}", round(i * (width + depth), 8)
        lanes.append({"id": key, "south_rack": racks[i]["id"], "north_rack": racks[i + 1]["id"],
                      "west_open": True, "east_open": True})
        tags.append({"id": i, "x": 1.0, "y": y, "size": 0.15, "yaw_deg": 0, "aisle_id": key, "anchor": "world"})
        # Printed tape stops clear of the AprilTag's quiet zone.
        for j, (a, b) in enumerate(((-0.25, 0.85), (1.15, end + 0.6)), 1):
            lines.append({"id": f"{key}-L{j}", "start": [a, y], "end": [b, y], "width": 0.015,
                          "aisle_id": key, "anchor": "world"})
    return {
        "schema_version": SCHEMA_VERSION, "farm": farm, "layout_id": f"{farm}-{species}-{aisles}x{bays}",
        "revision": 1, "generator_version": GENERATOR_VERSION, "units": "m", "origin": [0, 0, 0], "seed": seed,
        "sources": {"length": "user_estimate" if bays == default_bays else "synthetic",
                    "aisles": "user_estimate" if aisles == 5 else "synthetic",
                    "width": "legacy_model", "pitch": "legacy_model", "hall": "inferred", "measured": []},
        "racks": racks, "aisles": lanes,
        "hall": {"west_x_m": -2.0, "east_x_m": end + 4.0,
                 "south_y_m": round(racks[0]["y"] - depth / 2 - 0.5, 8),
                 "north_y_m": round(racks[-1]["y"] + depth / 2 + 0.5, 8), "height_m": 3.5},
        "pad": {"x": 0.0, "y": 0.0, "radius_m": 0.6},
        "crop": {"species": species, "height_m": height, "encroachment_m": [0.012, 0.055], "plants_per_m": density},
        "rails": True, "lights": True, "tags": tags, "configured_tags": deepcopy(tags), "lines": lines, "occluders": [],
        "route": {"version": 1, "aisle_ids": [lane["id"] for lane in lanes],
                  "direction": "forward", "calibration": "continue"},
    }


def aisle_specs(layout):
    """Derive centre lines from facing rack edges so a shared rack is never duplicated."""
    racks = {r["id"]: r for r in layout["racks"]}
    specs = []
    for lane in layout["aisles"]:
        south, north = (racks[lane[k]] for k in ("south_rack", "north_rack"))
        low = south["y"] + south["depth_m"] / 2
        high = north["y"] - north["depth_m"] / 2
        start = south["x"]
        specs.append(dict(lane, start_x_m=start, end_x_m=round(start + south["bays"] * south["bay_length_m"], 9),
                          center_y_m=round((low + high) / 2, 9), width_m=round(high - low, 9)))
    return specs


def rack_crop(layout, rack):
    """Copy the shared crop profile and apply only the explicitly overridden row fields."""
    return {**layout["crop"], **rack.get("crop", {})}


def _canonical(value):
    if isinstance(value, dict):
        return {key: _canonical(v) for key, v in value.items()}
    if isinstance(value, list):
        return [_canonical(v) for v in value]
    if isinstance(value, float) and value.is_integer():
        return int(value)
    return value


def _digest(data):
    """Ignore JSON whitespace, object key order, and integral doubles written by UE."""
    text = json.dumps(_canonical(data), sort_keys=True, separators=(",", ":"), allow_nan=False, ensure_ascii=False)
    return hashlib.sha256(text.encode()).hexdigest()


def layout_hash(layout):
    """Identify one runnable revision independently of observer-only options and comments."""
    return _digest({k: v for k, v in layout.items() if k not in ("presentation", "sources")})


def layout_digests(layout):
    """Separate physical cache keys from marker appearance and mission references."""
    structure = {key: layout[key] for key in ("generator_version", "farm", "seed", "origin", "hall",
                                             "racks", "aisles", "crop", "rails", "lights")}
    binding = _digest(structure)
    markers = resolve_markers(layout)
    prints = {key: markers[key] for key in ("tags", "lines", "occluders")}
    geometric = {key: [{k: v for k, v in obj.items() if k not in ("defects", "color", "occlusion")}
                       for obj in prints[key]] for key in ("tags", "lines")}
    if "levels" in layout["route"]:
        prints["levels"] = sorted(layout["route"]["levels"])
    if layout.get("targets"):
        prints["targets"] = geometric["targets"] = layout["targets"]
    route = [binding, layout["pad"], layout["route"], geometric, markers["configured_tags"]]
    return {"layout_hash": layout_hash(layout), "binding_hash": binding, "appearance_hash": _digest(prints),
            "sensor_hash": _digest([binding, prints]), "route_hash": _digest(route)}


def _translate(layout, group, objects, sign):
    """Resolve or undo a translation between a row/aisle anchor and ENU world coordinates."""
    anchors = {r["id"]: (r["x"], r["y"]) for r in layout["racks"]}
    anchors.update({a["id"]: (a["start_x_m"], a["center_y_m"]) for a in aisle_specs(layout)})
    result = deepcopy(objects)
    for obj in result:
        key = obj.get("anchor", "world")
        if key == "world":
            continue
        if key not in anchors:
            raise ValueError(f"{group} {obj.get('id', '')} 的锚点 {key} 已失效，请绑定有效架排、走廊或 world")
        dx, dy = anchors[key]

        def point(x, y, *, dx=dx, dy=dy):
            if not _finite(x, y):
                raise ValueError("锚点偏移必须是米制数值")
            return [round(x + sign * dx, 9), round(y + sign * dy, 9)]

        if group in ("tags", "configured_tags"):
            obj["x"], obj["y"] = point(obj["x"], obj["y"])
        elif "points" in obj:
            obj["points"] = [point(*xy) for xy in obj["points"]]
        else:
            for end in ("start", "end"):
                obj[end] = point(*obj[end])
    return result


def resolve_markers(layout):
    """Give the planner and renderers world coordinates without mutating authored placement."""
    markers = {group: _translate(layout, group, layout[group], 1) for group in MARKERS if group in layout}
    markers.setdefault("occluders", [])
    markers["configured_tags"] = [
        {k: v for k, v in tag.items() if k not in ("occlusion", "defects", "color")}
        for tag in markers.get("configured_tags", markers["tags"])
    ]
    return markers


def _finite(*values):
    return all(type(v) in (int, float) and math.isfinite(v) for v in values)


def _count(value):
    return type(value) is int and value > 0


def _index(layout, group):
    rows = layout[group]
    if not isinstance(rows, list) or not all(isinstance(obj, dict) for obj in rows):
        raise ValueError(f"{group} 必须是对象数组")
    result = {}
    for obj in rows:
        key = obj.get("id")
        if group == "targets":
            if not _count(key):
                raise ValueError("targets 的标牌 ID 必须为正整数")
        elif group in ("tags", "configured_tags"):
            if type(key) is not int:
                raise ValueError(f"{group} 的 Tag ID 必须为整数")
        elif not isinstance(key, str) or not key.strip() or key == "world":
            raise ValueError(f"{group} 需要非空且不为 world 的字符串 ID")
        if key in result:
            raise ValueError(f"{group} 重复 ID {key}，复制时请分配新 ID")
        result[key] = obj
    return result


def _check_rack(layout, rack):
    """Check vertical structure against the actual crop envelope and hall ceiling."""
    key, hall, crop = rack["id"], layout["hall"], rack_crop(layout, rack)
    if not _count(rack["levels"]) or not _count(rack["bays"]):
        raise ValueError(f"{key} 的 levels、bays 应为正整数")
    x, y, d, lip, pitch, span = (rack[k] for k in ("x", "y", "depth_m", "first_lip_m", "pitch_m", "bay_length_m"))
    if not _finite(x, y, d, lip, pitch, span, rack["yaw_deg"]) or rack["yaw_deg"] != 0:
        raise ValueError(f"{key} 的坐标和尺寸应有限，当前仅支持沿 +X 的平行架排，yaw_deg 需为 0")
    if d < 0.45 or span <= 0.6 or lip < 0.16 or pitch < 0.46:
        raise ValueError(f"{key} 需满足架深 ≥0.45 m、跨长 >0.6 m、首唇 ≥0.16 m、层距 ≥0.46 m")
    if round(lip + rack["levels"] * pitch - 0.035, 9) > hall["height_m"]:
        raise ValueError(f"{key} 架顶越过屋顶，请减小层数、层距或提高厂房")
    if y - d / 2 < hall["south_y_m"] or y + d / 2 > hall["north_y_m"]:
        raise ValueError(f"{key} 架排越过厂房边界，请调整 y 或架深")
    if crop["species"] not in SPECIES or not _count(crop["plants_per_m"]) or crop["plants_per_m"] > 20:
        raise ValueError(f"{key} 需选择支持的作物，plants_per_m 取 1 至 20 的整数")
    if not _finite(crop["height_m"]) or not 0 < crop["height_m"] <= round(pitch - 0.16, 9):
        raise ValueError(f"{key} 植株高度须大于 0 且不超过层距减 0.16 m")
    low, high = crop["encroachment_m"]
    if not _finite(low, high) or not 0 <= low <= high:
        raise ValueError(f"{key} 冠层外伸范围 encroachment_m 需要非负且递增的两个数")


def _check_structure(layout):
    """Reject disconnected ends, overlaps, and tip clearance losses before mesh generation."""
    racks, aisles = _index(layout, "racks"), _index(layout, "aisles")
    hall, pad = layout["hall"], layout["pad"]
    if not aisles or len(racks) != len(aisles) + 1 or racks.keys() & aisles.keys():
        raise ValueError("N 道走廊需使用 N+1 个架排，架排与走廊 ID 不能重复")
    west, east, south, north, roof = (hall[k] for k in ("west_x_m", "east_x_m", "south_y_m", "north_y_m", "height_m"))
    if not _finite(west, east, south, north, roof) or west >= east or south >= north or roof <= 0:
        raise ValueError("hall 四面内墙坐标或层高无效，请检查西东、南北次序")
    if not isinstance(layout["rails"], bool) or not isinstance(layout["lights"], bool):
        raise TypeError("rails 和 lights 应为 true 或 false")
    for rack in racks.values():
        _check_rack(layout, rack)
    rows = sorted(racks, key=lambda r: racks[r]["y"])
    pairs = set(itertools.pairwise(rows))
    for lane in aisles.values():
        key = lane["id"]
        pair = lane["south_rack"], lane["north_rack"]
        if pair not in pairs:
            raise ValueError(f"{key} 引用无效或重复，请按南北顺序选择相邻架排 {pair}")
        pairs.remove(pair)
        if lane["west_open"] is not True or type(lane["east_open"]) is not bool:
            raise ValueError(f"{key} 西端需连通起降区，east_open 取 true 或 false，请检查联络道")
        a, b = (racks[r] for r in pair)
        if a["x"] != b["x"] or not math.isclose(a["bays"] * a["bay_length_m"], b["bays"] * b["bay_length_m"]):
            raise ValueError(f"{key} 两侧架端未对齐，请核对 x、跨长和跨数")
    for lane in aisle_specs(layout):
        key = lane["id"]
        if lane["width_m"] <= 0:
            raise ValueError(f"{key} 架排相交，请增大架排间距")
        outward = max(rack_crop(layout, racks[lane[k]])["encroachment_m"][1]
                      for k in ("south_rack", "north_rack"))
        margin = lane["width_m"] / 2 - outward - TIP_RADIUS
        if margin <= 0:
            raise ValueError(f"{key} 走廊过窄，旋转桨尖余量 {margin:.3f} m，请增宽或减小植株外伸")
        # A fan extends 28 cm past the west rack end. The east crossing is
        # 2 m beyond the rack, or a closed-end panel occupies 1.5 m + 4 cm.
        east_space = 2 + TIP_RADIUS if lane["east_open"] else 1.54
        if lane["start_x_m"] - 0.28 <= TIP_RADIUS or east - lane["end_x_m"] <= east_space:
            raise ValueError(f"{key} 横向联络道或端部封板空间不足，请留出两端净空")
    x, y, radius = (pad[k] for k in ("x", "y", "radius_m"))
    if (not _finite(x, y, radius) or math.hypot(x, y) + TIP_RADIUS > radius
            or min(x - west, y - south, north - y, racks[rows[0]]["x"] - 0.28 - x) < radius):
        raise ValueError("pad 必须在西端空旷区内，并容纳位于 (0,0) 的机体和桨尖")
    return aisles


def _check_markers(layout):
    """Keep the physical and configured sheets separate, including ID zero."""
    specs = {item["id"]: item for item in aisle_specs(layout)}
    markers = resolve_markers(layout)
    for group in ("lines", "tags", "configured_tags"):
        for key, obj in _index(markers, group).items():
            if obj.get("aisle_id") not in specs:
                raise ValueError(f"{group} {key} 引用失效，请选择有效 aisle_id")
            if any(name in obj for name in ("texture", "editable_texture", "segment")):
                raise ValueError(f"{group} {key} 请使用显式坐标和内置标记，不能引用外部文件或航段")
            if group != "lines" and obj.get("z", 0) != 0:
                raise ValueError(f"{group} {key} 仅支持地面印刷层 z=0")
    validate_scene(markers)
    hall = layout["hall"]

    def check_sheet(obj, points, half_width, name):
        lane = specs[obj["aisle_id"]]
        for x, y in points:
            if (abs(y - lane["center_y_m"]) + half_width > lane["width_m"] / 2
                    or x - half_width < hall["west_x_m"] or x + half_width > hall["east_x_m"]):
                raise ValueError(f"{name} {obj['id']} 超出 {lane['id']} 边界，请移回廊内或重新绑定锚点")

    for obj, path in zip(markers["lines"], line_paths(markers), strict=True):
        check_sheet(obj, path, obj.get("width", DEFAULT_WIDTH) / 2, "线段")
    for tag in markers["tags"]:
        check_sheet(tag, tag_corners(tag)[:, :2], 0, "Tag")
    for key, lane in specs.items():
        if not any(tag["aisle_id"] == key and tag["x"] < lane["start_x_m"]
                   for tag in markers["configured_tags"]):
            raise ValueError(f"{key} 缺少西端校准码，请检查 configured_tags 与走廊引用")
    return markers


def _check_route(layout, aisles, markers):
    """Check references before the planner performs continuous geometry and view checks."""
    if "targets" in layout:
        for key, obj in _index(layout, "targets").items():
            edits = obj.keys() - {"id"}
            if not edits or edits - {"center", "size"}:
                raise ValueError(f"标牌 {key} 请仅覆盖 center 或 size")
            for field in edits:
                values = obj[field]
                if (not isinstance(values, list) or len(values) != 3 or not _finite(*values)
                        or field == "size" and min(values) <= 0):
                    raise ValueError(f"标牌 {key} 的 {field} 需要三个有限分量，尺寸应为正数")
    route = layout["route"]
    ids = route["aisle_ids"]
    if type(route["version"]) is not int or route["version"] != 1:
        raise ValueError("不支持的 route.version，需要版本 1")
    if not isinstance(ids, list) or len(ids) != len(aisles) or set(ids) != aisles.keys():
        raise ValueError("route.aisle_ids 需要按巡检顺序列出每条走廊，一道一次")
    if route["direction"] not in ("forward", "reverse", "fixed_east") or route["calibration"] not in ("first", "continue"):
        raise ValueError("route.direction 需为 forward、reverse 或 fixed_east，calibration 需为 first 或 continue")
    if "levels" in route:
        levels = route["levels"]
        if (not isinstance(levels, list) or not levels or not all(_count(v) for v in levels)
                or len(set(levels)) != len(levels) or max(levels) > min(r["levels"] for r in layout["racks"])):
            raise ValueError("route.levels 请填有效且不重复的层号，从 1 开始")
    if "waypoints" in route:
        validate_scene({"waypoints": route["waypoints"]})
        configured = {tag["id"] for tag in markers["configured_tags"]}
        for n, point in enumerate(route["waypoints"], 1):
            if point.get("tag_id") is not None and point["tag_id"] not in configured:
                raise ValueError(f"航点 {n} 的 Tag {point['tag_id']} 未配置，请检查 configured_tags")


def validate_layout(layout):
    """Validate a dispatchable L1 document without requiring assets, Qt, SITL or UE."""
    version = layout.get("schema_version") if isinstance(layout, dict) else None
    if type(version) is not int or version != SCHEMA_VERSION:
        raise ValueError(f"不支持的布局 schema_version，需要版本 {SCHEMA_VERSION}")
    if layout.get("draft", False) is not False:
        raise ValueError("草稿不能用于仿真，请修复并验证后移除 draft 标志")
    try:
        if layout["farm"] not in FARMS or layout["generator_version"] != GENERATOR_VERSION:
            raise ValueError(f"请使用 fuyang 或 jiande 和生成器 {GENERATOR_VERSION}")
        if layout["units"] != "m" or layout["origin"] != [0, 0, 0] or not _finite(*layout["origin"]):
            raise ValueError("首版需使用米、ENU 和 [0,0,0] 原点")
        if not isinstance(layout["layout_id"], str) or not layout["layout_id"].strip() or not _count(layout["revision"]):
            raise ValueError("需要非空 layout_id 和正整数 revision")
        if type(layout["seed"]) is not int or layout["seed"] < 0:
            raise ValueError("seed 需为非负整数")
        if not isinstance(layout.get("presentation", {}), dict):
            raise TypeError("presentation 需为对象")
        aisles = _check_structure(layout)
        markers = _check_markers(layout)
        _check_route(layout, aisles, markers)
        json.dumps(layout, allow_nan=False)
    except KeyError as exc:
        raise ValueError(f"布局缺少字段 {exc}") from exc
    except (TypeError, AttributeError, IndexError, OverflowError) as exc:
        raise ValueError(f"布局字段类型或维度不符，请核对 L1 样例  {exc}") from exc


def load_layout(source, *, draft=False):
    """Read JSON or YAML into an independent snapshot. Draft reads are editor-only."""
    layout = source if isinstance(source, dict) else read_document(Path(source).expanduser())
    if not isinstance(layout, dict):
        raise TypeError("布局文件应是 JSON 或 YAML 对象")
    layout = _canonical(layout)
    if not draft:
        validate_layout(layout)
    return layout


def save_layout(layout, path, *, draft=False):
    """Write editable inputs only and keep invalid drafts visibly non-runnable."""
    target = Path(path).expanduser()
    snapshot = load_layout(layout, draft=draft)
    if draft:
        snapshot["draft"] = True
    if target.suffix.lower() in (".yaml", ".yml"):
        data = yaml.safe_dump(snapshot, sort_keys=False, allow_unicode=True)
    else:
        data = json.dumps(snapshot, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
    target.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=target.parent) as folder:
        temp = Path(folder) / "layout"
        temp.write_text(data, encoding="utf-8")
        temp.replace(target)


def layout_changes(before, after):
    """List invalidated derivatives and stale references, even for an incomplete draft."""
    messages = []
    for group in ("racks", "aisles", "lines", "tags", "configured_tags", "targets"):
        if before.get(group) == after.get(group):
            continue
        old = {obj["id"]: obj for obj in before.get(group, [])}
        try:
            new = _index(after, group) if group in after else {}
        except ValueError as exc:
            messages.append(str(exc))
            continue
        ids = [str(key) for key in old.keys() | new.keys() if old.get(key) != new.get(key)]
        if ids:
            messages.append(f"{group} 变更 {', '.join(sorted(ids))}")
        if group == "racks" and ids:
            affected = [a["id"] for a in before["aisles"] if a["south_rack"] in ids or a["north_rack"] in ids]
            if affected:
                messages.append(f"复核 {', '.join(affected)} 的架面、固定标记、层位和视场")
    try:
        validate_layout(after)
    except ValueError as exc:
        return [*messages, str(exc)]
    first, second = layout_digests(before), layout_digests(after)
    if first["binding_hash"] != second["binding_hash"]:
        messages.append("重建架排、器官绑定与碰撞几何，旧回放不再匹配")
    if first["route_hash"] != second["route_hash"]:
        messages.append("重算航线、目标与净空，复核航点及校准引用")
    if first["appearance_hash"] != second["appearance_hash"]:
        messages.append("重建标记成像层并重新评分")
    if before.get("presentation") != after.get("presentation"):
        messages.append("更新观察窗展示")
    return messages


def layout_scene(layout, *, mesh_version=None, rig=None):
    """Expand a portable snapshot to the existing simulation and editor scene format."""
    from .factory.multihall import background_from_layout, world_from_layout
    from .inspection_plan import build_plan

    layout = load_layout(layout)
    plan = build_plan(layout, rig)
    world = world_from_layout(layout, mesh_version=mesh_version)
    world["targets"] = deepcopy(plan["targets"])
    markers = resolve_markers(layout)
    if "configured_tags" not in layout:
        del markers["configured_tags"]  # Absence means follow physical edits in the Qt editor.
    digests = layout_digests(layout)
    scene = dict(version=1, name=layout["layout_id"], ground_z=0,
                 layout_hash=digests["layout_hash"], layout_digests=digests,
                 world=world, background=background_from_layout(layout), inspection_plan=plan,
                 waypoints=deepcopy(plan["waypoints"]), **markers)
    validate_scene(scene)
    return scene


def scene_layout(scene):
    """Translate edited world points back to their anchors before saving or rebuilding."""
    layout = deepcopy(scene["world"]["layout"])
    if layout_hash(layout) != scene.get("layout_hash"):
        raise ValueError("布局与场景摘要不符，请直接编辑布局源文件后重建")
    plan = scene["inspection_plan"]
    if scene["world"]["targets"] != plan["targets"]:
        edits = _index(layout, "targets") if "targets" in layout else {}
        if len(scene["world"]["targets"]) != len(plan["targets"]):
            raise ValueError("目标数量由架面和层位生成，不能直接增删")
        for current, ref in zip(scene["world"]["targets"], plan["targets"], strict=True):
            changed = {key for key in ref.keys() | current.keys() if ref.get(key) != current.get(key)}
            if changed - {"center", "size"} or not changed <= current.keys():
                raise ValueError(f"标牌 {ref['id']} 的引用由系统生成，只能修改中心和尺寸")
            if changed:
                entry = edits.setdefault(ref["id"], {"id": ref["id"]})
                entry.update({key: deepcopy(current[key]) for key in changed})
        layout["targets"] = list(edits.values())
    if "segments" in scene:
        raise ValueError("多廊航段由 route 生成，请在布局中修改走廊顺序和层位")
    original = resolve_markers(layout)
    for group in MARKERS:
        if group == "configured_tags" and group not in scene:
            layout.pop(group, None)
        elif (group == "configured_tags" and group not in layout) or scene[group] != original[group]:
            layout[group] = _translate(layout, group, scene[group], -1)
    if scene["waypoints"] != plan["waypoints"]:
        layout["route"]["waypoints"] = deepcopy(scene["waypoints"])
    if layout != scene["world"]["layout"]:
        layout["revision"] += 1
    return layout


def anchors(layout):
    """Export the same world landmarks for checking UE, Qt and offline projections."""
    rows = []
    for rack in layout["racks"]:
        x, y = rack["x"], rack["y"]
        lips = [round(rack["first_lip_m"] + i * rack["pitch_m"], 9) for i in range(rack["levels"])]
        rows.append({"id": rack["id"], "west": [x, y], "east": [x + rack["bays"] * rack["bay_length_m"], y],
                     "lips_m": lips})
    markers = resolve_markers(layout)
    lines = [{"id": line["id"], "points": path.tolist()}
             for line, path in zip(markers["lines"], line_paths(markers), strict=True)]
    tags = [{"id": tag["id"], "corners": tag_corners(tag).round(9).tolist()} for tag in markers["tags"]]
    return dict(farm=layout["farm"], layout_id=layout["layout_id"], revision=layout["revision"],
                units="m", pad=layout["pad"], racks=rows, aisles=aisle_specs(layout),
                lines=lines, tags=tags, configured_tags=markers["configured_tags"], **layout_digests(layout))


def main():
    """Validate and round-trip a portable L1 file without building presentation geometry."""
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("layout", nargs="?", type=Path, help="UE 或工作台导出的布局 JSON / YAML")
    source.add_argument("--farm", choices=FARMS, help="按参数新建 r1 布局。复跑已发布的修订请直接传入 L1 文件")
    parser.add_argument("--aisles", type=int, default=5)
    parser.add_argument("--bays", type=int)
    parser.add_argument("--species", choices=SPECIES, default="strawberry")
    parser.add_argument("--output", type=Path, help="另存并复读核验")
    parser.add_argument("--anchors", type=Path, help="导出架端、廊界、标记与摘要")
    args = parser.parse_args()
    try:
        paths = [p.resolve() for p in (args.layout, args.output, args.anchors) if p]
        if len(set(paths)) != len(paths):
            raise ValueError("输入、布局副本和锚点文件请分别指定不同路径")
        layout = load_layout(args.layout if args.layout else default_layout(
            args.farm, args.aisles, bays=args.bays, species=args.species))
        if args.output:
            save_layout(layout, args.output)
            saved = load_layout(args.output)
            if saved != layout or layout_hash(saved) != layout_hash(layout):
                raise ValueError("布局往返后内容不一致")
        if args.anchors:
            args.anchors.parent.mkdir(parents=True, exist_ok=True)
            args.anchors.write_text(json.dumps(anchors(layout), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        identity = dict(layout_id=layout["layout_id"], revision=layout["revision"], **layout_digests(layout))
        print(json.dumps(identity, indent=2, ensure_ascii=False))
    except (OSError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
