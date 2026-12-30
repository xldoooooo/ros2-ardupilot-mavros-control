"""Build and check one continuous, dual-sided 04 inspection in ENU metres.

Only the task copy (positions, calibration IDs and capture flags) goes to the
controller. Physical labels and reference planes are reserved for rendering
and subsequent scoring.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from itertools import pairwise
from pathlib import Path

import cv2
import numpy as np

from .layout import aisle_specs, layout_digests, layout_hash, load_layout, rack_crop, resolve_markers
from .scene import tag_corners

SIDE_CAMERAS = ("gimbal_left", "gimbal_right")  # Body +Y, −Y, independent of direction of travel.
TRANSIT_Z = 1.25  # Existing 15 cm Tag acquisition height, including the lateral crossing.
TURN_M = 0.75  # Stop outside the uprights and turn in the free end zone.
SEARCH_M = 0.60  # Surveyed continuation beyond a calibration stop, as in the isolated search cases.
MAX_POINTS = 256  # Shared hard limit of the 02 and onboard waypoint interfaces.
PLATE_SIZE = (0.045, 0.006, 0.045)  # Existing physical inspection label, axes X/Y/Z.


def _rig(rig):
    from .camera_rig import CameraRig

    # Never advance a caller's gimbal clock while checking a nominal plan.
    source = rig.snapshot if isinstance(rig, CameraRig) else rig
    try:
        result = CameraRig("04" if source is None else source, sensors="down,gimbal_left,gimbal_right")
    except ValueError as exc:
        raise ValueError(f"双侧巡检装配不可用 · {exc}") from exc
    for name in ("down", *SIDE_CAMERAS):
        if name not in result.cameras or not result.cameras[name].get("enabled", True):
            raise ValueError(f"双侧巡检缺少必需镜头 {name}")
    return result


def pose(row):
    """Convert a task row to the ideal level pose. Tracked poses are never overwritten."""
    return [row["x"], row["y"], row["z"], 0, 0, math.radians(row.get("yaw_deg", 0))]


def pixels(camera, transform, points):
    """Project ENU points in the actual output grid. Points behind the lens are invalid."""
    matrix = np.asarray(transform, dtype=float)
    optical = (np.asarray(points) - matrix[:3, 3]) @ matrix[:3, :3]
    coords = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), np.asarray(camera["K"], float),
                               np.asarray(camera["D"], float))[0].reshape(-1, 2)
    coords[optical[:, 2] <= 0] = np.nan
    return coords


def in_frame(camera, xy):
    return bool(np.all((xy >= 0) & (xy < [camera["width"], camera["height"]])))


def plate_corners(target):
    """World corners of the outward-facing print, in its actual reading order."""
    x, y, z = target["center"]
    normal = target["normal_y"]
    dx, dy, dz = np.asarray(target["size"]) / 2
    return np.array([[x + normal * a * dx, y + normal * dy, z + b * dz]
                     for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))])


def _cells(layout, aisle, racks, level):
    """Choose a horizontal survey line on each visible crop face, clear of the leaf envelope."""
    cells = []
    for face, sign in (("north", 1), ("south", -1)):
        rack = racks[aisle[f"{face}_rack"]]
        if not 1 <= level <= rack["levels"]:
            raise ValueError(f'{aisle["id"]} 的 {rack["id"]} 没有第 {level} 层，请为双侧选择共有层位')
        crop = rack_crop(layout, rack)
        # The plate sits on a bracket 12 mm ahead of the outermost stationary leaf.
        y = rack["y"] - sign * (rack["depth_m"] / 2 + crop["encroachment_m"][1] + 0.012)
        lip = rack["first_lip_m"] + (level - 1) * rack["pitch_m"]
        cells.append(dict(cell_id=f'{aisle["id"]}-{face}-L{level:02}', aisle_id=aisle["id"],
                          rack_id=rack["id"], level=level, face=face, normal_y=-sign,
                          start_x_m=aisle["start_x_m"], end_x_m=aisle["end_x_m"],
                          y=round(y, 8), lip_m=round(lip, 8), top_m=round(lip + crop["height_m"], 8)))
    # Pick the shared height whenever rows have different pitches. Beyond the common
    # band, keep both targets on their own crop and verify both projections explicitly.
    low = max(c["lip_m"] for c in cells)
    high = min(c["top_m"] for c in cells)
    z = min(high, low + 0.225) if high >= low else (low + high) / 2
    for cell in cells:
        cell["z"] = round(max(cell["lip_m"], min(z, cell["top_m"])), 8)
    return cells


def _overrides(rows, edited):
    """Keep frozen references while allowing a reviewed geometric edit in the layout."""
    if not isinstance(edited, list) or len(edited) != len(rows):
        raise ValueError("航点数已随布局改变，请重新生成路线后再编辑")
    for row, replacement in zip(rows, edited, strict=True):
        for key in row.keys() | replacement.keys():
            value = replacement.get(key)
            if key in ("x", "y", "z", "yaw_deg"):
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError(f'航点 {row["index"]} 的 {key} 无效')
                row[key] = value
            elif row.get(key) != value:
                raise ValueError(f'航点 {row["index"]} 的引用 {key} 已失效，请重建路线')


def _plate(cell, ident, camera, photo, station, edited, mid_y):
    """Apply user placement in ENU without relabelling a different layer or rack."""
    replacement = edited.pop(ident, {})
    center = replacement.get("center", [station, cell["y"], cell["z"]])
    size = replacement.get("size", list(PLATE_SIZE))
    x, y, z = center
    width, depth, _ = size
    normal = cell["normal_y"]
    # The default centre has 12 mm stand-off from the worst-case foliage.
    if (x - width / 2 < cell["start_x_m"] or x + width / 2 > cell["end_x_m"]
            or not cell["lip_m"] <= z <= cell["top_m"]
            or (y - cell["y"]) * normal + 0.012 < depth / 2 or (mid_y - y) * normal <= depth / 2):
        raise ValueError(f'标牌 {ident} 超出 {cell["cell_id"]} 的可见区域，请检查架端、层高和冠层')
    return dict(id=ident, center=list(center), size=list(size), camera_id=camera, photo_no=photo,
                **{k: cell[k] for k in ("cell_id", "aisle_id", "level", "face", "rack_id", "normal_y")})


def _check_legs(rows, lanes, pad):
    """Require both boundary crossings on every pass and a surveyed staging lane."""
    for row in (rows[0], rows[-1]):
        if math.dist([row["x"], row["y"]], [pad["x"], pad["y"]]) > pad["radius_m"]:
            raise ValueError(f'航点 {row["index"]} 超出指定起降区')
    for previous, row in pairwise(rows):
        kind, n = row["kind"], row["index"]
        if kind == "home":
            continue
        lane = lanes[row["aisle_id"]]
        x, y = row["x"], row["y"]
        lo, hi = lane["start_x_m"], lane["end_x_m"]
        if abs(y - lane["center_y_m"]) >= lane["width_m"] / 2:
            raise ValueError(f'航点 {n} 偏离 {lane["id"]}，请核对中心线')
        if kind == "calibration":
            if previous["z"] != row["z"] or (x - previous["x"]) * row["direction"] <= 0.02:
                raise ValueError(f"航点 {n} 需同高水平入点，无法确定寻码方向")
        if kind == "checkpoint" and (x - previous["x"]) * row["direction"] <= 0:
            raise ValueError(f"抓拍点 {n} 的顺序与巡检方向相反，请检查标牌位置")
        if kind in ("enter", "change_level", "exit"):
            increasing = (row["direction"] == 1) == (kind == "exit")
            if (increasing and x <= hi) or (not increasing and x >= lo):
                raise ValueError(f'航点 {n} 未通过 {lane["id"]} 有效端面，不能换层或转廊')
        if kind == "entry" and previous["kind"] == "crossing":
            west = lane["west_open"] and max(x, previous["x"]) < lo
            east = lane["east_open"] and min(x, previous["x"]) > hi
            if not west and not east:
                raise ValueError(f"转廊航点 {n} 没有连续联络道")


def _check_views(rows, targets, tags, rig):
    """Check every print corner, including the configured down-camera aim for each job."""
    by_id = {item["id"]: item for item in targets}
    for row in rows:
        if not row["inspection"] and "tag_id" not in row:
            continue
        transforms = rig.poses(pose(row))
        if "tag_id" in row:
            tag = tags[row["tag_id"]]
            xy = pixels(rig.cameras["down"], transforms["down"], tag_corners(tag))
            if not in_frame(rig.cameras["down"], xy):
                raise ValueError(f'航点 {row["index"]} 无法完整拍到配置的 Tag {tag["id"]}')
        for name, ident in row.get("target_ids", {}).items():
            target = by_id[ident]
            xy = pixels(rig.cameras[name], transforms[name], plate_corners(target))
            if not in_frame(rig.cameras[name], xy):
                raise ValueError(f'{target["cell_id"]} 标牌 {ident} 越出 {name}，请复核层距、外参与航点')


def _check_obstructions(scene, plan, rig):
    """Test nominal corner and centre rays against structures, plants, brackets and other prints."""
    from .factory.contact import collision_boxes
    from .scanner import first_hits

    boxes = collision_boxes(scene["world"])
    centers = np.array([b["center"] for b in boxes])
    half = np.array([b["size"] for b in boxes]) / 2
    targets = {t["id"]: t for t in plan["targets"]}
    for row in plan["checkpoints"]:
        cameras = rig.poses(pose(row))
        for name, ident in row["target_ids"].items():
            target = targets[ident]
            origin = cameras[name][:3, 3]
            corners = plate_corners(target)
            if (origin[1] - corners[0, 1]) * target["normal_y"] <= 0:
                raise ValueError(f'{target["cell_id"]} 标牌 {ident} 背向镜头 {name}')
            lo, hi = np.minimum(origin, corners.min(axis=0)), np.maximum(origin, corners.max(axis=0))
            candidates = np.flatnonzero(((centers - half <= hi) & (centers + half >= lo)).all(axis=1))
            objects = [boxes[i] for i in candidates if boxes[i]["id"] != f"plate-{ident}"]
            rays = np.vstack((corners, corners.mean(axis=0))) - origin
            lengths = np.linalg.norm(rays, axis=1)
            if (first_hits(origin, rays / lengths[:, None], objects) <= lengths).any():
                raise ValueError(f'{target["cell_id"]} 标牌 {ident} 在 {name} 方向受遮挡')


def plan_hash(plan):
    """Hash the frozen denominator itself, independent of current planner defaults."""
    fields = {k: v for k, v in plan.items() if k != "plan_hash"}
    return hashlib.sha256(json.dumps(fields, allow_nan=False, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def build_plan(layout, rig=None):
    """Freeze one connected task, including the expected calibration and image ledger."""
    layout = load_layout(layout)
    rig = _rig(rig)
    mounts = rig.poses([0.0] * 6)
    z_offset = sum(mounts[key][2, 3] for key in SIDE_CAMERAS) / 2
    route = layout["route"]
    lanes = {a["id"]: a for a in aisle_specs(layout)}
    racks = {r["id"]: r for r in layout["racks"]}
    tags = {t["id"]: t for t in resolve_markers(layout)["configured_tags"]}
    order = route["aisle_ids"]
    if len(order) != len(lanes) or set(order) != set(lanes):
        raise ValueError("航线必须恰好引用全部有效走廊各一次")
    pad = layout["pad"]
    rows, targets, cells, jobs, transitions = [], [], [], [], []
    edited = {p["id"]: p for p in layout.get("targets", [])}
    window = []

    def add(kind, x, y, z, yaw=0, **meta):
        row = dict(index=len(rows) + 1, x=round(float(x), 8), y=round(float(y), 8),
                   z=round(float(z), 8), yaw_deg=yaw, inspection=kind == "checkpoint", kind=kind, **meta)
        rows.append(row)
        return row

    def staging_tags(lane, end):
        boundary = lane["start_x_m" if end == "west" else "end_x_m"]
        return [tag for tag in tags.values() if tag["aisle_id"] == lane["id"] and
                (tag["x"] < boundary if end == "west" else tag["x"] > boundary)]

    # IDs depend on physical aisle, tier, station and face, not on traversal order.
    boards = {}
    for lane in lanes.values():
        rack = racks[lane["south_rack"]]
        n = rack["bays"]
        # The continuous videos survey between stops. Both structural end bays
        # have an inspection station, with a single station for a one-bay rack.
        for level in range(1, max(racks[lane[f"{face}_rack"]]["levels"] for face in ("south", "north")) + 1):
            for bay in sorted({0, n - 1}):
                for face in ("north", "south"):
                    boards[(lane["id"], level, bay, face)] = len(boards) + 1

    add("takeoff", pad["x"], pad["y"], TRANSIT_Z)
    entrance = "west"
    for i, lane_id in enumerate(order):
        lane = lanes[lane_id]
        rack = racks[lane["south_rack"]]
        y, start, end = (lane[k] for k in ("center_y_m", "start_x_m", "end_x_m"))
        limits = {"west": start - TURN_M, "east": end + TURN_M}
        staging = {"west": pad["x"], "east": end + 2}
        sign = 1 if entrance == "west" else -1
        if i or pad["y"] != y:
            add("entry", staging[entrance], y, TRANSIT_Z, 0 if sign > 0 else -180, aisle_id=lane_id)
        candidates = staging_tags(lane, entrance)
        if not candidates:
            raise ValueError(f"{lane_id} 缺少 {entrance} 入口的校准 Tag")
        tag = min(candidates, key=lambda t: abs(t["x"] - limits[entrance]))
        x = tag["x"] - sign * mounts["down"][0, 3]
        # FIRST starts a new physical fit. NEXT retains the original five-keyframe window.
        keep = route.get("calibration", "continue") == "continue" and bool(jobs)
        job = add("calibration", x, y, TRANSIT_Z, 0 if sign > 0 else -180, aisle_id=lane_id,
                  tag_id=tag["id"], continue_window=keep, direction=sign)
        window = (window + [tag["id"]])[-5:] if keep else [tag["id"]]
        jobs.append(dict(index=job["index"], aisle_id=lane_id, tag_id=tag["id"],
                         mode="NEXT" if keep else "FIRST", window=window))

        levels = route.get("levels", list(range(1, max(rack["levels"], racks[lane["north_rack"]]["levels"]) + 1)))
        if not levels or len(levels) != len(set(levels)):
            raise ValueError("启用层位为空或重复")
        side = entrance
        for j, level in enumerate(levels):
            pair = _cells(layout, lane, racks, level)
            cells.extend(pair)
            direction = 1 if side == "west" else -1
            # Holding +X between tiers avoids the lateral excursion after a 180° turn.
            # Travel still alternates, and the physical camera side follows heading.
            facing = {"forward": direction, "reverse": -direction, "fixed_east": 1}[route["direction"]]
            yaw = 0 if facing > 0 else -180
            z = sum(c["z"] for c in pair) / 2 - z_offset
            meta = dict(aisle_id=lane_id, level=level, direction=direction)
            add("enter" if not j else "change_level", limits[side], y, z, yaw, **meta)
            for bay in sorted({0, rack["bays"] - 1}, reverse=direction < 0):
                station = start + (bay + 0.5) * rack["bay_length_m"]
                ids = {}
                photo = f"{lane_id}-L{level:02}-B{bay + 1:02}"
                for cell in pair:
                    camera = SIDE_CAMERAS[0 if facing * cell["normal_y"] < 0 else 1]
                    ident = boards[(lane_id, level, bay, cell["face"])]
                    ids[camera] = ident
                    targets.append(_plate(cell, ident, camera, photo, station, edited, y))
                centre = np.mean([p["center"] for p in targets[-2:]], axis=0)
                add("checkpoint", centre[0], y, centre[2] - z_offset, yaw, photo_no=photo, target_ids=ids, **meta)
            side = "west" if side == "east" else "east"
            add("exit", limits[side], y, z, yaw, **meta)

        next_lane = lanes[order[i + 1]] if i + 1 < len(order) else None
        # A closed or unmarked far entrance requires a complete powered return
        # through the current aisle, never a lateral shortcut through the racks.
        if side == "east" and not (next_lane and lane["east_open"] and next_lane["east_open"]
                                   and staging_tags(next_lane, side)):
            heading = 0 if route["direction"] == "fixed_east" else -180
            add("turn_back", limits[side], y, TRANSIT_Z, heading, aisle_id=lane_id)
            add("return_pass", limits["west"], y, TRANSIT_Z, heading, aisle_id=lane_id)
            side = "west"
        departure = add("crossing" if next_lane else "return", staging[side], y, TRANSIT_Z,
                        0 if side == "west" else -180, aisle_id=lane_id)
        if next_lane:
            transitions.append(dict(id=f'{lane_id}-{next_lane["id"]}', from_aisle=lane_id,
                                    to_aisle=next_lane["id"], end=side,
                                    start_index=departure["index"], end_index=departure["index"] + 1))
        entrance = side
    if (rows[-1]["x"], rows[-1]["y"]) != (pad["x"], pad["y"]):
        add("home", pad["x"], pad["y"], TRANSIT_Z)
    if len(rows) > MAX_POINTS:
        raise ValueError(f"共 {len(rows)} 点，超过单次任务 {MAX_POINTS} 点，请减少检查层数或跨站")
    if edited:
        raise ValueError(f"目标 ID {sorted(edited)} 不在启用层或布局已改变，请重新选择标牌")
    if "waypoints" in route:
        _overrides(rows, route["waypoints"])
    _check_legs(rows, lanes, pad)
    _check_views(rows, targets, tags, rig)
    legs = []
    for a, b in pairwise(rows):
        d = math.dist([a[k] for k in "xyz"], [b[k] for k in "xyz"])
        legs.append(dict(start=a["index"], end=b["index"], kind=b["kind"], length_m=round(d, 8),
                         line_ids=[p["id"] for p in layout["lines"] if p.get("aisle_id") == b.get("aisle_id")]
                         if b["kind"] in ("checkpoint", "exit", "calibration", "return_pass") else []))
    plan = dict(version=1, route_hash=layout_digests(layout)["route_hash"], pad=pad.copy(),
                aisles=[dict(lanes[k], aisle_id=k) for k in order], waypoints=rows, legs=legs,
                targets=targets, cells=cells, checkpoints=[r for r in rows if r["inspection"]],
                transitions=transitions, calibrations=jobs, search_forward_clearance_m=SEARCH_M,
                route_length_m=round(sum(leg["length_m"] for leg in legs), 8),
                planned_length_m=round(sum(l["end_x_m"] - l["start_x_m"] for l in lanes.values()), 8))
    plan["plan_hash"] = plan_hash(plan)
    return plan


def _sweep_samples(rows, start, *, landing, search):
    """Sample yaw arcs as well as all position chords. The index is not a flight clock."""
    if start is None:
        # SITL always starts at the ENU origin. The first request is vertical.
        path = [[0, 0, 0.10, 0, 0, 0], [0, 0, rows[0]["z"], 0, 0, 0]]
    else:
        path = [pose(start) if isinstance(start, dict) else list(start)]
    for row in rows:
        point = pose(row)
        if search and row.get("tag_id") is not None:
            # The inbound chord already covers the backward search.
            dx, dy = point[0] - path[-1][0], point[1] - path[-1][1]
            if math.hypot(dx, dy) <= 0.02:
                raise ValueError(f'Tag {row["tag_id"]} 缺少水平入点方向，无法核验寻码航段')
            scale = SEARCH_M / math.hypot(dx, dy)
            path.extend([point, [point[0] + scale * dx, point[1] + scale * dy, *point[2:]]])
        path.append(point)
    if landing:
        path.append([*path[-1][:2], 0.10, *path[-1][3:]])
    yield dict(t=0.0, pose=path[0])
    for i, (a, b) in enumerate(pairwise(path)):
        delta = math.remainder(b[5] - a[5], 2 * math.pi)
        # A five-degree arc on the 226 mm hub radius has <0.22 mm chord sagitta.
        count = max(1, math.ceil(abs(delta) / math.radians(5)))
        for j in range(1, count + 1):
            u = j / count
            p = [v + (w - v) * u for v, w in zip(a[:5], b[:5])]
            yield dict(t=i + u, pose=[*p, a[5] + delta * u])


def check_path(scene, rows, *, start=None, landing=False, search=False):
    """Run the common five-sphere sweep on a proposed ground_station or 02 route without dispatch."""
    from .factory.contact import swept_clearance

    if not 1 <= len(rows) <= MAX_POINTS:
        raise ValueError(f"单次任务应含 1 至 {MAX_POINTS} 个航点")
    configured = {t["id"] for t in scene.get("configured_tags", scene.get("tags", []))}
    for i, row in enumerate(rows, 1):
        if not all(math.isfinite(v) for v in pose(row)) or not 0.10 <= row["z"] <= 50:
            raise ValueError(f"航点 {i} 的位置、姿态或飞行高度无效")
        if row.get("tag_id") is not None and row["tag_id"] not in configured:
            raise ValueError(f'航点 {i} 未配置 Tag {row["tag_id"]}')
    path = list(_sweep_samples(rows, start, landing=landing, search=search))
    if any(len(p["pose"]) != 6 or not np.isfinite(p["pose"]).all() for p in path):
        raise ValueError("无法确认起始姿态，停止派发")
    result = swept_clearance(scene, path)
    if not result:
        raise ValueError("缺少厂房碰撞数据，停止派发")
    if result["collision"]:
        raise ValueError(f'航段净空不足 {result["part"]} 对 {result["box"]} '
                         f'{1000 * result["clearance_m"]:.2f} mm，请调整航点或布局')
    if (result.get("plant_travel") or {}).get("collision"):
        raise ValueError(f'植株全行程保守净空不足 {result["plant_travel"]["box"]}，请调整航段')
    if not result.get("airframe_04", {}).get("separated", True):
        bound = result["airframe_04"]
        raise ValueError(f'04 实体转动包络保守净空不足 {bound.get("box", bound.get("error"))}，请复核航段')
    # The scanner's time is the fractional path index for this static check.
    result["path_index"] = result.pop("t")
    return result


def preflight(scene, rig=None):
    """Reject stale route, geometry or camera bindings before a simulated launch."""
    from .factory.multihall import world_from_layout

    world = scene.get("world", {})
    if not world.get("layout") or "inspection_plan" not in scene:
        raise ValueError("缺少布局或冻结任务，请重新导入场景")
    layout = load_layout(world["layout"])
    if layout_hash(layout) != scene.get("layout_hash"):
        raise ValueError("布局已修订，请重新生成路线和资产")
    rig = _rig(rig)
    plan = build_plan(layout, rig)
    if plan != scene["inspection_plan"] or plan["waypoints"] != scene.get("waypoints"):
        raise ValueError("航线、标定或目标已改变，请用当前布局重新生成任务")
    if plan["targets"] != world.get("targets"):
        raise ValueError("架面标牌与冻结计划不一致，请重新导出")
    for key, objects in resolve_markers(layout).items():
        if key == "configured_tags" and key not in layout and key not in scene:
            continue
        if objects != scene.get(key, []):
            raise ValueError(f"{key} 与布局不符，请重新生成印刷层和任务")
    # Replaying a frozen v1 record must use its own supported mesh version,
    # never the current editor default. Unknown versions are rejected upstream.
    expected = world_from_layout(layout, mesh_version=world.get("crop", {}).get("mesh_version"))
    for key in ("body", "crop", "boxes", "origin"):
        if expected[key] != world.get(key):
            raise ValueError(f"厂房 {key} 或碰撞模型已改变，请重新生成并预检")
    _check_obstructions(scene, plan, rig)
    clearance = check_path(scene, plan["waypoints"], landing=True, search=True)
    return dict(layout_hash=scene["layout_hash"], rig_hash=rig.rig_hash, plan_hash=plan["plan_hash"],
                clearance=clearance, route_length_m=plan["route_length_m"], cells=len(plan["cells"]),
                waypoints=len(plan["waypoints"]), photos=len(plan["checkpoints"]), originals=len(plan["targets"]),
                aisles=len(plan["aisles"]), transitions=len(plan["transitions"]), calibrations=plan["calibrations"])


def main():
    """Review the generated mission and preflight result without creating a ROS session."""
    from .layout import layout_scene
    from .recording import write_json

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    parser.add_argument("--camera-rig", default="04")
    parser.add_argument("--output", type=Path, help="保存预检通过的计划、标牌坐标与拍摄清单")
    args = parser.parse_args()
    try:
        rig = _rig(args.camera_rig)
        scene = layout_scene(args.layout, rig=rig)
        result = preflight(scene, rig)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            write_json(args.output, scene["inspection_plan"])
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    except (OSError, KeyError, ValueError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
