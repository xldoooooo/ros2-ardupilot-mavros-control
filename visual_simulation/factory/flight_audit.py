"""Read-only, offline refinement of 04 SITL clearance alarms.

Keep the recorded primary verdict. Reject changed assets, inspect every truth
chord, and replay only the independent organs in possible contact patches.
"""

import argparse
import hashlib
import json
from collections import defaultdict
from dataclasses import replace
from pathlib import Path

import numpy as np

from ..inspection_media.volume_io import read_jpeg, volume_location
from ..recording import _decoder, sha256
from ..scanner import AUDIT_CHUNK
from ..ue.airframe03 import components
from . import checked_asset
from .contact import collision_boxes
from .dynamics import FLOW, HZ, Dynamics
from .envelopes import GROUP, ROUNDING_M, _chords, _vehicle, full_travel_boxes
from .rig import Rig

SLICE_M = 0.012  # Group whole triangles by lowest FLU height, never truncate a face.


def _sections(aircraft):
    """Bound every 04 shell triangle, rotating blade and articulated gimbal."""
    for name, (pivot, (vertices, indices)) in components(Rig(aircraft), "04").items():
        center = pivot / 1000
        xyz = vertices[:, :3].astype(float)
        if name.startswith("rotor"):
            lo, hi = xyz.min(0), xyz.max(0)
            hi[:2] = np.linalg.norm(xyz[:, :2], axis=1).max()
            lo[:2] = -hi[:2]
        elif name.startswith("gimbal"):
            hi = np.full(3, np.linalg.norm(xyz, axis=1).max())
            lo = -hi
        else:
            tri = xyz[indices.reshape(-1, 3)]
            bins = np.floor(tri[:, :, 2].min(axis=1) / SLICE_M)
            for z in np.unique(bins):
                piece = tri[bins == z].reshape(-1, 3)
                yield name, piece.min(0) + center, piece.max(0) + center
            continue
        yield name, lo + center, hi + center


def _bounds(box):
    half = np.array(box["size"]) / 2 + ROUNDING_M
    return box["center"] - half, box["center"] + half


def _possible(truth, boxes, low, high, alerts, body):
    """Collect every chord without a proof of separation, plus original alarm windows."""
    bottom, top = np.array([_bounds(b) for b in boxes]).transpose(1, 0, 2)
    selected = defaultdict(list)
    for offset in range(0, len(truth) - 1, AUDIT_CHUNK):
        poses = truth[offset : offset + AUDIT_CHUNK + 1, 1:7]
        lo, hi = _chords(poses, low, high)
        groups = np.arange(0, len(lo), GROUP)
        a = np.minimum.reduceat(lo, groups, axis=0)
        b = np.maximum.reduceat(hi, groups, axis=0)
        possible = np.ones((len(groups), len(bottom)), bool)
        for axis in range(3):
            possible &= a[:, axis, None] <= top[:, axis]
            possible &= b[:, axis, None] >= bottom[:, axis]
        for group, box in zip(*np.nonzero(possible)):
            j = groups[group]
            hits = (
                (lo[j : j + GROUP] <= top[box]) & (hi[j : j + GROUP] >= bottom[box])
            ).all(axis=1)
            if hits.any():
                selected[boxes[box]["id"]].append(offset + j + np.flatnonzero(hits))
    # A five-sphere warning can concern a completely separated part. Include
    # all its neighbouring chords even when the original 04 test excluded it.
    radius = max(
        body["body_radius_m"], 2**0.5 * body["hub_xy_m"] + body["rotor_radius_m"]
    )
    pos = truth[:, 1:4]
    for k, box in enumerate(boxes):
        if box["id"] not in alerts:
            continue
        overlap = np.minimum(pos[:-1], pos[1:]) <= top[k] + radius
        overlap &= np.maximum(pos[:-1], pos[1:]) >= bottom[k] - radius
        selected[box["id"]].append(np.flatnonzero(overlap.all(axis=1)))
    return {name: np.unique(np.concatenate(rows)) for name, rows in selected.items()}


class _Replay(Dynamics):
    """Observe each real fixed step without changing inputs or the integrator."""

    def _physics(self, pose, velocity, rpm):
        super()._physics(pose, velocity, rpm)
        for part in self.watch.get(self._tick, ()):
            sl = slice(part.begin, part.begin + part.count)
            self.states[part.name][self._tick] = np.column_stack(
                (self.displacement[sl], self.twist[sl])
            )


def _ranges(indices, source, drive):
    """Include held drive states, every 120 Hz state in between and the next drive."""
    start = np.searchsorted(drive, source[indices], side="right") - 1
    end = np.searchsorted(drive, source[indices + 1], side="left").clip(
        max=len(drive) - 1
    )
    if np.any(start < 0):
        raise ValueError("动力学首帧晚于待复核区间")
    ticks = np.floor((drive - drive[0]) * HZ + 1e-8).astype(int)
    first = ticks[start]
    length = ticks[end] - first + 1
    offsets = length.cumsum() - length
    union = np.repeat(first - offsets, length) + np.arange(length.sum())
    return offsets, union


def _replay(world, rig, selected, source, rows, exposures):
    """Start from the first drive. Organ responses depend on wake history and their own state."""
    drive = np.array([row["source_s"] for row in rows])
    organs, parts, ranges = [], [], {}
    for part in rig.parts:
        if part.count and part.name in selected:
            parts.append(replace(part, begin=len(organs)))
            organs.extend(rig.organs[part.begin : part.begin + part.count])
            ranges[part.name] = _ranges(selected[part.name], source, drive)
    if not parts:
        return {}, {}
    solver = _Replay(world, organs, parts)
    if np.any(np.diff(drive) <= 0) or np.any(
        np.diff(drive) > solver.params.reset_gap_s
    ):
        raise ValueError("drive 非单调或跨越重置边界")
    solver.watch = defaultdict(list)
    solver.states = defaultdict(dict)
    for part in parts:
        for tick in np.unique(ranges[part.name][1]):
            solver.watch[tick].append(part)
    check = defaultdict(list)
    for frame in exposures:
        check[frame["plant_source_s"]].append(frame)
    for row in rows:
        if not row.get("valid", True):
            raise ValueError("不支持断续驱动")
        solver.advance(
            row["source_s"],
            row["pose"],
            row.get("rpm"),
            row.get("outputs"),
            row.get("armed"),
        )
        for frame in check.get(solver.t, ()):
            frame["max_phase_error_rad"] = float(
                np.max(abs(solver.phase - frame["phase_rad"]))
            )
            frame["max_rpm_error"] = float(np.max(abs(solver.rpm - frame["rpm"])))
    dynamic = {}
    for part in parts:
        name = part.name
        offsets, union = ranges[name]
        ticks, back = np.unique(union, return_inverse=True)
        local = replace(part, begin=0)
        extents = []
        for tick in ticks:
            xyz, _ = rig.deformed(local, solver.states[name][tick])
            extents.append((xyz.min(0), xyz.max(0)))
        low, high = np.asarray(extents, dtype=float)[back].transpose(1, 0, 2)
        dynamic[name] = (
            np.minimum.reduceat(low, offsets, axis=0) - ROUNDING_M,
            np.maximum.reduceat(high, offsets, axis=0) + ROUNDING_M,
        )
    return dynamic, solver.states


def _narrow(truth, indices, bounds, sections):
    """Enclose each interval independently, including wrapped roll, pitch and yaw."""
    if not len(indices):
        raise ValueError("原始预警与轨迹不符")
    # Endpoint pairs may be noncontiguous. Discard the artificial chord from
    # the end of one interval to the start of the next.
    pairs = np.column_stack((indices, indices + 1)).ravel()
    poses = truth[pairs, 1:7]
    bottom, top = bounds
    gaps = {}
    for name, low, high in sections:
        lo, hi = _chords(poses, low - ROUNDING_M, high + ROUNDING_M)
        gap = np.maximum(lo[::2] - top, bottom - hi[::2]).max(axis=1)
        gaps[name] = np.minimum(gaps.get(name, np.inf), gap)
    closest = np.minimum.reduce(list(gaps.values()))
    i = indices[closest.argmin()]
    return {
        "chords": len(indices),
        "min_axis_gap_m": float(closest.min()),
        "component_min_m": {k: float(v.min()) for k, v in gaps.items()},
        "interval_s": truth[i : i + 2, 0].tolist(),
        "unresolved_chords": int(np.count_nonzero(closest <= 0)),
    }, gaps


def _nearest(point, xyz, faces):
    """Exact point to triangle distance, including edges and degenerate faces."""
    a, b, c = np.asarray(xyz, float)[faces].transpose(1, 0, 2)

    def dot(u, v):
        return (u * v).sum(axis=1)

    u, v, w = b - a, c - a, point - a
    uu, uv, vv, wu, wv = dot(u, u), dot(u, v), dot(v, v), dot(w, u), dot(w, v)
    det = uu * vv - uv**2
    denominator = np.where(det > 0, det, 1.0)
    s, t = (vv * wu - uv * wv) / denominator, (uu * wv - uv * wu) / denominator
    projection = a + s[:, None] * u + t[:, None] * v
    projection[(det <= 0) | (s < 0) | (t < 0) | (s + t > 1)] = np.inf
    choices = [projection]
    for start, stop in ((a, b), (b, c), (c, a)):
        edge = stop - start
        ratio = dot(point - start, edge) / np.maximum(dot(edge, edge), 1e-30)
        choices.append(start + ratio.clip(0, 1)[:, None] * edge)
    delta = np.linalg.norm(np.asarray(choices) - point, axis=2)
    k, face = np.unravel_index(delta.argmin(), delta.shape)
    return int(face), choices[k][face], float(delta[k, face])


def _witness(item, truth, drive, rig, states, part):
    """Locate the recorded synthetic tip point relative to the actual deformed patch."""
    tip = item["tip_witness"]
    j = int(np.argmin(abs(truth[:, 0] - tip["t"])))
    d = np.searchsorted(drive, truth[j, 7], side="right") - 1
    tick = int(np.floor((drive[d] - drive[0]) * HZ + 1e-8))
    data = states[tick]
    xyz, faces = rig.deformed(replace(part, begin=0), data)
    face, point, distance = _nearest(np.array(tip["tip_enu_m"]), xyz, faces)
    joints = (
        np.unique(rig.meshes[part.mesh][0][faces[face], 8].astype(int)) + part.begin
    )
    return {
        "t": tip["t"],
        "truth_t": truth[j, 0],
        "frame": int(truth[j, 8]),
        "pose": truth[j, 1:7].tolist(),
        "source_s": truth[j, 7],
        "drive_source_s": drive[d],
        "tick": tick,
        "part": item["part"],
        "bounds_enu_m": [xyz.min(0).tolist(), xyz.max(0).tolist()],
        "max_bend_m": float(np.linalg.norm(data[:, :3], axis=1).max()),
        "tip_enu_m": tip["tip_enu_m"],
        "closest_enu_m": point.tolist(),
        "point_to_mesh_m": distance,
        "triangle": face,
        "global_joint": joints.tolist(),
        "kind": [rig.organs[i][0] for i in joints],
    }


def _frames(record, times):
    """Retain references to nearest saved exposures without modifying the recording."""
    if not times:
        return []
    nearest = {}
    with (record / "exposures.jsonl").open("rb") as stream:
        for line in stream:
            row = json.loads(line)
            if row.get("status") != "ok" or "plant_source_s" not in row:
                continue
            for t in times:
                key = (t, row["camera_id"])
                if key not in nearest or abs(row["t"] - t) < abs(nearest[key]["t"] - t):
                    nearest[key] = row
    result = []
    keys = (
        "camera_id",
        "seq",
        "frame",
        "t",
        "source_s",
        "plant_source_s",
        "rpm",
        "phase_rad",
        "max_bend_m",
        "path",
        "sha256",
    )
    for (event, _), row in sorted(nearest.items()):
        frame = {k: row[k] for k in keys}
        if volume_location(row):
            read_jpeg(record, row)
            frame.update({k: row[k] for k in ("volume", "jpeg_offset", "jpeg_bytes")})
        else:
            path = (record / frame["path"]).resolve()
            if not path.is_relative_to(record.resolve()) or sha256(path) != frame["sha256"]:
                raise ValueError("原片路径或校验码不符")
        result.append(dict(event_s=event, **frame))
    return result


def _read(record, count):
    """Bind the report to the entire timeline during the single sequential read."""
    truth = np.empty((count, 9))
    i, rows = 0, []
    decode = _decoder(("truth", "drive"))
    digest = hashlib.sha256()
    with (record / "timeline.jsonl").open("rb") as stream:
        for line in stream:
            digest.update(line)
            if not line.endswith(b"\n"):
                raise ValueError("时间线尾部不完整")
            row = decode(line)
            if row is None:
                continue
            if row["stream"] == "drive":
                rows.append(row)
            else:
                truth[i] = [row["t"], *row["pose"], row["source_s"], row["seq"]]
                i += 1
    if (
        i != count
        or count < 2
        or not rows
        or not np.isfinite(truth).all()
        or np.any(np.diff(truth[:, [0, 7]], axis=0) <= 0)
    ):
        raise ValueError("真值计数或时序不符")
    return truth, rows, digest.hexdigest()


def audit(record):
    """Preserve the recorded clearance object verbatim and add independent evidence."""
    from ..layout import layout_hash

    record = Path(record)
    manifest = json.loads((record / "manifest.json").read_bytes())
    original = json.loads((record / "metrics.json").read_bytes())["clearance"]
    setup = json.loads((record / "camera_rig.json").read_bytes())
    world = manifest["scene"]["world"]
    if (
        manifest["mode"] != "sitl"
        or setup["aircraft_id"] != "04"
        or not world.get("layout")
    ):
        raise ValueError("仅支持多廊 04 SITL 记录")
    identity = layout_hash(world["layout"])
    if identity != manifest["scene"]["layout_hash"]:
        raise ValueError("记录布局不符")
    aircraft, hall = (checked_asset(world, kind) for kind in ("aircraft", "hall"))
    for path in (aircraft, hall):
        known = [
            v for key, v in manifest["assets"].items() if Path(key).name == path.name
        ]
        if known != [sha256(path)]:
            raise ValueError(f"{path.name} 摘要与记录不符")
    low, high, digest, _ = _vehicle(aircraft, aircraft.stat().st_mtime_ns)
    if original["airframe_04"]["geometry_sha256"] != digest:
        raise ValueError("04 机体版本与原始扫掠不符")
    boxes = full_travel_boxes(world, collision_boxes(world))
    if any("velocity_m_s" in b or "active_s" in b for b in boxes):
        raise ValueError("含额外运动物体，无法复核")
    truth, rows, timeline_hash = _read(record, original["samples"])
    alerts = original["contacts"] + original["plant_travel"]["contacts"]
    ids = {a["box"] for a in alerts}
    if not ids.issubset({b["id"] for b in boxes}):
        raise ValueError("原始预警引用了未知对象")
    selected = _possible(truth, boxes, low, high, ids, world["body"])
    events = {a["t"] for a in alerts}
    exposures = _frames(record, events)
    rig = Rig(hall, world["origin"])
    parts = {p.name: p for p in rig.parts if p.count}
    dynamic, states = _replay(world, rig, selected, truth[:, 7], rows, exposures)
    if dynamic and any(
        e.get("max_phase_error_rad", np.inf) > 1e-7
        or e.get("max_rpm_error", np.inf) > 1e-7
        for e in exposures
    ):
        raise ValueError("最近曝光的相位或转速与驱动回放不符")
    sections = list(_sections(aircraft))
    drive = np.array([row["source_s"] for row in rows])
    results = {}
    for box in boxes:
        name = box["id"]
        if name not in selected:
            continue
        indices = selected[name]
        bounds = dynamic[name] if name in parts else _bounds(box)
        result, gaps = _narrow(truth, indices, bounds, sections)
        result["kind"] = box["kind"]
        result["review"] = []
        for alert in alerts:
            if alert["box"] != name:
                continue
            t = alert["t"]
            mask = (truth[indices, 0] <= t) & (truth[indices + 1, 0] >= t)
            event = {
                "t": t,
                "part": alert["part"],
                "component_min_m": {k: float(v[mask].min()) for k, v in gaps.items()},
            }
            if name in parts and alert.get("tip_witness"):
                event["witness"] = _witness(
                    alert, truth, drive, rig, states[name], parts[name]
                )
            result["review"].append(event)
        results[name] = result
    return {
        "record": record.name,
        "status": manifest["status"],
        "source": manifest["code"],
        "layout_hash": identity,
        "timeline_sha256": timeline_hash,
        "flow_cpp_sha256": sha256(FLOW),
        "manifest_sha256": sha256(record / "manifest.json"),
        "hall_sha256": sha256(hall),
        "metrics_sha256": sha256(record / "metrics.json"),
        "original": original,
        "drive": len(rows),
        "truth_chords": len(truth) - 1,
        "objects": len(boxes),
        "fixed_hz": HZ,
        "method": "Full-travel AABB rejection then whole 04 triangles by FLU height, rotating discs, "
        "gimbal spheres and replayed 120 Hz vertex bounds. Nonpositive gaps are inconclusive.",
        "all_chords_separated": not any(
            r["unresolved_chords"] for r in results.values()
        ),
        "reviewed": results,
        "exposures": exposures,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--record", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(args.record.resolve()):
        parser.error("派生报告应独立保存")
    evidence = audit(args.record)
    payload = json.dumps(evidence, indent=2, ensure_ascii=False, allow_nan=False)
    with args.output.open("x", encoding="utf-8") as stream:
        stream.write(payload + "\n")
    print(
        json.dumps(
            {
                "reviewed": len(evidence["reviewed"]),
                "separated": evidence["all_chords_separated"],
                "original_collision": evidence["original"]["collision"],
            }
        )
    )


if __name__ == "__main__":
    main()
