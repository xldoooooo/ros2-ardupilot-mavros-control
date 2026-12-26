"""Check static 04 landmark projections against actual UE and EGL camera pixels.

The replay contains only body states and scheduled camera requests. World
landmarks and pixel references live in a separate offline audit table.
"""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import cv2 as cv
import numpy as np

from ..camera_rig import CameraRig, ExposureClock
from ..field.survey import markers
from ..inspection_media.gimbal import PlateReader, panel_masks
from ..inspection_plan import pixels
from ..layout import layout_hash, load_layout
from ..metrics import stats
from ..recording import sha256, write_json
from .bridge import bind_geometry
from .multicam import request
from .optics_capture import capture_index, decode

_CORNERS = ("TL", "TR", "BR", "BL")


def _key(row):
    return row["kind"], str(row.get("object_id", row.get("id"))), row["aisle_id"], row["camera_id"]


def _references(qt, layout, rig):
    """Match every Qt map row to exactly one pose and reprojection in the frozen rig."""
    info = json.loads((qt / "summary.json").read_text(encoding="utf-8"))
    table = qt / "audit.csv"
    if (info["rig_hash"] != rig.rig_hash or info["layout_hash"] != layout_hash(layout)
            or info["farm"] != layout["farm"] or info["audit_sha256"] != sha256(table)):
        raise ValueError("Qt 审计表、场地、布局或装配摘要不一致")
    with table.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    points = {(*_key(row), row["landmark"]): row for row in rows}
    if len(points) != len(rows) or len(rows) != info["samples"]:
        raise ValueError("Qt 点位重复或总数不符")
    groups, cameras = {}, rig.cameras
    for item in info["poses"]:
        pose = tuple(item["pose_enu_flu"])
        if (not np.allclose([*pose[3:5], np.sin(pose[5])], 0, rtol=0, atol=1e-7)
                or item["kind"] == "line_end" and np.cos(pose[5]) < 0):
            raise ValueError("固定姿态要求水平并沿廊道，线端按 +X 朝向拍摄")
        name = item["camera_id"]
        group = groups.setdefault(pose, {})
        if name in group:
            raise ValueError(f"同姿态有重复的相机 {name}")
        rig.reset()
        optical = rig.poses(pose)[name]
        if not np.allclose(optical, item["T_world_camera"], rtol=0, atol=1e-7):
            raise ValueError(f"{name} 光心或姿态与 Qt 不一致")
        group[name] = []
        for label in item["point_labels"]:
            row = points.pop((*_key(item), label))
            if row["kind"] == "rack_end" and not np.isclose(float(row["z_m"]), 1.6):
                raise ValueError("本立柱量尺仅支持 1.6 m 高度参考点")
            xyz = [[float(row[f"{k}_m"]) for k in "xyz"]]
            ref = np.array([float(row[f"research_{k}"]) for k in "uv"])
            # This checks serialization and conventions only, never actual camera pixels.
            if not np.allclose(pixels(cameras[name], optical, xyz)[0], ref, rtol=0, atol=1e-5):
                raise ValueError(f"{item['id']} {label} 的科研投影与固定姿态不一致")
            group[name].append(row)
    if points or not groups:
        raise ValueError("Qt 点位未完全配对")
    return info, groups


def prepare(qt, layout, output):
    """Write a static pose series with sparse V2 exposures, never a flight trajectory."""
    layout = load_layout(layout)
    rig = CameraRig("04")
    info, groups = _references(Path(qt), layout, rig)
    cameras = rig.cameras
    clock = ExposureClock(cameras)
    rows, counts = [], Counter()
    destination = Path(output)
    destination.mkdir(parents=True, exist_ok=False)
    source = destination / "fixed.jsonl"
    session = "landmarks-" + info["audit_sha256"][:20]
    with source.open("x", encoding="utf-8") as stream:
        for frame, (pose, group) in enumerate(groups.items()):
            now = clock.time_ns("down", frame)
            events = clock.due(now, active=group)
            if {event["camera_id"] for event in events} != group.keys() or len(events) != len(group):
                raise ValueError("固定姿态核验要求同相位、同频率的 04 三路时钟")
            rig.reset()
            optical = rig.poses(pose)
            for event in events:
                name = event["camera_id"]
                event["T_world_camera"] = optical[name].tolist()
                counts[name] += 1
                rows.extend(dict(row, frame=frame) for row in group[name])
            state = {"frame": frame, "t": now * 1e-9, "source_ns": now, "pose": pose, "gimbals": rig.gimbals,
                     "rpm": [0.] * 4, "phase_rad": [0.] * 4, "plant_source_s": 0., "count": 0}
            header = request(state, info["farm"], info["layout_hash"], rig.rig_hash, session, events, cameras)
            print(json.dumps(header, allow_nan=False, separators=(",", ":")), file=stream)
    # No rotor motion or deformed organs in these independent pose checks.
    source.with_suffix(".bin").write_bytes(b"")
    write_json(destination / "camera_rig.json", rig.snapshot)
    table = destination / "points.csv"
    with table.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    meta = {k: info[k] for k in ("farm", "layout_hash", "layout_id", "revision", "mesh_version", "native_glb_sha256",
                                  "rig_hash", "audit_sha256", "samples")}
    meta.update(poses=len(groups), exposures=dict(counts), static=True, source_sha256=sha256(source),
                points_sha256=sha256(table), payload_sha256=sha256(source.with_suffix(".bin")))
    write_json(destination / "plan.json", meta)
    return meta


def _edge(profile, guess, radius, sign=None):
    """Locate a tape step of known sign or an unsigned edge across several scanlines."""
    lo, hi = round(guess - radius), round(guess + radius)
    if lo < 0 or hi >= profile.shape[-1] or lo >= hi:
        return None
    diff = np.diff(profile[..., lo:hi + 1].astype(float))
    gradient = np.abs(diff).mean(axis=0) if sign is None else sign * diff
    peak = int(np.argmax(gradient))
    if gradient[peak] <= 0:
        return None
    return float(lo + peak + .5)


def _board(image, box):
    """Measure four border edges around the *observed* number panel, facing the lens."""
    x, y, w, h = box
    # The printed white panel is 327 × 204 inside a 350 × 300 bitmap.
    # Its proportions only seed an edge search within half a dark border.
    horizontal = image[y + 3:y + h - 3, :]
    vertical = image[:, x + 3:x + w - 3].T
    dx, dy = w / 327, h / 204
    # A shaded rack behind the print may be darker than its printed border.
    left = _edge(horizontal, x - .5 - 12 * dx, 6 * dx)
    right = _edge(horizontal, x + w - .5 + 11 * dx, 6 * dx)
    top = _edge(vertical, y - .5 - 85 * dy, 6 * dy)
    bottom = _edge(vertical, y + h - .5 + 11 * dy, 6 * dy)
    if None in (left, right, top, bottom):
        return None
    return [[left, top], [right, top], [right, bottom], [left, bottom]]


def _panel_boxes(mask):
    """Skip tiny highlights before tracing the candidate white paper boundaries."""
    _, labels, regions, _ = cv.connectedComponentsWithStats(mask)
    for index in np.flatnonzero(regions[:, cv.CC_STAT_HEIGHT] >= 30):
        x, y, w, h = map(int, regions[index, :4])
        if index and 1.15 < w / h < 1.65:
            region = (labels[y:y + h, x:x + w] == index).astype(np.uint8)
            outlines = cv.findContours(region, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)[0]
            if any(cv.contourArea(c) >= .8 * w * h for c in outlines):
                yield x, y, w, h


def _boards(image, reader):
    small = cv.resize(image, None, fx=.5, fy=.5, interpolation=cv.INTER_AREA)
    half = reader.visible(small, scale=2)
    visible = half or reader.visible(image, scale=1)
    found, boxes = {}, {}
    if visible:
        for mask in panel_masks(image, measure=True):
            for x, y, w, h in _panel_boxes(mask):
                for number, center in visible.items():
                    delta = np.array(center) - [x + (w - 1) / 2, y + (h - 1) / 2]
                    if number not in found and np.linalg.norm(delta) < .05 * h:
                        box = (x, y, w, h)
                        if corners := _board(image, box):
                            found[number] = corners
                            boxes[number] = box
            if len(found) == len(visible):
                break
    return {"half": half, "read": visible, "panels": boxes, "target": found}


def _post(image, intrinsic):
    """Interpolate the blank post centre from a unique visible pair of recessed slots."""
    # grow.post uses a 7 × 14 mm slot, pitched 66 mm in each row of five.
    # This ruler applies only to the standard 235 mm lip, 500 mm spacing.
    separation = .5 - 4 * .066
    top = .235 + 3 * .5 + .026
    blurred = cv.medianBlur(image, 5)
    for threshold in (50, 92):
        slots = []
        mask = cv.inRange(blurred, 0, threshold)
        for contour in cv.findContours(mask, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)[0]:
            x, y, w, h = cv.boundingRect(contour)
            if y == 0 or y + h >= len(image) or h < 15 or not .36 < w / h < .67:
                continue
            if cv.contourArea(contour) >= .78 * w * h:
                slots.append([x + (w - 1) / 2, y + (h - 1) / 2, w, h])
        pairs = [(a, b) for a in slots for b in slots
                 if abs(a[0] - b[0]) < .25 * a[2] and abs(a[3] - b[3]) < .2 * a[3]
                 and abs(2 * (b[1] - a[1]) / (a[3] + b[3]) - separation / .014) < 2]
        if not pairs:
            continue
        if len(pairs) > 1:
            return {"ambiguous_slot_pairs": len(pairs)}
        a, b = pairs[0]
        depth = intrinsic[1][1] * separation / (b[1] - a[1])
        principal = np.asarray(intrinsic)[:2, 2]
        uv = [(a[0] + b[0]) / 2, a[1] + (b[1] - a[1]) * (top - 1.6) / separation]
        # Slot face is 2 mm behind the nominal rack face. Both planes are frontoparallel.
        center = principal + (uv - principal) * depth / (depth - .002)
        return {"slots": [a, b], "slot_depth_m": depth, "rack_end": center.tolist()}
    return {}


def _tape(image, tags):
    """Locate straight dark tape by local contrast, then read its end in the original."""
    # Downward 04 sees +X towards image top. A start has dark tape above, an end below.
    smooth = cv.blur(image.astype(np.float32), (5, 27))
    floor = cv.morphologyEx(smooth, cv.MORPH_CLOSE, np.ones((1, 61), np.uint8))
    mask = ((smooth < .66 * floor) & (floor - smooth > 2.5)).astype(np.uint8)
    mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, np.ones((31, 5), np.uint8))
    mask = cv.morphologyEx(mask, cv.MORPH_OPEN, np.ones((55, 9), np.uint8))
    edges = {"start": [], "end": []}
    for contour in cv.findContours(mask, cv.RETR_LIST, cv.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv.boundingRect(contour)
        if w < 12 or h < 3 * w or cv.contourArea(contour) < .65 * w * h:
            continue
        if any(cv.pointPolygonTest(quad, (x + w / 2, y + h / 2), False) >= 0 for quad in tags.values()):
            continue
        profile = image[:, x + w // 5:x + w - w // 5].mean(axis=1)
        for key, pos, sign in (("start", y + h, 1), ("end", y, -1)):
            v = _edge(profile, pos, 14, sign)
            if v is None:
                continue
            boundary = round(v + .5)
            if boundary < 8 or boundary + 8 > len(profile):
                continue
            before, after = profile[boundary - 8:boundary], profile[boundary:boundary + 8]
            if sign * (after.mean() - before.mean()) > 3:
                edges[key].append({"uv": [x + (w - 1) / 2, v], "box": [x, y, w, h]})
    return {"stripes": edges, "line_end": {k: v[0]["uv"] for k, v in edges.items() if len(v) == 1}}


def _observe(image, lens, reader):
    """Read a complete exposure without a source pose, expected ID or projected ROI."""
    if lens["camera_id"] == "down":
        tags = markers(image)
        return {"tag": {k: v.tolist() for k, v in tags.items()}, **_tape(image, tags)}
    return {**_boards(image, reader), **_post(image, lens["K"])}


def _match(row, observed):
    """Join identities only after blind detection. No nearest-projection fallback."""
    kind, label = row["kind"], row["landmark"]
    if kind in ("target", "tag"):
        corners = observed.get(kind, {}).get(int(row["object_id"]))
        return corners[_CORNERS.index(label)] if corners else None
    if kind == "line_end":
        return observed.get(kind, {}).get(label)
    if kind == "rack_end":
        return observed.get(kind)
    raise ValueError(f"未知点位类型 {kind}")


def _measured(row, observations):
    out = dict(row, method="slot_interpolation" if row["kind"] == "rack_end" else "direct")
    key = row["camera_id"], int(row["frame"])
    pair = []
    for mode, records in observations.items():
        record = records[key]
        point = _match(row, record["features"])
        out[f"{mode}_image"] = record["trace"].get("path")
        out[f"{mode}_missing"] = None if point else record["trace"].get("missing", "未检出唯一匹配")
        for label in ("half", "read", "tag"):
            applies = "tag" if label == "tag" else "target"
            out[f"{mode}_{label}_id"] = (int(row["object_id"]) in record["features"].get(label, {})
                                         if row["kind"] == applies else None)
        out[f"{mode}_u"], out[f"{mode}_v"] = point or (None, None)
        for ref in ("qt", "ue_model", "research"):
            expected = [float(row[f"{ref}_{axis}"]) for axis in "uv"]
            error = np.linalg.norm(np.subtract(point, expected)) if point else None
            out[f"{mode}_vs_{ref}_px"] = float(error) if point else None
        pair.append(point)
    out["ue_vs_egl_px"] = float(np.linalg.norm(np.subtract(*pair))) if all(pair) else None
    return out


def _summary(rows):
    paired = [r["ue_vs_egl_px"] for r in rows if r["ue_vs_egl_px"] is not None]
    result = {"expected": len(rows), "paired": len(paired), "ue_vs_egl_px": stats(paired)}
    for mode in ("ue", "egl"):
        missing = [r for r in rows if r[f"{mode}_missing"]]
        result[mode] = {"measured": len(rows) - len(missing), "missing": len(missing)}
        for label in ("half", "read", "tag"):
            field = f"{mode}_{label}_id"
            ids = [r[field] for r in rows if r["landmark"] == "TL" and r[field] is not None]
            if ids:
                result[mode][label + "_ids"] = {"expected": len(ids), "matched": sum(ids)}
        for ref in ("qt", "ue_model", "research"):
            field = f"{mode}_vs_{ref}_px"
            result[mode][f"vs_{ref}_px"] = stats(r[field] for r in rows)
    return result


def _source(plan, ue, egl, native):
    """Bind the fixed plan, native scene, EGL asset and both delivery ledgers."""
    def read(path):
        return json.loads(path.read_text(encoding="utf-8"))

    meta = read(plan / "plan.json")
    scene, bench = read(native), read(egl / "bench.json")
    for name, key in (("fixed.jsonl", "source"), ("fixed.bin", "payload"), ("points.csv", "points")):
        if sha256(plan / name) != meta[f"{key}_sha256"]:
            raise ValueError(f"固定姿态文件摘要不符 {name}")
    if any(scene[k] != meta[k] for k in ("layout_hash", "farm", "layout_id", "revision")):
        raise ValueError("UE 原生场景与 Qt 布局版本不一致")
    geometry = {}
    bind_geometry(geometry, scene)
    bind_geometry(geometry, meta)
    if (scene["pitch"], scene["first_lip"]) != (.5, .235):
        raise ValueError("立柱插值仅支持 500 mm 层距和 235 mm 首层架唇")
    if bench["hall_sha256"] != meta["native_glb_sha256"] or bench["payload_sha256"] != meta["payload_sha256"]:
        raise ValueError("EGL 几何或器官载荷摘要不一致")
    if (ue / "ue.rc").read_text(encoding="utf-8").strip() != "0":
        raise ValueError("UE 本轮进程未正常退出")
    with (plan / "points.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    folders = {"ue": ue, "egl": egl}
    cameras, states, records, run = capture_index(
        plan / "fixed.jsonl", folders, plan / "camera_rig.json", "all", meta["layout_hash"], meta["farm"], 0, None, 1,
        geometry=geometry,
    )
    if run["rig_hash"] != meta["rig_hash"] or run["rig_hash"] != CameraRig("04").rig_hash:
        raise ValueError("装配并非准备阶段使用的固定 04")
    if not all(item["ledger"] for item in run["archives"].values()):
        raise ValueError("固定姿态评分要求保留两份 delivery.jsonl")
    slots = {(name, frame) for name, times in states.items() for frame in times}
    if (len(rows) != meta["samples"] or {k: len(v) for k, v in states.items() if v} != meta["exposures"]
            or slots != {(r["camera_id"], int(r["frame"])) for r in rows}):
        raise ValueError("曝光或点位分母与计划不一致")
    native_id = {k: scene[k] for k in ("geometry_sha256", "hall_hash", "organ_hash")}
    native_id.update(scene_sha256=sha256(native))
    # Previous captures carry the external scene digest only in their handoff notes.
    snapshot = ue / "native.json"
    native_id["verified_capture"] = snapshot.is_file()
    if snapshot.is_file():
        captured = read(snapshot)
        for key in ("geometry_sha256", "hall_hash", "organ_hash", "scene_sha256"):
            if captured[key] != native_id[key]:
                raise ValueError(f"UE 采集使用了其他原生场景 {key}")
        native_id.update({k: captured[k] for k in ("mega", "observer", "static_sha256")})
    return meta, rows, cameras, states, records, {"run": run, "native": native_id}


def score(plan, ue, egl, native, output):
    """Read immutable camera originals and preserve every scheduled point as a row."""
    plan, ue, egl, native, output = map(Path, (plan, ue, egl, native, output))
    meta, rows, cameras, states, records, provenance = _source(plan, ue, egl, native)
    # One common alphabet for all frames, independent of station, side and aisle.
    inventory = sorted({int(row["object_id"]) for row in rows if row["kind"] == "target"})
    reader = PlateReader([{"id": n} for n in inventory])
    observations, counts = {}, {}
    for mode, archive in records.items():
        observations[mode] = {}
        counts[mode] = Counter({key: 0 for key in cameras})
        for name, scheduled in states.items():
            for frame, event in scheduled.items():
                key = name, frame
                image, trace = decode(archive.get(key), cameras[name], frame, None)
                features = {}
                if image is not None:
                    features = _observe(image, cameras[name], reader)
                    counts[mode][name] += 1
                observations[mode][key] = {"mode": mode, "camera_id": name, "frame": frame, "seq": event["seq"],
                                            "exposure_ns": event["exposure_ns"], "trace": trace, "features": features}
    measured = [_measured(r, observations) for r in rows]
    output.mkdir(parents=True, exist_ok=False)
    table, log = output / "audit.csv", output / "observations.jsonl"
    with table.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(measured[0]))
        writer.writeheader()
        writer.writerows(measured)
    with log.open("x", encoding="utf-8") as stream:
        for batch in observations.values():
            for record in batch.values():
                print(json.dumps(record, ensure_ascii=False, allow_nan=False), file=stream)
    summary = dict(plan=meta, decoded=counts, audit_sha256=sha256(table), observations_sha256=sha256(log), **provenance)
    for field in ("method", "kind"):
        summary[field] = {key: _summary([r for r in measured if r[field] == key])
                          for key in sorted({r[field] for r in measured})}
    write_json(output / "summary.json", summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    operations = parser.add_subparsers(dest="operation", required=True)
    build = operations.add_parser("prepare", help="从 Qt 同名点清单生成固定姿态与独立参考表")
    build.add_argument("qt", type=Path)
    build.add_argument("layout", type=Path)
    build.add_argument("output", type=Path)
    audit = operations.add_parser("score", help="从两组原片实测，直接读数和立柱插值分别统计")
    audit.add_argument("plan", type=Path, help="prepare 输出目录")
    for field in ("ue", "egl", "native", "output"):
        audit.add_argument("--" + field, type=Path, required=True)
    args = parser.parse_args()
    cv.setNumThreads(1)
    try:
        if args.operation == "prepare":
            result = prepare(args.qt, args.layout, args.output)
        else:
            summary = score(args.plan, args.ue, args.egl, args.native, args.output)
            result = {k: summary[k] for k in ("decoded", "method")}
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
