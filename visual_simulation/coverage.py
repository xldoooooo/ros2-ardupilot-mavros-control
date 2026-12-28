"""Offline coverage of one frozen dual-sided inspection and its original photographs.

Trajectory, true exposure pose and target identity are read-only scoring inputs.
Control timing, camera cadence and end-to-end business checks remain independent.
"""

from __future__ import annotations

import argparse
import json
import math
from array import array
from collections import Counter, defaultdict
from contextlib import nullcontext
from itertools import pairwise
from pathlib import Path

import cv2
import numpy as np

from .aisle_passes import samples, trajectory
from .camera_rig import ExposureClock
from .inspection_media.handoff import direct_video, video_packet
from .inspection_plan import (
    SIDE_CAMERAS,
    _rig,
    in_frame,
    pixels,
    plate_corners,
    preflight,
)
from .line.sections import LineEvidence
from .recording import sha256, write_json
from .replay import acquisition_identity, recorded_metrics, recording_inputs
from .review_inputs import indexed, review_streams
from .visibility import Sightlines

REQUIRED = ("down", *SIDE_CAMERAS)  # One common source exposure per inspection stop.
IDENTITY = (
    "camera_id",
    "seq",
    "t",
    "frame",
    "exposure_ns",
    "sample_ns",
    "source_s",
    "rig_hash",
    "width",
    "height",
    "session_id",
    "path",
    "sha256",
    "T_world_camera",
)


def _valid_pose(row):
    """Reject bad homogeneous coordinates and reflections, which would swap the two faces."""
    try:
        mat = np.asarray(row.get("T_world_camera"), float)
    except (ValueError, TypeError):
        return False
    if mat.shape != (4, 4) or not np.isfinite(mat).all() or not np.array_equal(mat[3], (0, 0, 0, 1)):
        return False
    rot = mat[:3, :3]
    return np.max(abs(rot.T @ rot - np.eye(3))) < 1e-6 and np.linalg.det(rot) > 0


def _exposures(scene, rig, rows, photos, times, refs, session, emit, line_stamps, direct=False):
    """Stream the verified side frames and retain only the few identities used for stills."""
    sight = Sightlines(scene, rig.cameras)
    clock = ExposureClock(rig.cameras)
    requested = {(name, im.get("seq")) for p in photos for name, im in p.get("images", {}).items()}
    selected, batches = {}, defaultdict(list)
    stats = {
        name: {
            "valid": 0,
            "invalid": 0,
            "repeated": 0,
            "missing": 0,
            "first_seq": None,
            "last_seq": None,
            "first_error": None,
        }
        for name in REQUIRED
    }
    for row in rows:
        name, seq = row["camera_id"], row["seq"]
        if name not in stats:
            continue
        counter, camera = stats[name], rig.cameras[name]
        last = counter["last_seq"]
        problem = None
        if last is not None and seq <= last:
            problem = "重复或倒序曝光"
            counter["repeated"] += 1
        else:
            if last is None:
                counter["first_seq"] = seq
            else:
                counter["missing"] += seq - last - 1
            counter["last_seq"] = seq
        if session is None:
            session = row.get("session_id")
        if not problem:
            i = times.searchsorted(row["t"])
            if not session or row.get("session_id") != session or row.get("rig_hash") != rig.rig_hash:
                problem = "会话或装配版本不匹配"
            elif not all(row.get(k) == camera[k] for k in ("width", "height")):
                problem = "原片尺寸不符"
            elif (
                seq < 0
                or row["exposure_ns"] != clock.time_ns(name, seq)
                or row.get("lost")
                or row.get("missed")
                or video_packet(row, direct) is None
                or (not direct and not row.get("sha256"))
            ):
                problem = "曝光时钟、交付或摘要异常"
            elif i == len(times) or times[i] != row["t"]:
                problem = "曝光未绑定原始动力学样本"
            elif refs is not None and tuple(refs[i]) != (
                row["frame"],
                row["sample_ns"],
                round(row["source_s"] * 1e9),
            ):
                problem = "曝光帧号或源时钟与真值不符"
            elif not _valid_pose(row):
                problem = "光学位姿无效"
        if problem:
            counter["invalid"] += 1
            counter["first_error"] = counter["first_error"] or {"seq": seq, "reason": problem}
            if emit and name in SIDE_CAMERAS:
                sight.add(batches[name], emit)
                batches[name].clear()
                emit(
                    {
                        "camera_id": name,
                        "seq": seq,
                        "t": row["t"],
                        "frame": row["frame"],
                        "exposure_ns": row["exposure_ns"],
                        "segments": [],
                        "outside_segments": [],
                        "error": problem,
                    }
                )
            continue
        counter["valid"] += 1
        if (name, seq) in requested:
            selected[name, seq] = row
        if name == "down" and row.get("stamp_ns") in line_stamps:
            line_stamps[row["stamp_ns"]] = {"source_t": row["t"], "down_seq": seq, "frame": row["frame"]}
        if name in SIDE_CAMERAS:
            batch = batches[name]
            batch.append(row)
            if len(batch) == 512:  # Bound memory independently of the length of the sortie.
                sight.add(batch, emit)
                batch.clear()
    for batch in batches.values():
        sight.add(batch, emit)
    return sight.results(), selected, stats


def _target(camera, frame, image, target, lane):
    """Require the correct front face, all four print corners and independent visibility evidence."""
    ident, normal = target["id"], target["normal_y"]
    matrix = np.asarray(frame["T_world_camera"])
    eye = matrix[:3, 3]
    xy = pixels(camera, matrix, plate_corners(target))
    visible = frame.get("visible", image.get("visible", {}))
    witness = visible.get(str(ident), visible.get(ident)) if isinstance(visible, dict) else None
    if not (
        isinstance(witness, (list, tuple))
        and len(witness) == 2
        and all(isinstance(v, (int, float)) and math.isfinite(v) for v in witness)
    ):
        witness = None
    detail = {
        "target_id": ident,
        "cell_id": target["cell_id"],
        "face": target["face"],
        "level": target["level"],
        "visible_method": frame.get("visible_method", image.get("visible_method")),
        "witness_px": witness,
        "corners_px": xy.tolist() if np.isfinite(xy).all() else None,
    }
    wrong = (
        abs(eye[1] - lane["center_y_m"]) >= lane["width_m"] / 2
        or not lane["start_x_m"] <= eye[0] <= lane["end_x_m"]
    )
    if wrong:
        reason = "曝光不在计划廊内"
    elif (eye[1] - target["center"][1]) * normal <= 0 or matrix[1, 2] * normal >= 0:
        reason = "镜头朝向错误架面"
    elif not in_frame(camera, xy):
        reason = "标牌角点不全"
    elif witness is None or cv2.pointPolygonTest(np.float32(xy), tuple(map(float, witness)), False) < 0:
        reason = "未在投影区域内看到对应编号"
    else:
        reason = None
    return detail, bool(wrong), reason


def _checkpoints(plan, rig, photos, selected, data, verify):
    """Count a paired stop once. Keep single-camera failures and the complete denominator."""
    lanes = {a["aisle_id"]: a for a in plan["aisles"]}
    targets = {target["id"]: target for target in plan["targets"]}
    grouped = defaultdict(list)
    for event in photos:
        grouped[event.get("waypoint_index")].append(event)
    ids = Counter(e.get("event_id") for e in photos)
    exposures = Counter((n, im.get("seq")) for e in photos for n, im in e.get("images", {}).items())
    originals = Counter(
        im.get("sha256") for e in photos for n, im in e.get("images", {}).items() if n in SIDE_CAMERAS
    )
    times = data[:, 0]
    entries, wrong, valid_originals = [], 0, 0
    duplicates = sum(len(events) - 1 for events in grouped.values())
    for row in plan["checkpoints"]:
        index = row["index"]
        item = dict(row, valid=False, t=None, images={}, errors=[])
        entries.append(item)
        events = grouped.pop(index, [])
        if len(events) != 1:
            item["errors"].append(f"应有一次抓拍，实收 {len(events)} 次")
            continue
        (event,) = events
        item.update(
            event_id=event.get("event_id"),
            command_id=event.get("command_id"),
            exposure_ns=event.get("exposure_ns"),
            arrival_ns=event.get("arrival_ns"),
        )
        if not item["event_id"] or ids[item["event_id"]] != 1:
            duplicates += 1
            item["errors"].append("抓拍事件身份缺失或重复")
        if (
            event.get("point_no") != index
            or event.get("photo_no") != row["photo_no"]
            or event.get("target_ids") != row["target_ids"]
            or event.get("plan_hash") != plan["plan_hash"]
            or event.get("rig_hash") != rig.rig_hash
        ):
            item["errors"].append("检查点、拍摄清单或版本不匹配")
        invalid_event = bool(item["errors"])
        same_frame, wrong_lane = None, False
        for name in REQUIRED:
            image = event.get("images", {}).get(name, {})
            key = name, image.get("seq")
            frame = selected.get(key)
            info = {
                k: image.get(k) for k in ("camera_id", "seq", "frame", "sample_ns", "original_path", "sha256")
            }
            item["images"][name] = info
            if not frame or any(k not in image or image[k] != frame.get(k) for k in IDENTITY):
                reason = "原片与录像曝光索引不符"
            elif exposures[key] != 1 or (name in SIDE_CAMERAS and originals[image["sha256"]] != 1):
                reason = "重复使用曝光或同一原片"
                duplicates += 1
            elif (
                frame["exposure_ns"] != item["exposure_ns"]
                or item["arrival_ns"] is None
                or frame["sample_ns"] < item["arrival_ns"]
                or same_frame is not None
                and frame["frame"] != same_frame
            ):
                reason = "抓拍早于到点或三路未同步"
            else:
                item["t"], same_frame = frame["t"], frame["frame"]
                reason = verify(image) if verify else None
                if name in SIDE_CAMERAS and not reason:
                    detail, off_route, reason = _target(
                        rig.cameras[name], frame, image, targets[row["target_ids"][name]], lanes[row["aisle_id"]]
                    )
                    info.update(detail)
                    wrong_lane |= off_route
            info["valid"] = not reason and not invalid_event
            if reason:
                item["errors"].append(f"{name} {reason}")
            if name in SIDE_CAMERAS and info["valid"]:
                valid_originals += 1
        if item["t"] is not None:
            # Use the actual common FDM sample. Do not snap to the nearest waypoint.
            actual = data[times.searchsorted(item["t"]), 1:]
            delta = actual[:3] - [row[k] for k in "xyz"]
            item.update(
                truth_pose=actual.tolist(),
                error_enu_m=delta.tolist(),
                error_m=float(np.linalg.norm(delta)),
                left_of_travel_m=float(delta[1]) * row["direction"],
                heading_error_deg=math.remainder(math.degrees(actual[5]) - row["yaw_deg"], 360),
            )
        wrong += int(wrong_lane)
        item["valid"] = not item["errors"]
    errors = [f"{e['photo_no']} {reason}" for e in entries for reason in e["errors"]]
    if grouped:
        errors.append(f"收到计划外抓拍，航点 {list(grouped)}")
    valid = [entry for entry in entries if entry["valid"]]
    if any(a["t"] >= b["t"] for a, b in pairwise(valid)):
        errors.append("检查点曝光时间与冻结顺序不符")
    return {
        "checkpoints": entries,
        "wrong_aisle": wrong,
        "duplicates": duplicates,
        "valid_checkpoints": len(valid),
        "valid_originals": valid_originals,
        "originals_expected": len(plan["targets"]),
    }, errors


def evaluate_coverage(
    scene,
    drive,
    exposures=(),
    photos=(),
    line=(),
    *,
    rig=None,
    emit=None,
    refs=None,
    session=None,
    verify=None,
    revisions=None,
    line_evidence=None,
    direct=False,
):
    """Score the supplied physical evidence. Only review_record also checks files and terminal status."""
    plan = scene["inspection_plan"]
    data, rig, photos = samples(drive), _rig(rig), list(photos)
    line = [r for r in line if r["event"] == "observed"]
    stamps = dict.fromkeys(r["frame_ns"] for r in line) if refs is not None else {}
    if line_evidence is not None:
        stamps.update(dict.fromkeys(r[1] for r in line_evidence.images))
    cells, selected, stats = _exposures(
        scene, rig, exposures, photos, data[:, 0].copy(), refs, session, emit, stamps, direct
    )
    checks, errors = _checkpoints(plan, rig, photos, selected, data, verify)
    adopted = _join_line(plan, line, stamps.copy(), revisions, errors) if refs is not None else line
    result = trajectory(scene, data, checks["checkpoints"], adopted)
    if line_evidence is not None:
        # A geometric pass or a transfer recovery is not proof of following every inspection leg.
        result["line_audit"] = line_evidence.score(plan, result["aisles"], stamps, adopted, revisions or {})
    errors.extend(result["errors"])
    for name, stat in stats.items():
        if stat["invalid"] or stat["missing"] or not stat["valid"]:
            errors.append(f"{name} 有无效或缺失曝光")
        checks["duplicates"] += stat["repeated"]
    errors.extend(f"{cell['cell_id']} 架面覆盖有缺口" for cell in cells if not cell["complete"])
    result.update(
        checks,
        passed=not errors,
        errors=errors,
        cells=cells,
        cells_complete=sum(c["complete"] for c in cells),
        plan_hash=plan["plan_hash"],
        layout_hash=scene["layout_hash"],
        rig_hash=rig.rig_hash,
        exposures=stats,
        line_observed=len(line),
        line_matched=len(adopted),
        scope="trajectory_and_exposures",
        visibility_model="horizontal_label_line_with_scene_box_occlusion",
        visibility_scope="in_aisle_exposure_pose",
        outside_aisle_credited=False,
    )
    return result


def _join_line(plan, line, stamps, revisions, errors):
    """Match an adopted observation to its own decoded down exposure and active correction."""
    verified = []
    legs = {p["index"]: p for p in plan["waypoints"]}
    for row in line:
        source = stamps.pop(row["frame_ns"], None)
        goal = legs.get(row["segment"])
        # Same freshness aperture as line.audit. A reset, duplicate or prior
        # aisle's late packet cannot establish recovery in the new aisle.
        if not source or not goal or row["stamp_ns"] != row["frame_ns"] or not 0 <= row["age_s"] <= 0.120:
            continue
        if (
            revisions is not None
            and goal["kind"] in ("checkpoint", "exit", "return_pass")
            and revisions.get(goal["aisle_id"]) != (row["session"], row["revision"])
        ):
            continue
        verified.append(dict(row, **source))
    if len(verified) != len(line):
        errors.append(f"有 {len(line) - len(verified)} 次采用无法对应下视曝光、有效时间或本廊修正")
    return verified


def _timeline(root):
    """Compact the original truth stream once, even for a resident multi-round session."""
    poses, refs, adopted = array("d"), array("q"), []
    evidence = LineEvidence()
    for row in review_streams(root, {"truth", "line", "line_image", "events"}):
        if row["stream"] == "truth":
            poses.extend((row["t"], *row["pose"]))
            refs.extend((row["seq"], row["stamp_ns"], round(row["source_s"] * 1e9)))
            continue
        evidence.add(row)
        if row["stream"] == "line" and row["event"] == "observed":
            adopted.append(
                {
                    k: row[k]
                    for k in (
                        "t",
                        "task",
                        "segment",
                        "event",
                        "frame_ns",
                        "stamp_ns",
                        "age_s",
                        "error_m",
                        "heading_rad",
                        "session",
                        "revision",
                    )
                }
            )
    return np.frombuffer(poses, np.float64).reshape(-1, 7), np.frombuffer(refs, np.int64).reshape(-1, 3), adopted, evidence


def _child(root, base, relative):
    path = (base / relative).resolve()
    if Path(relative).is_absolute() or not path.is_relative_to(root):
        raise ValueError(f"证据路径越出记录目录 {relative}")
    return path


def _verify_original(root, media, image):
    """Verify archived event JPEGs. The independent media check also decodes the entire movie."""
    try:
        file = _child(root, media, image["original_path"])
        if sha256(file) != image["sha256"]:
            return "原片摘要不匹配"
        frame = cv2.imdecode(np.fromfile(file, np.uint8), cv2.IMREAD_GRAYSCALE)
        if frame is None or frame.shape != (image["height"], image["width"]):
            return "原片无法解码或尺寸不符"
    except (KeyError, OSError, ValueError, cv2.error) as exc:
        return f"无法读取抓拍原片 {exc}"
    return None


def _stream(path, errors, expected=None):
    """A partial file leaves evidence gaps. Never fill them from an adjacent channel."""
    bad, first = 0, None
    try:
        cached = indexed(path)
        with path.open(encoding="utf-8") if cached is None else nullcontext(cached) as stream:
            for i, line in enumerate(stream, 1):
                try:
                    row = json.loads(line) if cached is None else line[1]
                    if not isinstance(row, dict):
                        raise TypeError("缺少对象")
                    if expected is not None:
                        if row.get("camera_id") != expected:
                            raise ValueError(f"错路，期望 {expected}")
                        if not all(
                            type(row.get(k)) is int for k in ("frame", "seq", "exposure_ns", "sample_ns")
                        ):
                            raise ValueError("缺少整数帧号、序号或时间戳")
                        if not all(math.isfinite(row.get(k)) for k in ("t", "source_s")):
                            raise ValueError("源时间无效")
                    elif not isinstance(row.get("images"), dict) or not all(
                        isinstance(im, dict) for im in row["images"].values()
                    ):
                        raise ValueError("缺少抓拍图像索引")
                except (ValueError, TypeError) as exc:
                    first = first or f"第 {i} 行 {exc}"
                    bad += 1
                    continue
                yield row
    except (OSError, ValueError) as exc:
        errors.append(f"无法完整读取 {path.name} {exc}")
    if bad:
        errors.append(f"{path.name} 有 {bad} 条损坏记录，首条在{first}")


def _calibrations(plan, jobs, errors):
    """Join the existing service and fusion audit to the planned FIRST/NEXT windows."""
    results = []
    if len(jobs) != len(plan["calibrations"]):
        errors.append("实际校准作业数不符合冻结计划")
    for i, expected in enumerate(plan["calibrations"]):
        job = jobs[i] if i < len(jobs) else {}
        times = job.get("times", {})
        ok = (
            job.get("tag_id") == expected["tag_id"]
            and job.get("operation") == expected["mode"]
            and job.get("window") == expected["window"]
            and expected["tag_id"] in job.get("seen", [])
            and job.get("accepted", 0) > 0
            and job.get("camera_released")
            and job.get("identity_matched")
            and job.get("final_valid")
            and times.get("fused") is not None
        )
        results.append(
            dict(
                expected,
                job=job.get("job"),
                actual_window=job.get("window"),
                times=times,
                actual_tag=job.get("tag_id"),
                actual_mode=job.get("operation"),
                valid=bool(ok),
            )
        )
        if not ok:
            errors.append(f"{expected['aisle_id']} Tag {expected['tag_id']} 采样、窗口、释放或融合不符")
    return results


def _round(root, manifest, metrics, summary, timeline, ledger):
    """Score only this mission's frames, control decisions, service jobs and original ticket."""
    scene = manifest["scene"]
    media = _child(root, root, summary.get("directory", "media"))
    errors = []
    plan = scene["inspection_plan"]
    start, end = summary.get("start_t", 0.0), summary.get("end_t", np.inf)
    data, refs, line, evidence = timeline
    lo, hi = data[:, 0].searchsorted(start), data[:, 0].searchsorted(end, side="right")
    tracks = summary.get("per_camera", {})
    events = list(_stream(media / "events.jsonl", errors))
    jobs = [
        j
        for j in metrics.get("jobs", [])
        if j["times"].get("start") is not None and start <= j["times"]["start"] <= end
    ]
    calibrations = _calibrations(plan, jobs, errors)
    revisions = {
        expected["aisle_id"]: (actual.get("session"), actual.get("revision"))
        for expected, actual in zip(calibrations, jobs)
    }

    def frames():
        for name in REQUIRED:
            path = tracks.get(name, {}).get("frames_path")
            if path:
                yield from _stream(_child(root, media, path), errors, name)
            else:
                errors.append(f"{name} 缺少录像曝光索引")

    def emit(row):
        stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")

    with ledger.open("w", encoding="utf-8") if ledger else nullcontext() as stream:
        result = evaluate_coverage(
            scene,
            data[lo:hi],
            frames(),
            events,
            (r for r in line if start <= r["t"] <= end),
            rig=manifest["experiment"]["camera_rig"],
            direct=direct_video(manifest["experiment"], summary),
            refs=refs[lo:hi],
            session=manifest.get("rig_pipeline", {}).get("session_id"),
            revisions=revisions,
            line_evidence=evidence.during(start, end, summary.get("ticket"))
            if manifest["experiment"].get("strategy") == "line" else None,
            emit=emit if stream else None,
            verify=lambda im: _verify_original(root, media, im),
        )
    for name in REQUIRED:
        track = tracks.get(name, {})
        n = result["exposures"][name]["valid"]
        if (
            not n
            or any(track.get(k) != n for k in ("expected", "written", "decoded"))
            or any(track.get(k) for k in ("wrong_route", "duplicates", "missing", "error"))
        ):
            errors.append(f"{name} 期望、曝光、写入和解码数量不符或有错路")
    command, ticket = summary.get("command_id"), summary.get("ticket")
    if (
        not command
        or not ticket
        or any(ev.get("command_id") != command or ev.get("mission_sequence") != ticket for ev in events)
    ):
        errors.append("抓拍与本轮业务标识或机载票据不符")
    if summary.get("terminal") != "08" or not summary.get("landed") or not metrics.get("landed"):
        errors.append("未同时确认 08 终态和停桨落地")
    if any(summary.get(k) != result[k] for k in ("plan_hash", "rig_hash")):
        errors.append("媒体装配或计划摘要与任务不一致")
    by_lane = {job["aisle_id"]: job for job in calibrations}
    for link in result["transitions"]:
        job = by_lane[link["to_aisle"]]
        fused = job["times"].get("fused")
        link.update(calibration_index=job["index"], calibration_t=fused)
        if link["complete"] and not (job["valid"] and link["start_t"] <= fused <= link["end_t"]):
            link["complete"] = False
            link["errors"].append("转廊期间未完成目标入口的指定校准")
            errors.append(f"{link['id']} {link['errors'][-1]}")
            result["valid_transitions"] -= 1
    result["errors"].extend(errors)
    result.update(
        round=summary.get("round", 1),
        command_id=command,
        ticket=ticket,
        scope="recorded_sitl",
        start_t=start,
        end_t=end if np.isfinite(end) else None,
        terminal=summary.get("terminal"),
        landed=summary.get("landed", False),
        calibrations=calibrations,
        passed=not result["errors"],
        visibility_path=ledger.name if ledger else None,
    )
    return result


def review_record(path, *, output_dir=None):
    """Read a complete record. Write visibility ledgers only to an explicitly selected directory."""
    from .factory import checked_asset, signature
    from .factory.multihall import CACHE

    root = Path(path).resolve()
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    scene = manifest["scene"]
    if manifest["mode"] != "sitl" or "inspection_plan" not in scene:
        raise ValueError("需要有冻结巡检计划的 SITL 记录")
    identity, rig = recording_inputs(root, manifest)
    if rig is None or "mesh_version" not in identity:
        raise ValueError("缺少冻结巡检装配或场地版本")
    manifest["experiment"]["camera_rig"] = rig
    metrics = recorded_metrics(root, manifest)
    # An archived absolute path names the SHA entry only. On a relocated
    # checkout, resolve the correct frozen model in the local content cache.
    world = scene["world"]
    archived = Path(world["asset"])
    world["asset"] = str(CACHE / signature(world, "hall") / "hall.glb")
    # Validate v1 with an explicit revision, retaining the original crop for the GLB signature.
    crop = dict(world["crop"], mesh_version=identity["mesh_version"])
    check = preflight(dict(scene, world=dict(world, crop=crop)), rig)
    if any(
        manifest.get("plan_preflight", {}).get(k) != check[k] for k in ("layout_hash", "plan_hash", "rig_hash")
    ):
        raise ValueError("飞前冻结的布局、计划或装配无法对应当前记录")
    models = {}
    for role in ("hall", "aircraft"):
        digest = sha256(checked_asset(world, role))
        if digest != manifest["assets"].get(str(archived.with_name(f"{role}.glb"))):
            raise ValueError(f"{role}.glb 与录制时的原生资产摘要不符")
        models[role] = digest
    timeline = _timeline(root)
    resident = bool(manifest.get("inspections"))
    summaries = manifest.get("inspections") or [manifest.get("inspection", {})]
    # Original counts describe inspected targets, not the continuous image stream.
    mode = manifest["experiment"].get("rig_retention", "full")
    # Keep the legacy flag for consumers that require full originals.
    scope = {**acquisition_identity(manifest), "rig_retention": mode, "stress_only": mode != "full"}
    if output_dir:
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
    results = []
    for i, summary in enumerate(summaries, 1):
        filename = f"visibility-round-{i:02}.jsonl" if resident else "visibility.jsonl"
        result = _round(
            root, manifest, metrics, summary, timeline, output_dir / filename if output_dir else None
        )
        result.update(mesh_version=identity["mesh_version"], models_sha256=models, **scope)
        if manifest.get("status") != "complete":
            result["errors"].append("记录未正常完成")
            result["passed"] = False
        results.append(result)
    if not resident:
        return results[0]
    errors = []
    if len({r["command_id"] for r in results}) != len(results):
        errors.append("连续任务重复使用 command_id")
    for first, second in pairwise(results):
        if (second["ticket"] or 0) <= (first["ticket"] or 0):
            errors.append("连续任务票据未递增")
        if first["end_t"] is None or first["end_t"] > second["start_t"]:
            errors.append("连续任务时间重叠或上一轮未结束")
        for name in REQUIRED:
            tail = first["exposures"][name]["last_seq"]
            head = second["exposures"][name]["first_seq"]
            if tail is None or head is None or tail >= head:
                errors.append(f"连续任务 {name} 曝光序号重叠或缺失")
    return dict(
        rounds=results,
        errors=errors,
        passed=not errors and all(r["passed"] for r in results),
        **scope,
        **{k: check[k] for k in ("layout_hash", "plan_hash", "rig_hash")},
    )


def main():
    """Recheck a relocated recording, optionally keeping the per-frame evidence beside the result."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--record", required=True, type=Path)
    parser.add_argument("--output", type=Path, help="写入 coverage.json 和同目录下的逐帧架面区间")
    args = parser.parse_args()
    try:
        result = review_record(args.record, output_dir=args.output.parent if args.output else None)
        if args.output:
            write_json(args.output, result)
        else:
            print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        if not result["passed"]:
            raise SystemExit(1)
    except (OSError, KeyError, ValueError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
