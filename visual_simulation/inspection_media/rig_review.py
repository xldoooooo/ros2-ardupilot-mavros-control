"""Reconcile multi-camera exposure logs, original JPEGs, videos and business receipts."""

import json
import math
from concurrent.futures import ThreadPoolExecutor
from itertools import pairwise
from pathlib import Path

import cv2

from .. import review_inputs
from ..camera_rig import ExposureClock, cameras
from ..recording import sha256
from ..replay import exposure_clock, exposure_time_matches, same_exposure
from .gimbal import PlateReader
from .handoff import direct_video, jpeg_receipt, photo_receipts_match, transient_jpeg, video_packet, video_totals
from .originals import check_record, verify_original
from .rig_video import frame_path
from .storage import (
    VideoEvidence,
    _decode_video,
    _verify_rejected_photo,
    _verify_rejected_video,
)


def _require(condition, reason):
    if not condition:
        raise ValueError(reason)


def _asset(root, filename, digest=None):
    """Resolve only inside the relocated record, ignoring original absolute paths."""
    path = (root / filename).resolve()
    _require(not Path(filename).is_absolute() and path.is_relative_to(root.resolve())
             and (digest is None or sha256(path) == digest),
             f"文件位置或摘要不符 {filename}")
    return path


def _frames(record, name, camera, path, summary, clock, selected, samples, session, indexed, originals, origin=None):
    """Read in source order. Keep one small FDM reference per shared exposure."""
    pts = []
    base = first = last = None
    total_bytes = h264_bytes = 0
    direct = summary.get("rig_video") == "nvenc" and camera["outputs"]["record"]
    _require(not direct or camera["outputs"]["codec"] == "h264", f"{name} 直通录像编码不符")
    for row in review_inputs.rows(path):
        seq, ns = row["seq"], row["exposure_ns"]
        if base is None:
            base, first = ns, seq
        if session is None:
            session = row["session_id"]
        source = frame_path(camera, seq)
        _require(row["camera_id"] == name and row["path"] == source
                 and row["session_id"] == session and row["rig_hash"] == summary["rig_hash"]
                 and all(row[k] == camera[k] for k in ("width", "height"))
                 and (last is None or seq > last) and ns == clock.time_ns(name, seq)
                 and "source_ns" in row and exposure_time_matches(row, origin)
                 and row["pts_ms"] == round((ns - base) / 1e6), f"{name} 曝光身份、时钟或尺寸异常 {seq}")
        mode = row.get("retention", "full")
        packet = video_packet(row, direct)
        _require(packet is not None, f"{name} 录像编码或 H.264 回执不符 {seq}")
        if direct:
            _require(pts or row["keyframe"], f"{name} 录像首帧不是关键帧")
            h264_bytes += row["h264_bytes"]
        if mode != "full":
            _require(mode == summary.get("rig_retention")
                     and transient_jpeg(mode, camera) and (direct or jpeg_receipt(row)),
                     f"{name} 不能省略原片")
        if indexed is not None:
            indexed[name, seq] = (mode, row["sha256"], row["jpeg_bytes"], row["frame"], exposure_clock(row), packet)
        image = selected.pop((name, seq), None)
        if image is not None and direct:
            _require(jpeg_receipt(image) and image["jpeg_bytes"] == row["jpeg_bytes"]
                     and video_packet(image, True) == packet, f"{name} 抓拍缺少同刻 JPEG 或录像回执不符 {seq}")
        if mode == "full" or image is not None:
            # Checkpoint originals must remain accessible in the local record.
            verify_original(record, row, None if image is not None else originals)
        stamp = row["sample_ns"]
        ref = {key: row[key] for key in ("sample_ns", "frame", "source_s", "t")}
        if "fdm_arrival_ns" in row:
            ref["fdm_arrival_ns"] = row["fdm_arrival_ns"]
        _require(samples.setdefault(stamp, ref) == ref, f"同刻动力学样本不一致 {name} {seq}")
        if image:
            _require(same_exposure(image, row) and image["T_world_camera"] == row["T_world_camera"]
                     and all(image.get(k) == row.get(k) for k in ("fdm_arrival_ns", "arrival_ns", "posted_ns"))
                     and ("visible" not in row or image.get("visible") == row["visible"]),
                     f"抓拍与录像曝光不符 {name} {seq}")
            image["pts_ms"] = row["pts_ms"]  # Join the verified lane-local PTS for this offline report.
        pts.append(row["pts_ms"])
        total_bytes += row["jpeg_bytes"]
        last = seq
    data = summary["per_camera"][name]
    _require(video_totals(data, direct, h264_bytes), f"{name} 直通录像编码或字节总数不符")
    if "jpeg_bytes" in data:
        _require(total_bytes == data["jpeg_bytes"], f"{name} JPEG 字节总数不符")
        if pts:
            _require((base, ns) == (data["first_exposure_ns"], data["last_exposure_ns"])
                     and (pts[0], pts[-1]) == (data["first_pts_ms"], data["last_pts_ms"]),
                     f"{name} 录像起止时刻不符")
    if not data["missing"]:
        _require((first, last) == (data["first_seq"], data["last_seq"])
                 and (not pts or last - first + 1 == len(pts)), f"{name} 曝光边界或连续性不符")
    return pts, session


def _check_exposures(record, indexed, session, rig_hash, active, *, legacy_events):
    """Match every recorded lens, including non-checkpoint side frames, with the capture log."""
    for row in review_inputs.rows(record / "exposures.jsonl"):
        key = row["camera_id"], row["seq"]
        if key not in indexed:
            continue  # Outside this recording window.
        expected = indexed[key]
        _require(expected is not None and row["status"] == "ok" and row["rig_hash"] == rig_hash
                 and row["session_id"] == session, f"曝光重复或会话不符 {key}")
        mode, digest, size, frame, clock, packet = expected
        camera = active[row["camera_id"]]
        # Early events logs omitted the byte count but retained the SHA and source clock.
        optional = legacy_events and "jpeg_bytes" not in row
        _require(row.get("retention", "full") == mode and video_packet(row, bool(packet)) == packet
                 and row["sha256"] == digest
                 and (optional or ((packet or jpeg_receipt(row)) and size == row["jpeg_bytes"]))
                 and row["frame"] == frame and exposure_clock(row) == clock
                 and row["path"] == frame_path(camera, row["seq"])
                 and all(row[k] == camera[k] for k in ("width", "height"))
                 and not (row.get("lost") or row.get("missed")),
                 f"曝光字节数、摘要或源帧不符 {key}")
        indexed[key] = None
    _require(not any(indexed.values()), "录像缺少对应曝光记录")


def tracks(record, root, manifest, summary, route, *, originals=None, video_evidence=None):
    """Verify the full rig before checking the one legacy projection of each event."""
    check_record(record, originals)
    _require(video_evidence is None or type(video_evidence) is VideoEvidence, "需要本批次实测的 VideoEvidence")
    # An independent acceptance run or a fault scenario must decode for itself.
    if video_evidence is None or summary["terminal"] != "08" or summary.get("scenario", "normal") != "normal":
        video_evidence = VideoEvidence()
    cfg = manifest["experiment"]
    direct_video(cfg, summary)
    retention = cfg.get("rig_retention", "full")
    _require(retention == summary.get("rig_retention", "full") and retention in ("full", "events", "checkpoints"),
             "录像与原片保留策略不符")
    legacy = not manifest.get("run_id")
    indexed = None if legacy and retention == "full" else {}
    active = cameras(cfg["camera_rig"], cfg.get("sensors", "all"))
    clock = ExposureClock(active)
    wanted = {name for name, c in active.items() if c["outputs"]["record"] or c["outputs"]["snapshot"]}
    scene = manifest["scene"]
    _require(summary["rig_hash"] == cfg["camera_rig"]["rig_hash"]
             and summary["plan_hash"] == route.get("plan_hash") == scene.get("inspection_plan", {}).get("plan_hash")
             and route.get("layout_hash") == scene.get("layout_hash") and wanted == summary["per_camera"].keys(),
             "录像与冻结装配、布局或航线不符")
    events = list(review_inputs.rows(root / "events.jsonl"))
    selected = {(n, i["seq"]): i for event in events for n, i in event["images"].items()}
    _require(len(selected) == sum(len(e["images"]) for e in events), "重复使用抓拍曝光")
    for (name, seq), image in selected.items():
        if not active[name]["outputs"]["snapshot"]:
            _require((root / image["original_path"]).resolve() == (record / frame_path(active[name], seq)).resolve(),
                     f"{name} 同刻索引路径不符")
    samples, inventories = {}, {}
    session = manifest.get("rig_pipeline", {}).get("session_id")
    origin = manifest.get("rig_capture", {}).get("origin_source_ns")
    with ThreadPoolExecutor(max_workers=len(wanted)) as pool:
        checks = {}
        for name in sorted(wanted):
            camera, data = active[name], summary["per_camera"][name]
            primary = name == summary["primary_camera"]
            scenario = summary.get("scenario")
            expected_failure = scenario in ("failed_video", "failed_photo")
            required = camera["required"] and (summary["terminal"] == "08" or expected_failure)
            if not required and not data.get("frames_path"):
                _require(data.get("error"), f"{name} 缺少故障原因")
                continue
            channel = Path("cameras") / camera["outputs"]["path"]
            directory = _asset(root, channel)
            entries = json.loads((directory / "inventory.json").read_text())
            inventories[name] = {item["id"]: item for item in entries}
            _require(len(inventories[name]) == len(entries), f"{name} 重复库存编号")
            if primary:
                _require(entries == json.loads((root / "inventory.json").read_text()), "主路库存不符")
                if expected_failure:
                    _require(summary["terminal"] == "0D" and summary["rejected_transfer_only"],
                             "媒体故障轮未保留唯一拒收原因")
                    if scenario == "failed_photo":
                        ordered = [p["pointNo"] for p in route["points"] if p["is_inspection"]]
                        _verify_rejected_photo(directory, summary, ordered[-1])
            for item in entries:
                meta = item["metadata"]
                _require(meta["camera_id"] == name and meta["mission_sequence"] == summary["ticket"]
                         and all(meta[k] == summary[k] for k in ("command_id", "rig_hash", "plan_hash")),
                         f"{name} 媒体被错误关联")
                filename = item["ftp_path"].lstrip("/")
                if item["kind"] == "video":
                    # The decoder hashes the same open file it reads. Both ledgers must name this camera's file.
                    path = _asset(directory / "public", filename)
                    expected_path = (root / channel / "public" / filename).absolute()
                    length = path.stat().st_size
                    _require(path == _asset(root, data["video_path"]) == expected_path
                             and item["processed_sha256"] == data["video_sha256"]
                             and item.get("processed_size", length) == data.get("video_bytes", length) == length
                             and data.get("codec", camera["outputs"]["codec"]) == camera["outputs"]["codec"]
                             and all(data.get(k, camera[k]) == camera[k] for k in ("width", "height", "fps")),
                             f"{name} 录像清单不符")
                else:
                    _asset(directory / "public", filename, item["processed_sha256"])
                    photo = _asset(directory / "internal", filename, item["sha256"])
                    decoded = cv2.imread(str(photo))
                    _require(decoded is not None and decoded.shape[1::-1] == (camera["width"], camera["height"])
                             and item["sha256"] == item["processed_sha256"], f"{name} 抓拍尺寸或摘要异常")
            index = _asset(root, data["frames_path"])
            _require(index == directory / "frames.jsonl", f"{name} 录像索引错路")
            pts, session = _frames(record, name, camera, index, summary, clock, selected, samples,
                                   session, indexed, originals, origin)
            _require(len(pts) == data["written"] == data["expected"] - data["missing"], f"{name} 帧数不符")
            if required:
                _require(data["expected"] == data["received"] == data["posted"] == len(pts) > 0
                         and not (data["duplicates"] or data["wrong_route"] or data.get("error")),
                         f"必需相机 {name} 缺失、重复或误路")
            videos = [r for r in entries if r["kind"] == "video"]
            size, codec = (camera["width"], camera["height"]), camera["outputs"]["codec"]
            if primary and scenario == "failed_video":
                _require(not videos and not data["video_path"], "录像拒收后仍发布成品")
                video = _verify_rejected_video(directory, summary, data)
                checks[name] = pool.submit(_decode_video, video, pts, size, codec, len(wanted))
            elif required and camera["outputs"]["record"]:
                _require(len(videos) == 1, f"{name} 没有唯一成品录像")
            if videos:
                checks[name] = pool.submit(video_evidence.decode, root / data["video_path"], pts, size, codec,
                                           len(wanted), digest=data["video_sha256"])
        for name, job in checks.items():
            decoded = summary["per_camera"][name]["decoded"]
            _require(type(decoded) is int and job.result() == decoded, f"{name} 解码数量不符")
    _require(not selected, "抓拍与相应通道逐帧索引无法匹配")
    if indexed:
        _check_exposures(record, indexed, session, summary["rig_hash"], active,
                         legacy_events=legacy and retention == "events")
    _require(summary["frames"] == summary["per_camera"][summary["primary_camera"]]["written"], "主录像帧数不符")
    _require(sum(c["missing"] for c in summary["per_camera"].values()) == summary["dropped"], "录像丢帧统计不符")
    return list(samples.values()), (active, inventories, events)


def receipts(root, summary, manifest, route, photos, terminal, captures, samples, evidence):
    """Rejoin the event, wire record, every side original and the downward index."""
    active, inventories, events = evidence
    primary = summary["primary_camera"]
    reader = PlateReader(manifest["scene"]["world"]["targets"])
    required = {name for name, c in active.items() if c["required"]
                and (c["outputs"]["snapshot"] or c["role"] == "navigation")}
    truth = {r["sample_ns"]: r["pose"] for r in samples}
    if summary["terminal"] == "08":
        _require(any(i["kind"] == "video" and i["ftp_path"] == terminal["videoPath"]
                     for i in inventories[primary].values()) and not summary["error"], "08 未指向核验后的主路录像")
        for name in required:
            if active[name]["outputs"]["snapshot"]:
                n = sum(item["kind"] == "image" for item in inventories[name].values())
                _require(summary["photos_by_camera"][name] == n == len(events), f"{name} 抓拍库存数量不符")
    deadlines = {a["sequence"]: b["arrival_ns"] for a, b in pairwise(captures)}
    reports = {report["pointNo"]: (time_ns, report) for time_ns, report in photos}
    points = [str(e["point_no"]) for e in events]
    abort = summary["terminal"] == "0D" and not summary.get("rejected_transfer_only")
    _require(len(reports) == len(photos) and photo_receipts_match(points, reports, abort=abort),
             "09 与实际拍摄事件不匹配")
    checklist = []
    for event in events:
        index, point = event["waypoint_index"], event["point_no"]
        received, report = reports.get(str(point), (None, None))
        expected = route["points"][index - 1]
        request, = (r for r in captures if r["sequence"] == event["sequence"])
        keys = ("mission_sequence", "source_id", "waypoint_index", "photo_no", "stamp_ns", "arrival_ns")
        targets = manifest["scene"]["waypoints"][index-1].get("target_ids", {})
        _require(all(request[k] == event[k] for k in keys) and event["target_ids"] == targets
                 and all(event[k] == summary[k] for k in ("command_id", "plan_hash", "rig_hash"))
                 and event["event_id"] == f"{summary['command_id']}:{request['sequence']}"
                 and event["photo_no"] == expected["photoNo"]
                 and point == expected["pointNo"] and required <= event["images"].keys(),
                 f"抓拍复核缺少航点、事件或相机 {point}")
        target_ids = targets or {primary: point}
        read_from_pixels, raw = {}, set()
        key = event["images"][primary]
        for name, image in event["images"].items():
            fdm = image.get("fdm_arrival_ns", image["sample_ns"])
            _require(request["arrival_ns"] <= min(fdm, image["sample_ns"])
                     and image["sample_ns"] < deadlines.get(request["sequence"], math.inf)
                     and image["exposure_ns"] == event["exposure_ns"]
                     and all(image[k] == key[k] for k in ("sample_ns", "frame", "session_id")),
                     f"{name} 抓拍时刻异常 {point}")
            if active[name]["outputs"]["snapshot"]:
                item = inventories[name][image["media_id"]]
                path = _asset(root, image["original_path"], image["sha256"])
                meta = item["metadata"]
                directory = root / "cameras" / active[name]["outputs"]["path"]
                _require(all(meta[k] == event[k] for k in (*keys, "event_id", "sequence", "point_no"))
                         and all(meta["exposure"][k] == image[k] for k in ("seq", "frame", "t", "exposure_ns"))
                         and path == (directory / "internal" / item["ftp_path"].lstrip("/")).resolve()
                         and item["sha256"] == image["sha256"] and path not in raw,
                         f"{name} 原片关联异常 {point}")
                raw.add(path)
                if name in target_ids:
                    # Score actual ink independently of the renderer's depth visibility.
                    read_from_pixels[name] = target_ids[name] in reader.detect(path.read_bytes())
                if name == primary and report is not None:
                    _require(report["pointPic"] == item["ftp_path"]
                             and received >= summary["timings"]["photos"][item["id"]]["ready_ns"],
                             f"09 早于成品或照片路径不符 {point}")
        visible = {name: str(target) in event["images"][name].get("visible", {})
                   for name, target in target_ids.items()}
        position = truth[key["sample_ns"]][:3]
        checklist.append({"point": str(point), "photo": event["photo_no"], "frame": key["frame"],
                          "request_to_sample_ms": (key["sample_ns"] - request["arrival_ns"]) / 1e6,
                          "arrival_to_offer_ms": {n: (r["posted_ns"] - r["arrival_ns"]) / 1e6
                                                  for n, r in event["images"].items() if "posted_ns" in r},
                          "pts_ms": {n: r["pts_ms"] for n, r in event["images"].items()},
                          "request_to_09_ms": (received - request["arrival_ns"]) / 1e6 if received else None,
                          "error_m": math.dist(position, [expected[k] for k in "xyz"]),
                          "visible": all(visible.values()), "cameras": visible, "read_from_pixels": read_from_pixels})
    return checklist
