"""Offline recheck of SITL evidence, media ownership, hashes and decoded video timing."""

import argparse
import json
import math
from contextlib import nullcontext
from pathlib import Path

import av
import cv2
import numpy as np

from ground_station_core.upstream.mapping import parse_command

from ..recording import sha256
from ..replay import recording_inputs
from ..review_inputs import current, record_path, review_streams, shared_record
from .gimbal import FPS, HEIGHT, WIDTH
from .originals import add_source_options, source_proof
from .volume_io import local_proof
from .rounds import REJECTED, aggregate
from .storage import _verify_rejected_photo, _verify_rejected_video


def _effective_hz(required):
    """A missing required measurement leaves the combined rate unknown."""
    rates = [row.get("effective_hz") for row in required]
    if any(type(hz) not in (float, int) or not math.isfinite(hz) or hz <= 0 for hz in rates):
        return None
    return min(rates, default=None)


class MissedTarget(ValueError):
    """Protocol and files checked out, but the camera missed a required target."""

    def __init__(self, result, missed):
        super().__init__(f"目标中心未入镜 {missed}，保留原业务终态")
        self.result = result


def _visible(result, identity=None):
    """Test visibility only after checking all rounds and decoding all media."""
    if identity:
        result["recording"] = identity
    missed = [(r["directory"], p["point"]) for r in result.get("inspections", [result])
              for p in r["photos"] if not p["visible"]]
    if missed:
        raise MissedTarget(result, missed)
    return result


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _wire(root, route, summary):
    """Verify actual peer observations. Command acknowledgements are not outcomes."""
    terminal = json.loads((root / "terminal.json").read_text())
    messages = [json.loads(line) for line in (root / "wire.jsonl").read_text().splitlines()]
    commands = [r["frame"]["data"] for r in messages if r["receiver"] == "station"]
    _require([c["commandNo"] for c in commands] == ["02", "03"], "02/03 顺序或数量异常")
    client = summary["endpoint"]["client"]
    _require(commands[0] == route["payload"] and commands[1]["id"] == summary["command_id"],
             "收发命令与执行快照不匹配")
    _require(all(parse_command(c, client).flight_type == 1 for c in commands), "命令类型异常")
    reports, photos, seen = [], [], set()
    for item in messages:
        if item["receiver"] != "peer" or item["frame"]["type"] != "PUBLISH":
            continue
        data = item["frame"]["data"]
        if data.get("uavStatus") in {"07", "08", "09", "0D"}:
            # A transport retry carries the *identical* payload, including its
            # original timestamp. Distinct business events must not be merged.
            key = json.dumps(data, sort_keys=True)
            if key in seen:
                continue
            seen.add(key)
        reports.append(data)
        if data.get("uavStatus") == "09":
            photos.append((item["arrival_ns"], data["data"]))
    _require([r["commandNo"] for r in reports if "commandNo" in r] == ["02", "03"],
             "缺少 02/03 接收确认或重复执行")
    for row in reports:
        code = row.get("uavStatus", row.get("commandNo"))
        expected_id = commands[0 if code == "02" else 1]["id"]
        _require(row["id"] == expected_id and row["clientNo"] == client and row["type"] == 1,
                 f"非本轮回执 {code}")
    statuses = [r["uavStatus"] for r in reports if "uavStatus" in r]
    endings = [r for r in reports if r.get("uavStatus") in ("08", "0D")]
    _require(terminal["delivered"] and endings and all(r == terminal["payload"] for r in endings)
             and terminal["payload"]["uavStatus"] == summary["terminal"], "业务终态互斥或送达检查失败")
    _require([p["pointNo"] for _, p in photos] == summary["point_nos"]
             and len(photos) == summary["photos"], "09 收包记录与汇总不一致")
    scenario = summary.get("scenario")
    if scenario == "reconnect":
        subscriptions = [i for i, r in enumerate(messages) if r["frame"]["type"] == "SUBSCRIBE"]
        _require(len(subscriptions) == 2
                 and all(r["frame"].get("data") in endings for r in messages[subscriptions[-1]+1:])
                 and subscriptions[-1] < len(messages)-1
                 and statuses[-2:] == ["07", "08"], "未观察到 07 后断线重连补发 08")
    if scenario == "late_photo":
        _require(statuses[-2:] == ["08", "09"], "缺少 08 后迟到照片")
    if "video_ready_ns" in summary.get("timings", {}) and summary["terminal"] == "08":
        received = min(m["arrival_ns"] for m in messages if m["frame"].get("data") in endings)
        _require(received >= summary["timings"]["video_ready_ns"], "08 早于录像核验完成")
    return statuses, photos, terminal["payload"]["data"]


def _flight(record, frames, summary):
    """Read only evidence streams, never load a full-length 400 Hz record into memory."""
    exposures = {r["sample_ns"]: r for r in frames}
    _require(len(exposures) == len(frames), "重复云台曝光")
    events = []
    last_status = {}
    start = summary.get("start_t", -math.inf)
    end = summary.get("end_t", math.inf)
    for item in review_streams(record, ("truth", "events", "status")):
        if not start <= item["t"] <= end:
            continue
        if item["stream"] == "status":
            last_status = item
        if item["stream"] == "events":
            events.append(item)
        if item["stream"] == "truth":
            sample = exposures.pop(item["stamp_ns"], None)
            if sample:
                if summary.get("rig_hash"):
                    matched = (sample["frame"] == item["seq"] and sample["source_s"] == item["source_s"]
                               and sample["t"] == item["t"])
                    if "fdm_arrival_ns" in sample:
                        matched = matched and sample["fdm_arrival_ns"] == item["arrival_ns"]
                    sample["pose"] = item["pose"]
                else:
                    matched = all(sample[k] == item[k] for k in ("source_s", "arrival_ns", "pose"))
                _require(matched, f"曝光与动力学真值不符 {sample['frame']}")
    _require(not exposures, "缺少云台曝光时刻的真值")
    return events, {key: last_status.get(key) for key in ("t", "armed", "on_ground", "mode", "autopilot")}


def _file(root, relative, digest):
    path = (root / relative.lstrip("/")).resolve()
    _require(path.is_relative_to(root.resolve()) and sha256(path) == digest, f"文件摘要异常 {relative}")
    return path


def _quantiles(values):
    return dict(zip(("median", "p95", "max"), np.percentile(values, [50, 95, 100]).round(3), strict=True))


def _verify_round(record, manifest, root, summary, expected, require_search, originals, video_evidence):
    """Rejoin capture callbacks, exposures, media records and on-wire payloads by identity."""
    _require(summary["terminal"] == expected and summary == json.loads((root / "summary.json").read_text()),
             "终态或记录摘要不匹配")
    route = json.loads((root / "route.json").read_text())
    profile, = (root / "profile").glob("*.yaml")
    _require(route["profile_sha256"] == sha256(profile), "适配档案已变更")
    statuses, photos, terminal = _wire(root, route, summary)
    rig = summary.get("rig_hash")
    if rig:
        from .rig_review import receipts, tracks

        frames, evidence = tracks(record, root, manifest, summary, route, originals=originals,
                                  video_evidence=video_evidence)
    else:
        frames = [json.loads(line) for line in (root / "gimbal.jsonl").read_text().splitlines()]
        _require(len(frames) == summary["frames"], "曝光数量不符")
    by_frame = {r["frame"]: r for r in frames}
    events, last_status = _flight(record, frames, summary)
    captures = [e for e in events if e["stage"] == "gimbal_capture"]
    if frames and not rig:
        fps = manifest["experiment"].get("gimbal_fps", FPS)
        _require(summary.get("fps", FPS) == fps, "云台配置与记录频率不符")
        numbers = [r["frame"] for r in frames]
        _require(len(by_frame) == len(frames) and sorted(numbers) == numbers
                 and numbers == [int((r["source_s"]-frames[0]["source_s"])*fps) for r in frames],
                 "云台帧号与源时钟不符")
    if "slots" in summary and not rig:
        _require(summary["slots"] == summary["dropped"] + len(frames)
                 and summary["dropped"] == summary["overload"] + summary["source_drops"],
                 "曝光时隙与丢帧统计不一致")
    if summary["ticket"] is not None:
        submission, = (e for e in events if e["stage"] == "submitted")
        sent = [{key: value for key, value in item.items() if key not in {"pointNo", "photoNo"}}
                for item in route["points"]]
        _require(submission["ticket"] == summary["ticket"] and submission["points"] == sent
                 and submission["photo_nos"] == [item["photoNo"] for item in route["points"]],
                 "执行副本与 02 适配不同")
    phases = [e for e in events if e["stage"] == "search"]
    if require_search:
        motion, *_ = (e for e in phases if e["phase"] in {"forward", "backward"})
        index = motion["waypoint"] + 1
        capture, = (row for row in captures if row["waypoint_index"] == index)
        rechecked = any(e["phase"] == "recheck" and e["waypoint"] == motion["waypoint"]
                        and e["t"] >= motion["t"] for e in phases)
        _require(capture["t"] <= motion["t"] and rechecked
                 and manifest.get("shared_downcam", {}).get("offered", 0) > 0,
                 "未确认共享下视寻码或首次到点时机")
    failed_photo = summary.get("scenario") == "failed_photo"
    failed_video = summary.get("scenario") == "failed_video"
    if expected == "08" or failed_photo or failed_video:
        successful = [e["command"] for e in events if e["stage"] == "mission" and e["success"]]
        ordered = [str(p["pointNo"]) for p in route["points"] if p["is_inspection"]]
        _require(successful[-3:] == ["takeoff", "waypoints", "land"] and summary["landed"]
                 and last_status["armed"] is False and last_status["on_ground"] is not False
                 and manifest["preflight"]["simulation_calibration"] is False, "缺少成功起降或真实校准配置")
        due = ordered[:-1] if failed_photo else ordered
        _require([p["pointNo"] for _, p in photos] == due and len(captures) == len(ordered),
                 "抓拍遗漏或重复")
        _require("03" in statuses and frames, "缺少巡检或曝光证据")
    if rig:
        checklist = receipts(root, summary, manifest, route, photos, terminal, captures, frames, evidence)
        required = (c for c in summary["per_camera"].values() if c["required"])
        retention = summary.get("rig_retention", "full")
        return {"record": str(record), "command_id": summary["command_id"], "statuses": statuses,
                "rig_retention": retention, "stress_only": retention != "full",
                "stage_id": route["payload"]["id"], "ticket": summary["ticket"],
                "directory": str(root.relative_to(record)),
                "photos": [p for p in checklist if p["request_to_09_ms"] is not None],
                "unreported_captures": [p for p in checklist if p["request_to_09_ms"] is None],
                "frames": summary["frames"], "dropped": summary["dropped"],
                "terminal_reason": terminal.get("reason"), "last_status": last_status,
                "search": [e["phase"] for e in phases], "effective_hz": _effective_hz(required),
                "per_camera": summary["per_camera"], "photos_by_camera": summary["photos_by_camera"]}
    entries = json.loads((root / "inventory.json").read_text())
    inventory = {r["ftp_path"]: r for r in entries}
    _require(len(inventory) == len(entries), "重复下载路径")
    for entry in entries:
        meta = entry["metadata"]
        _require(meta["command_id"] == summary["command_id"] and meta["mission_sequence"] == summary["ticket"],
                 "媒体归属不匹配")
        _file(root / "public", entry["ftp_path"], entry["processed_sha256"])
    checklist = []
    for received_ns, photo in photos:
        entry = inventory[photo["pointPic"]]
        meta = entry["metadata"]
        request, = (c for c in captures if c["sequence"] == meta["sequence"])
        point = route["points"][meta["waypoint_index"] - 1]
        keys = ("mission_sequence", "source_id", "waypoint_index", "photo_no", "stamp_ns", "arrival_ns")
        _require(all(request[k] == meta[k] for k in keys) and meta["photo_no"] == point["photoNo"]
                 and photo["pointNo"] == str(point["pointNo"]) == str(meta["point_no"]), "照片与原点号不一致")
        # Older recordings carried the evaluation payload inside photo metadata.
        identity = meta["exposure"]
        exposure = by_frame[identity["frame"]]
        _require(identity in (exposure, {"t": exposure["t"], "frame": exposure["frame"]}),
                 "照片曝光时刻与云台记录不一致")
        if require_search and meta["waypoint_index"] == index:
            _require(exposure["t"] <= motion["t"], "抓拍晚于寻码移动")
        _require(request["arrival_ns"] <= exposure["sample_ns"],
                 "照片引用过期或未知曝光")
        _require(received_ns >= exposure["encoded_ns"], "09 早于原片生成")
        if timing := summary.get("timings", {}).get("photos", {}).get(entry["id"]):
            _require(received_ns >= timing["ready_ns"], "09 早于成品就绪")
        for prefix, digest in (("internal", entry["sha256"]), ("public", entry["processed_sha256"])):
            path = _file(root / prefix, entry["ftp_path"], digest)
            image = cv2.imread(str(path))
            _require(image is not None and image.shape[:2] == (HEIGHT, WIDTH), "照片不可读")
        distance = math.dist(exposure["pose"][:3], [point[k] for k in ("x", "y", "z")])
        checklist.append({"point": photo["pointNo"], "photo": meta["photo_no"], "frame": exposure["frame"],
                          "request_to_09_ms": round((received_ns - request["arrival_ns"]) / 1e6, 3),
                          "error_m": round(distance, 5), "visible": photo["pointNo"] in exposure["visible"]})
    videos = [root / "public" / e["ftp_path"].lstrip("/") for e in entries if e["kind"] == "video"]
    if expected == "08" or failed_photo or failed_video:
        if failed_photo:
            _verify_rejected_photo(root, summary, ordered[-1])
        if failed_video:
            _require(expected == "0D" and not videos, "接收残片仍发布了录像或成功终态")
            videos.append(_verify_rejected_video(root, summary))
        _require(len(videos) == 1, "缺少录像证据")
        if expected == "08":
            _require(inventory[terminal["videoPath"]]["kind"] == "video" and not summary["error"],
                     "巡检回执没有指向可用录像")
    for path in videos:
        with av.open(str(path)) as source:
            for frame, exposure in zip(source.decode(video=0), frames, strict=True):
                _require((frame.width, frame.height) == (WIDTH, HEIGHT)
                         and round(frame.pts * frame.time_base * 1000) == exposure["pts_ms"]
                         == round((exposure["source_s"] - frames[0]["source_s"]) * 1000), "录像尺寸或 PTS 异常")
    timing = {}
    if len(frames) > 1:
        timing = {
            "effective_hz": round((len(frames)-1) / (frames[-1]["source_s"] - frames[0]["source_s"]), 3),
            "render_ms": _quantiles([r["render_ms"] for r in frames]),
            "jpeg_pipe_ms": _quantiles([r["total_ms"] - r["render_ms"] for r in frames]),
            "exposure_to_pipe_ms": _quantiles([(r["encoded_ns"]-r["sample_ns"])/1e6 for r in frames]),
        }
        if "timings" in summary:
            rows = [json.loads(l) for l in (root / "pipe.jsonl").read_text().splitlines()]
            _require(all((a["frame"], a["pts_ms"]) == (b["frame"], b["pts_ms"])
                         for a, b in zip(frames, rows, strict=True)), "管道输入和曝光顺序不一致")
            timing.pop("jpeg_pipe_ms")
            timing.update(
                jpeg_ms=_quantiles([r["jpeg_ms"] for r in frames]),
                event_high_water=summary["event_high_water"],
                packet_high_water=summary["timings"]["packet_high_water"],
                packet_wait_ms=_quantiles([r["queue_ms"] for r in rows]),
                mux_ms=_quantiles([r["write_ms"] for r in rows]),
                exposure_to_jpeg_ms=timing["exposure_to_pipe_ms"],
                exposure_to_pipe_ms=_quantiles([(b["muxed_ns"] - a["sample_ns"]) / 1e6
                                                for a, b in zip(frames, rows)]),
            )
    return {"record": str(record), "command_id": summary["command_id"], "statuses": statuses,
            "stage_id": route["payload"]["id"], "ticket": summary["ticket"],
            "directory": str(root.relative_to(record)),
            "photos": checklist, "frames": len(frames), "dropped": summary["dropped"],
            "terminal_reason": terminal.get("reason"), "last_status": last_status,
            "search": [e["phase"] for e in phases], **timing}


def verify(record, expected="08", *, require_search=False, originals=None, video_evidence=None):
    """Verify one old-style flight or all resident sorties, with independent identities."""
    if video_evidence is None and (data := current(record)):
        from .storage import VideoEvidence

        if data.videos is None:
            data.videos = VideoEvidence()
        video_evidence = data.videos
    root = record / "media"
    manifest = json.loads((record / "manifest.json").read_text())
    summary = manifest["inspection"]
    multi = any(r.get("rig_hash") for r in manifest.get("inspections") or [summary])
    identity = None
    if multi or manifest["experiment"].get("camera_rig"):
        identity, rig = recording_inputs(record, manifest)
        _require(rig is not None, "多路巡检记录缺少冻结装配")
        manifest["experiment"]["camera_rig"] = rig
    _require(expected in {"08", "0D"} and summary["terminal"] == expected, "巡检终态不符")
    originals = local_proof(record, manifest, originals)
    _require(originals is None or multi, "原片分卷只能用于多相机记录")
    plan = manifest["experiment"].get("inspection_rounds", [])
    if not plan:
        result = _verify_round(record, manifest, root, summary, expected, require_search, originals, video_evidence)
        result["command_ids"] = [result["command_id"]]
        return _visible(result, identity)
    rows = manifest["inspections"]
    _require([r["scenario"] for r in rows] == plan and aggregate(rows) == summary
             and json.loads((root / "summary.json").read_text()) == summary, "多轮计划或聚合记录不符")
    gates = manifest["preflights"]
    checks = []
    for number, (row, gate) in enumerate(zip(rows, gates, strict=True), 1):
        path = root / f"round-{number:02d}"
        _require(row["round"] == number and row["directory"] == str(path.relative_to(record))
                 and row["start_t"] < row["end_t"] and gate["simulation_calibration"] is False
                 and gate["window_size"] == 0 and gate["session"] == row["session"]
                 and gate["inspection_endpoint"]["command_id"] == row["command_id"],
                 "缺少对应轮次空窗口或端点核验")
        if number > 1:
            previous = rows[number-2]
            _require(row["start_t"] > previous["end_t"] and row["ticket"] > previous["ticket"]
                     and gate["revision"] == previous["revision"]
                     and gate["sources"] == gates[0]["sources"]
                     and row["service_instance"] == previous["service_instance"]
                     and row["session"] == previous["session"]
                     and all(row["endpoint"][k] == previous["endpoint"][k] for k in ("pid", "client", "port")),
                     "飞控或定位会话变化，票据或时间串轮")
        terminal = "0D" if row["scenario"] in REJECTED else "08"
        checked = _verify_round(record, manifest, path, row, terminal, require_search, originals, video_evidence)
        _require(checked["last_status"]["on_ground"] is True, "多轮任务缺少落地证据")
        checks.append(checked)
    ids = [r[k] for r in checks for k in ("stage_id", "command_id")]
    _require(len(set(ids)) == len(ids), "不同轮次复用 02/03 UUID")
    result = {"record": str(record), **summary, "command_id": checks[-1]["command_id"],
              "effective_hz": _effective_hz(checks), "inspections": checks}
    return _visible(result, identity)


def main():
    """Verify individual rounds and reject duplicate 03 identities across a batch."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, nargs="+")
    parser.add_argument("--expected", choices=["08", "0D"], default="08")
    parser.add_argument("--require-search", action="store_true", help="复核共享下视、搜索移动与重拍")
    add_source_options(parser)
    args = parser.parse_args()
    if args.original_report and len(args.records) != 1:
        parser.error("每份异地报告只能覆盖一个航次")
    results = []
    for path in args.records:
        path = record_path(path)
        with shared_record(path, metrics=False) if args.original_report else nullcontext():
            originals = source_proof(path, args)
            results.append(verify(path, args.expected, require_search=args.require_search, originals=originals))
    ids = [identity for row in results for identity in row["command_ids"]]
    _require(len(set(ids)) == len(ids), "不同轮次复用同一个 03 UUID")
    print(json.dumps(results, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
