"""Offline recheck of SITL evidence, media ownership, hashes and decoded video timing."""

import argparse
import json
import math
from pathlib import Path

import av
import cv2
import numpy as np

from ground_station_core.upstream.mapping import parse_command

from ..recording import sha256
from .gimbal import HEIGHT, WIDTH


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
    reports = [r["frame"]["data"] for r in messages
               if r["receiver"] == "peer" and r["frame"]["type"] == "PUBLISH"]
    for row in reports:
        code = row.get("uavStatus", row.get("commandNo"))
        expected_id = commands[0 if code == "02" else 1]["id"]
        _require(row["id"] == expected_id and row["clientNo"] == client and row["type"] == 1,
                 f"非本轮回执 {code}")
    statuses = [r["uavStatus"] for r in reports if "uavStatus" in r]
    endings = [r for r in reports if r.get("uavStatus") in ("08", "0D")]
    _require(terminal["delivered"] and endings and all(r == terminal["payload"] for r in endings)
             and terminal["payload"]["uavStatus"] == summary["terminal"], "业务终态互斥或送达检查失败")
    photos = [(r["arrival_ns"], r["frame"]["data"]["data"]) for r in messages
              if r["receiver"] == "peer" and r["frame"]["type"] == "PUBLISH"
              and r["frame"]["data"].get("uavStatus") == "09"]
    _require([p["pointNo"] for _, p in photos] == summary["point_nos"]
             and len(photos) == summary["photos"], "09 收包记录与汇总不一致")
    return statuses, photos, terminal["payload"]["data"]


def _flight(record, frames):
    """Read only evidence streams, never load a full-length 400 Hz record into memory."""
    exposures = {r["sample_ns"]: r for r in frames}
    _require(len(exposures) == len(frames), "重复云台曝光")
    events = []
    last_status = {}
    with (record / "timeline.jsonl").open("rb") as timeline:
        for line in timeline:
            if b'"truth"' not in line and b'"events"' not in line and b'"status"' not in line:
                continue
            item = json.loads(line)
            if item["stream"] == "status":
                last_status = item
            if item["stream"] == "events":
                events.append(item)
            if item["stream"] == "truth":
                sample = exposures.pop(item["stamp_ns"], None)
                if sample:
                    _require(all(sample[k] == item[k] for k in ("source_s", "arrival_ns", "pose")),
                             f"曝光与动力学真值不符 {sample['frame']}")
    _require(not exposures, "缺少云台曝光时刻的真值")
    return events, {key: last_status.get(key) for key in ("t", "armed", "on_ground", "mode", "autopilot")}


def _file(root, relative, digest):
    path = (root / relative.lstrip("/")).resolve()
    _require(path.is_relative_to(root.resolve()) and sha256(path) == digest, f"文件摘要异常 {relative}")
    return path


def _quantiles(values):
    return dict(zip(("median", "p95", "max"), np.percentile(values, [50, 95, 100]).round(3), strict=True))


def verify(record, expected="08", *, require_search=False):
    """Rejoin capture callbacks, exposures, media records and on-wire payloads by identity."""
    root = record / "media"
    summary = json.loads((root / "summary.json").read_text())
    manifest = json.loads((record / "manifest.json").read_text())
    _require(summary["terminal"] == expected and summary == manifest["inspection"], "终态或记录摘要不匹配")
    route = json.loads((root / "route.json").read_text())
    profile, = (root / "profile").glob("*.yaml")
    _require(route["profile_sha256"] == sha256(profile), "适配档案已变更")
    statuses, photos, terminal = _wire(root, route, summary)
    frames = [json.loads(line) for line in (root / "gimbal.jsonl").read_text().splitlines()]
    _require(len(frames) == summary["frames"], "曝光数量不符")
    by_frame = {r["frame"]: r for r in frames}
    events, last_status = _flight(record, frames)
    captures = [e for e in events if e["stage"] == "gimbal_capture"]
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
        exposure = meta["exposure"]
        if require_search and meta["waypoint_index"] == index:
            _require(exposure["t"] <= motion["t"], "抓拍晚于寻码移动")
        _require(exposure == by_frame[exposure["frame"]] and request["arrival_ns"] <= exposure["sample_ns"],
                 "照片引用过期或未知曝光")
        _require(received_ns >= exposure["encoded_ns"], "09 早于原片生成")
        for prefix, digest in (("internal", entry["sha256"]), ("public", entry["processed_sha256"])):
            path = _file(root / prefix, entry["ftp_path"], digest)
            image = cv2.imread(str(path))
            _require(image is not None and image.shape[:2] == (HEIGHT, WIDTH), "照片不可读")
        distance = math.dist(exposure["pose"][:3], [point[k] for k in ("x", "y", "z")])
        checklist.append({"point": photo["pointNo"], "photo": meta["photo_no"], "frame": exposure["frame"],
                          "request_to_09_ms": round((received_ns - request["arrival_ns"]) / 1e6, 3),
                          "error_m": round(distance, 5), "visible": photo["pointNo"] in exposure["visible"]})
    if expected == "08":
        successful = [e["command"] for e in events if e["stage"] == "mission" and e["success"]]
        ordered = [str(p["pointNo"]) for p in route["points"] if p["is_inspection"]]
        _require(successful[-3:] == ["takeoff", "waypoints", "land"] and summary["landed"]
                 and last_status["armed"] is False and last_status["on_ground"] is not False
                 and manifest["preflight"]["simulation_calibration"] is False, "缺少成功起降或真实校准配置")
        _require([p["point"] for p in checklist] == ordered and len(captures) == len(ordered)
                 and all(p["visible"] for p in checklist), "巡检目标遗漏或重复")
        _require("03" in statuses and frames and terminal["videoPath"] in inventory, "缺少巡检或录像证据")
    for entry in entries:
        if entry["kind"] != "video":
            continue
        path = root / "public" / entry["ftp_path"].lstrip("/")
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
    return {"record": str(record), "command_id": summary["command_id"], "statuses": statuses,
            "photos": checklist, "frames": len(frames), "dropped": summary["dropped"],
            "terminal_reason": terminal.get("reason"), "last_status": last_status,
            "search": [e["phase"] for e in phases], **timing}


def main():
    """Verify individual rounds and reject duplicate 03 identities across a batch."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, nargs="+")
    parser.add_argument("--expected", choices=["08", "0D"], default="08")
    parser.add_argument("--require-search", action="store_true", help="复核共享下视、搜索移动与重拍")
    args = parser.parse_args()
    results = [verify(path, args.expected, require_search=args.require_search) for path in args.records]
    _require(len({r["command_id"] for r in results}) == len(results), "不同轮次复用同一个 03 UUID")
    print(json.dumps(results, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
