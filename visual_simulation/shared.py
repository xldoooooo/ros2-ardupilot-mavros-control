"""Generate shared-camera SITL cases and audit acquisition identities after flight."""

import argparse
import csv
import json
import math
from itertools import groupby, pairwise
from pathlib import Path

import yaml

from .inspection_media.volume_io import read_jpeg
from .recording import Recording, batch_records
from .search.plan import plan
from .search.score import MAX_GAP_S

# Same signed drift, search limits and failure criteria as the existing search suite.
CASES = ("reacquire", "short-continuous-1", "nominal-continuous-1", "over-continuous-1", "camera")
FAULTS = ("wrong", "occluded", "outside", "lost", "missed", "cancel", "odin")


def shared_plan(names=CASES):
    """Reuse the standard search cases without changing their expected outcomes."""
    original = plan(["continuous", "extra"], repeats=1)
    cases = {case["name"]: case for case in original["cases"]}
    original["cases"] = [cases[name] for name in names]
    for case in original["cases"]:
        case["experiment"].update(shared_camera=True, shared_recording=True)
    return original


def _packets(directory, frames, root):
    """Check MJPEG, PTS, both clocks and sequence against the same run's source."""
    import av

    info = json.loads((directory / "flight.json").read_text())
    if not info.get("ended_at") or (info.get("protected") and info.get("error")):
        raise ValueError(f"下视录像未完整交付 {info}")
    selected = set()
    with (directory / "frames.csv").open() as trace:
        for segment, rows in groupby(csv.DictReader(trace), key=lambda r: int(r["segment"])):
            first = None
            with av.open(str(directory / f"down_{segment:05d}.mkv")) as video:
                packets = (p for p in video.demux(video=0) if p.size)
                for row, packet in zip(rows, packets, strict=True):
                    seq = int(row["sequence"])
                    frame = frames[seq]
                    first = first or frame["mono_ns"]
                    pts = round((frame["mono_ns"] - first) / 1e6)
                    if (
                        seq in selected or int(row["stamp_ns"]) != frame["stamp_ns"]
                        or int(row["mono_ns"]) != frame["mono_ns"]
                        or packet.pts * packet.time_base * 1000 != pts
                        or not Path(frame["path"]).is_relative_to("frames") or bytes(packet) != read_jpeg(root, frame)
                    ):
                        raise ValueError(f"下视录像帧与曝光记录不符 {seq}")
                    selected.add(seq)
    if not selected or len(selected) != info["frames"]:
        raise ValueError(f"下视录像帧数不符 {directory}")
    return selected, info.get("error")


def _rechecks(streams):
    """Show frames exposed and delivered inside each reported stop, excluding stale arrivals."""
    phases = (e for e in streams.get("events", []) if e["stage"] == "search")
    for phase, following in pairwise(phases):
        if phase["phase"] != "recheck":
            continue
        fresh = [
            row for row in streams["precheck"]
            if not row.get("error") and row["tag_id"] == phase["tag_id"]
            and row["source_t"] is not None and phase["t"] <= row["source_t"] <= row["t"] < following["t"]
        ]
        yield {
            "waypoint": phase["waypoint"], "t": phase["t"], "next": following["phase"],
            "fresh": len(fresh), "first_visible_frame": next((r["frame"] for r in fresh if r["visible"]), None),
        }


def verify(record):
    """Audit observed readers. Report missing streams independently from flight outcome."""
    streams = record.streams
    frames, stamps = {}, set()
    for frame in streams["frames"]:
        if not frame.get("shared") or "mono_ns" not in frame:
            continue
        if frame["frame"] in frames or frame["stamp_ns"] in stamps:
            raise ValueError("共享曝光的序号或时间戳重复")
        frames[frame["frame"]] = frame
        stamps.add(frame["stamp_ns"])
    if not frames:
        raise ValueError("没有共享采集记录")
    offered = record.manifest.get("shared_downcam", {}).get("offered")
    if offered is not None and offered != len(frames):
        raise ValueError("共享曝光记录数量不符")
    clips = sorted((record.path / "downcam").glob("flight-*"))
    video = set()
    errors = []
    for clip in clips:
        selected, error = _packets(clip, frames, record.path)
        if selected & video:
            raise ValueError(f"多段录像共用同一曝光 {clip}")
        video.update(selected)
        # A disconnected source can still leave a correctly muxed prefix.
        if error:
            errors.append(error)
    experiment = record.manifest["experiment"]
    if experiment["shared_recording"] and not video:
        raise ValueError("未找到下视成品")
    result = {"source": len(frames), "clips": len(clips), "recorded": len(video), "recording_errors": errors}
    for stream, key in (("precheck", None), ("results", "quality"), ("line_image", "metrics")):
        selected = set()
        for row in streams[stream]:
            if stream == "precheck" and row.get("error"):
                continue
            seq = row["frame"]
            if seq not in frames or frames[seq]["stamp_ns"] != row["stamp_ns"]:
                raise ValueError(f"{stream} 缺少对应的曝光记录 {seq}")
            if seq in selected:
                raise ValueError(f"{stream} 重复使用曝光 {seq}")
            if key:
                metadata = row[key]
                if metadata["sequence"] != seq or metadata["mono_ns"] != frames[seq]["mono_ns"]:
                    raise ValueError(f"{stream} 共享采集序号或时钟不符 {seq}")
            selected.add(seq)
        result[stream] = len(selected)
        result[stream + "_recorded"] = len(selected & video)
    result["rechecks"] = list(_rechecks(streams))
    # The phase message is sampled separately. Use only a matched control cycle.
    for stop in result["rechecks"]:
        ref, control = (record.at(key, stop["t"], MAX_GAP_S) for key in ("reference", "control"))
        if ref and control and ref["stamp_ns"] == control["stamp_ns"]:
            stop.update(
                control_t=control["t"],
                speed_mps=math.hypot(*control["velocity"]),
                error_m=math.dist(control["position"], ref["pose"][:3]),
            )
    return result


def _records(directory):
    """Follow retained attempts in the current batch report."""
    index = directory / "batch.json"
    if not index.is_file():
        yield directory
        return
    for _, path in batch_records(directory):
        yield path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("plan").add_argument("--only", choices=CASES + FAULTS, nargs="+", default=CASES)
    commands.add_parser("verify").add_argument("records", nargs="+", type=Path)
    args = parser.parse_args()
    if args.action == "plan":
        print(yaml.safe_dump(shared_plan(args.only), allow_unicode=True, sort_keys=False), end="")
        return
    failed = False
    for directory in args.records:
        for path in _records(directory):
            row = {"case": path.name}
            try:
                record = Recording(path)
                row["status"] = record.manifest["status"]
                row.update(verify(record))
            except (ImportError, OSError, KeyError, TypeError, ValueError) as exc:
                row["error"] = str(exc)
                failed = True
            print(json.dumps(row, ensure_ascii=False))
    raise SystemExit(int(failed))


if __name__ == "__main__":
    main()
