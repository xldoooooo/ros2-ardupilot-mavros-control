"""Offline timing and camera checks for three archived uav002 flights.

Reads only recording indexes, logs, a dedicated camera bag and small image
samples. Neither ROS node initialization nor any camera driver is required.
"""

from __future__ import annotations

import argparse
import csv
import json
from collections import Counter
from datetime import datetime
from itertools import islice, pairwise
from pathlib import Path

import cv2 as cv
import numpy as np
import yaml

from .field.survey import markers
from .recording import sha256

# Assign whole flights once. The combined mission has no independent Tag repeat.
FLIGHTS = {
    "reference": "20261221-211350-line4",
    "combined": "20261222-100511-line-tag",
    "validation": "20261222-103007-line6",
}
CAMERA_TOPIC = "/correction_service/image_raw/compressed"
LINE_HZ = 15.0  # PROCESS_HZ in the archived line4 worker, after UVC frame selection.


def stats(values):
    values = list(values)
    if not values:
        return {"n": 0}
    quantiles = np.percentile(values, [0, 50, 95, 100]).tolist()
    return {"n": len(values), **dict(zip(("min", "median", "p95", "max"), quantiles))}


def archive_hashes(raw):
    lines = (raw.parent / "SHA256SUMS").read_text().splitlines()
    return {p: digest for digest, p in (line.split("  ", 1) for line in lines)}


def line_segments(raw, hashes, reference_ms=None):
    """Keep camera handoffs out of the cadence and recording queue loss counts."""
    segments, intervals, stamps = [], [], set()
    for index in sorted(raw.glob("recordings/line-*/frames.csv")):
        digest = sha256(index)
        if digest != hashes[str(index.relative_to(raw))]:
            raise ValueError(f"归档索引校验失败 {index}")
        with index.open() as stream:
            rows = [{k: int(v) for k, v in r.items()} for r in csv.DictReader(stream)]
        video = index.with_name("flight.mjpeg")
        offset = 0
        for r in rows:
            if r["offset"] != offset or r["bytes"] <= 0 or r["stamp_ns"] in stamps:
                raise ValueError(f"索引位置异常或时间戳重复 {index}")
            offset += r["bytes"]
            stamps.add(r["stamp_ns"])
        if offset != video.stat().st_size or len(rows) < 2:
            raise ValueError(f"文件长度或帧数异常 {video}")
        with video.open("rb") as stream:
            first = stream.read(rows[0]["bytes"])
        image = cv.imdecode(np.frombuffer(first, np.uint8), cv.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"首帧解码失败 {video}")
        if any(a["lost"] > b["lost"] or a["mono_ns"] >= b["mono_ns"] for a, b in pairwise(rows)):
            raise ValueError(f"计数或采集时钟倒退 {index}")
        steps = [(b["mono_ns"] - a["mono_ns"]) / 1e6 for a, b in pairwise(rows)]
        intervals.extend(steps)
        offsets = [r["stamp_ns"] - r["mono_ns"] for r in rows]
        segments.append(
            {
                "index": str(index.relative_to(raw)),
                "sha256": digest,
                "media_declared_sha256": hashes[str(video.relative_to(raw))],
                "media_bytes": offset,
                "count": len(rows),
                "first_resolution": [image.shape[1], image.shape[0]],
                "first_ns": rows[0]["stamp_ns"],
                "last_ns": rows[-1]["stamp_ns"],
                "interval_ms": stats(steps),
                "clock_offset_range_ms": (max(offsets) - min(offsets)) / 1e6,
                "queue_lost_snapshot": rows[-1]["lost"],
                "ipc_unsent": sum(r["sent"] == 0 for r in rows),
            }
        )
    if not segments:
        raise ValueError(f"缺少巡线索引 {raw}")
    summary = {
        "segments": segments,
        "frames": len(stamps),
        "interval_ms": stats(intervals),
        "effective_hz": 1e3 * len(intervals) / sum(intervals),
    }
    if reference_ms is not None:
        summary["abs_interval_error_ms"] = {
            "nominal": stats(abs(v - 1000 / LINE_HZ) for v in intervals),
            "reference_mean": stats(abs(v - reference_ms) for v in intervals),
        }
    return summary, stamps


def line_events(raw, stamps):
    """Join only exact capture stamps to avoid charging old or repeated observations."""
    path = raw / "diagnostics.log"
    if not path.exists():
        (path,) = (raw / ".ros/log").glob("onboard-control-diagnostics*.log")
    prefix = "[LINE_FOLLOW] "
    with path.open() as stream:
        rows = [json.loads(line[len(prefix) :]) for line in stream if line.startswith(prefix)]
    events = [r for r in rows if r["frame_ns"]]
    matched = {r["frame_ns"] for r in events} & stamps
    observed = [r for r in events if r["event"] == "observed" and r["frame_ns"] in stamps]
    return {
        "diagnostics": str(path.relative_to(raw)),
        "sha256": sha256(path),
        "odin_sessions": sorted({r["session"] for r in rows}),
        "events": Counter(r["event"] for r in events),
        "distinct_matches": len(matched),
        "unmatched_events": sum(r["frame_ns"] not in stamps for r in events),
        "frames_without_event": len(stamps - matched),
        "observed_age_ms": stats((r["time_ns"] - r["frame_ns"]) / 1e6 for r in observed),
    }


def flight(raw, reference_ms=None):
    line, stamps = line_segments(raw, archive_hashes(raw), reference_ms)
    config = raw / "config/aircraft/uav002/correction"
    files = {k: sha256(config / k) for k in ("intrinsics.yaml", "extrinsics.yaml", "camera.conf")}
    return dict(
        flight=raw.parent.name,
        config_sha256=files,
        **line,
        diagnostics=line_events(raw, stamps),
    )


def tag_jobs(folder):
    """Retain unsuccessful jobs and distinguish sample selection from image arrival."""
    jobs, samples, selected = [], [], {}
    for path in sorted(folder.glob("job-*.jsonl")):
        rows = [json.loads(s) for s in path.read_text().splitlines()]
        if not rows or rows[0]["event"] != "job_started":
            continue  # The service also writes a process-wide journal.
        start = rows[0]
        accepted = [r for r in rows if r["event"] == "sample_accepted"]
        samples.extend(accepted)
        if accepted:
            for r in (accepted[0], accepted[len(accepted) // 2], accepted[-1]):
                selected[r["image_stamp_ns"]] = r["tag_id"]
        lens = next((r["readback"] for r in rows if r["event"] == "lens_controls_applied"), {})
        jobs.append(
            {
                "log": path.name,
                "sha256": sha256(path),
                "odin_session": start["odin_session_id"],
                "config": start["config_fingerprint"],
                "expected_tag": start["expected_tag_id"],
                "operation": start["operation"],
                "events": Counter(r["event"] for r in rows),
                "success": rows[-1].get("success") if rows[-1]["event"] == "job_finished" else None,
                "lens_readback": lens,
                "accepted": len(accepted),
                "accepted_steps_ms": stats(
                    (b["image_stamp_ns"] - a["image_stamp_ns"]) / 1e6 for a, b in pairwise(accepted)
                ),
            }
        )
    if not jobs:
        raise ValueError(f"缺少标定任务 {folder}")
    # Audit ISO timestamps have microsecond precision. Subtract within one host only.
    ages = [
        (round(datetime.fromisoformat(r["timestamp"]).timestamp() * 1e6) * 1000 - r["image_stamp_ns"]) / 1e6
        for r in samples
    ]
    report = dict(
        jobs=jobs,
        accepted=len(samples),
        accepted_by_tag=Counter(r["tag_id"] for r in samples),
        odom_time_sources=Counter(r["odom_time_source"] for r in samples),
        roi_used=sum(r["roi_used"] for r in samples),
        image_to_audit_ms=stats(ages),
        **{
            key: stats(r[key] for r in samples)
            for key in (
                "decode_time_ms",
                "odom_match_error_ms",
                "reprojection_error_px",
            )
        },
    )
    return report, {r["image_stamp_ns"] for r in samples}, selected


def sample_tag(data, stamp, tag):
    """Measure the observed black border and grayscale span in the source raster."""
    image = cv.imdecode(np.frombuffer(data, np.uint8), cv.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError(f"图像损坏 {stamp}")
    corners = markers(image).get(tag)
    row = {
        "stamp_ns": stamp,
        "tag": tag,
        "width": image.shape[1],
        "height": image.shape[0],
        "detected": corners is not None,
    }
    if corners is not None:
        mask = np.zeros_like(image)
        cv.fillConvexPoly(mask, np.rint(corners).astype(np.int32), 1)
        row.update(
            corners_px=corners.tolist(),
            center_px=corners.mean(axis=0).tolist(),
            mean_side_px=float(np.linalg.norm(np.roll(corners, 1, axis=0) - corners, axis=1).mean()),
            gray_p05_p95=np.percentile(image[mask > 0], [5, 95]).tolist(),
        )
    return row


def recorded_tags(raw):
    """Inspect only the separate compressed-image bag, without starting ROS."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage

    report, accepted, selected = tag_jobs(raw)
    (bag,) = raw.glob("bags/line-tag-camera-*")
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    (media,) = bag.glob("*.mcap")
    digest = sha256(media)
    if digest != archive_hashes(raw)[str(media.relative_to(raw))]:
        raise ValueError(f"相机归档校验失败 {media}")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    ages, samples = {}, []
    while reader.has_next():
        topic, data, arrival = reader.read_next()
        if topic != CAMERA_TOPIC:
            raise ValueError(f"意外话题 {topic}")
        message = deserialize_message(data, CompressedImage)
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if stamp in ages:
            raise ValueError(f"图像时间戳重复 {stamp}")
        ages[stamp] = (arrival - stamp) / 1e6
        if stamp in selected:
            samples.append(sample_tag(message.data, stamp, selected[stamp]))
    if len(ages) != metadata["message_count"]:
        raise ValueError(f"记录条数与元数据不符 {bag}")
    report.update(
        bag=str(media.relative_to(raw)),
        sha256=digest,
        header_to_bag_ms=stats(ages.values()),
        image_samples=samples,
        matched_accepted=len(accepted & ages.keys()),
        requested_samples=len(selected),
    )
    return report


def simulated_tags(run, config):
    """Compare physical calibration to the simulator input and actual emitted frames."""
    report, accepted, selected = tag_jobs(run / "service")
    manifest = json.loads((run / "manifest.json").read_text())
    camera = manifest["camera"]
    intrinsics = yaml.safe_load((config / "intrinsics.yaml").read_text())
    extrinsics = yaml.safe_load((config / "extrinsics.yaml").read_text())
    matches = {
        "K": np.array_equal(np.ravel(camera["K"]), intrinsics["camera_matrix"]["data"]),
        "D": np.array_equal(camera["D"], intrinsics["distortion_coefficients"]["data"]),
        "resolution": (camera["width"], camera["height"])
        == (intrinsics["image_width"], intrinsics["image_height"]),
        "mount": bool(
            np.allclose(
                np.ravel(camera["T_fcu_camera"]),
                extrinsics["matrix"]["data"],
                atol=1e-12,
                rtol=0,
            )
        ),
    }
    stamps, samples = set(), []
    with (run / "timeline.jsonl").open("rb") as timeline:
        for line in timeline:
            if b'"frames"' not in line:
                continue
            row = json.loads(line)
            if row["stream"] != "frames" or row["lost"]:
                continue
            stamp = row["stamp_ns"]
            if stamp not in accepted:
                continue
            if stamp in stamps:
                raise ValueError(f"仿真图像时间戳重复 {stamp}")
            stamps.add(stamp)
            if stamp in selected:
                path = (run / row["path"]).resolve()
                if not path.is_relative_to(run.resolve() / "frames") or not path.is_file():
                    raise ValueError(f"无效的本次图像路径 {path}")
                samples.append(sample_tag(path.read_bytes(), stamp, selected[stamp]))
    report.update(
        run=str(run),
        manifest_sha256=sha256(run / "manifest.json"),
        source_calibration_matches=matches,
        rectified=manifest["image_camera"]["rectified"],
        matched_accepted=len(stamps),
        requested_samples=len(selected),
        image_samples=samples,
    )
    return report


def front_video(archive):
    """Read just the first 60 video packets of each earlier front-camera MP4."""
    import av

    root = archive / "20261110-morning"
    inventory = (root / "validation/archive-sha256.jsonl").read_text()
    hashes = {r["path"]: r["sha256"] for r in map(json.loads, inventory.splitlines())}
    results = []
    for video in sorted(root.glob("aircraft-home/.local/share/ardupilot-media/cache/videos/*.mp4")):
        relative = str(video.relative_to(root))
        with av.open(str(video), format="mov") as container:
            stream = container.streams.video[0]
            pts = sorted(p.pts for p in islice(container.demux(stream), 60) if p.pts is not None)
            steps = [float((b - a) * stream.time_base * 1000) for a, b in pairwise(pts)]
            results.append(
                {
                    "path": relative,
                    "declared_sha256": hashes[relative],
                    "width": stream.width,
                    "height": stream.height,
                    "codec": stream.name,
                    "pts_interval_ms": stats(steps),
                }
            )
    return results


def review(archive, simulation=None, video=False):
    """Use one whole line flight as baseline; never fit the holdout or Tag jobs."""
    reference = flight(archive / FLIGHTS["reference"] / "raw")
    reference_ms = 1000 / reference["effective_hz"]
    validation = flight(archive / FLIGHTS["validation"] / "raw", reference_ms)
    raw = archive / FLIGHTS["combined"] / "raw"
    results = {
        "aircraft": "uav002-refresh",
        "archive": str(archive),
        "line": {"reference": reference, "combined": flight(raw), "validation": validation},
        "reference_mean_ms": reference_ms,
        "field_tags": recorded_tags(raw),
        "validation_minus_reference": {
            "effective_hz": validation["effective_hz"] - reference["effective_hz"],
            "median_interval_ms": validation["interval_ms"]["median"] - reference["interval_ms"]["median"],
            "median_observed_age_ms": validation["diagnostics"]["observed_age_ms"]["median"]
            - reference["diagnostics"]["observed_age_ms"]["median"],
        },
    }
    if simulation:
        results["simulation_tags"] = simulated_tags(simulation, raw / "config/aircraft/uav002/correction")
    if video:
        results["front_mp4"] = front_video(archive)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="本机 uav002-refresh 取证目录")
    parser.add_argument("--simulation", type=Path, help="含标定服务日志的仿真记录目录")
    parser.add_argument("--video", action="store_true", help="附加 20261110-morning 前视 MP4 时间戳抽查")
    args = parser.parse_args()
    cv.ocl.setUseOpenCL(False)
    cv.setNumThreads(1)
    result = review(args.archive.expanduser(), args.simulation, args.video)
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
