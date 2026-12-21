"""Frame encoder and the deployment-facing half of the recording contract."""

from __future__ import annotations

import copy
import json
import time
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


def encode(renderer, pose, effects, seed, *, mjpeg=False):
    """Produce one encoded frame. Never re-compress a frame for recording."""
    if mjpeg or effects.get("jpeg_quality"):
        return "jpeg", renderer.jpeg(pose, effects=effects, seed=seed)
    image = renderer.render(pose, effects=effects, seed=seed)
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError("PNG 编码失败")
    return "png", encoded.tobytes()


def store_frame(recorder, renderer, pose, exposure, t, sample_ns, *, mjpeg=False):
    """Keep physical capture time distinct from an intentionally skewed clock."""
    manifest = recorder.manifest
    opts = manifest["experiment"]["video"]
    number = exposure["frame"]
    stamp = sample_ns + round(opts["clock_offset_s"] * 1e9)
    start = time.perf_counter()
    encoding, data = encode(renderer, pose, opts["effects"], manifest["seed"] + number, mjpeg=mjpeg)
    elapsed = time.perf_counter() - start
    path = f"frames/{number:07}.{encoding}"
    (recorder.path / path).write_bytes(data)
    row = dict(
        t=t,
        **exposure,
        sample_ns=sample_ns,
        stamp_ns=stamp,
        clock="system" if mjpeg else "sample",
        encoding=encoding,
        path=path,
        width=renderer.camera["width"],
        height=renderer.camera["height"],
        rectified=renderer.camera.get("rectified", False),
        calibration="calibration.yaml",
        render_s=elapsed,
        annotations=renderer.annotations(pose),
    )
    return row, data


@dataclass(frozen=True)
class FrameInput:
    """Only data available to a deployed algorithm. Missing raw is explicit."""

    frame: int
    stamp_ns: int
    arrival_ns: int
    clock: str
    encoding: str
    width: int
    height: int
    rectified: bool
    image: np.ndarray
    calibration: dict
    raw: dict | None
    reason: str | None
    local_z_m: float | None = None
    extnav: dict | None = None
    ekf: dict | None = None
    configured_tags: tuple = ()


def _match(samples, stamps, stamp, arrival, threshold):
    """Pick the nearest delivered sample within the same continuous interval."""
    begin = bisect_left(stamps, stamp - threshold)
    # Also inspect the most recent pre-window validity marker during long outages.
    stop = bisect_left(stamps, stamp + threshold + 1, lo=begin)
    eligible = []
    blocked = False
    for index in range(max(0, begin - 1), stop):
        sample = samples[index]
        if sample["arrival_ns"] > arrival:
            continue
        if not sample.get("valid", True):
            if sample["stamp_ns"] > stamp:
                break
            eligible.clear()
            blocked = True
        elif sample["stamp_ns"] <= stamp:
            blocked = False
            if index >= begin:
                eligible.append(sample)
        elif not blocked:
            eligible.append(sample)
    if not eligible:
        return None
    sample = min(eligible, key=lambda s: abs(s["stamp_ns"] - stamp))
    available = {
        k: copy.deepcopy(sample[k])
        for k in ("stamp_ns", "arrival_ns", "pose", "velocity", "gyro")
        if k in sample
    }
    available["valid"] = True
    return available


def inputs(recording, max_delta_s=0.020, max_age_s=0.2):
    """Replay in delivery order. Align only raw that had arrived by that delivery."""
    if not (0 <= max_delta_s < np.inf and 0 <= max_age_s < np.inf):
        raise ValueError("采样对齐窗口和帧龄上限须为非负有限秒数")
    indexes = []
    for name in ("raw", "extnav", "ekf"):
        samples = sorted(recording.streams.get(name, ()), key=lambda s: s["stamp_ns"])
        indexes.append((samples, [r["stamp_ns"] for r in samples]))
    scene = recording.manifest["scene"]
    # Only the fields exported in the deployment calibration table.
    table = tuple(
        {
            "id": p["id"],
            "size": p["size"],
            "x": p["x"],
            "y": p["y"],
            "z": p.get("z", scene["ground_z"]),
            "yaw_deg": p.get("yaw_deg", 0.0),
        }
        for p in scene.get("configured_tags", scene["tags"])
    )
    threshold = round(max_delta_s * 1e9)
    last = -1
    for row in sorted(recording.streams.get("frames", ()), key=lambda o: o["arrival_ns"]):
        stamp, arrival = row["stamp_ns"], row["arrival_ns"]
        # Match the production policy for repeated and non-monotonic images.
        if stamp <= last:
            continue
        last = stamp
        reason = None
        raw = extnav = ekf = None
        if arrival - stamp > max_age_s * 1e9:
            reason = "expired_frame"
        else:
            raw, extnav, ekf = [_match(*index, stamp, arrival, threshold) for index in indexes]
            if raw is None:
                reason = "no_synchronized_odometry"
        path = (recording.path / row["path"]).resolve()
        if not path.is_relative_to(recording.path / "frames"):
            raise ValueError("图像路径超出当前记录")
        image = cv2.imread(str(path))
        if image is None or image.shape[:2] != (row["height"], row["width"]):
            raise ValueError(f"记录缺少图像或尺寸不符 {row['path']}")
        z = raw["pose"][2] + recording.manifest["experiment"]["offset"][2] if raw else None
        yield FrameInput(
            row["frame"],
            stamp,
            arrival,
            row["clock"],
            row["encoding"],
            row["width"],
            row["height"],
            row["rectified"],
            image,
            copy.deepcopy(recording.manifest["calibration"]),
            raw,
            reason,
            z,
            extnav,
            ekf,
            copy.deepcopy(table),
        )


def result(frame, output_ns, kind, estimate, quality, reason=None):
    """Build an extensible, frame-linked observation without scene dependencies."""
    return {
        "frame": frame.frame,
        "stamp_ns": frame.stamp_ns,
        "output_ns": output_ns,
        "source_clock": frame.clock,
        "kind": kind,
        "estimate": estimate,
        "quality": quality,
        "valid": not reason,
        "reason": reason,
    }


def read_results(recording, path):
    """Load a sidecar for inspection. A frame number alone is not unique across experiments."""
    frames = {row["frame"]: row for row in recording.streams.get("frames", [])}
    result_rows = []
    with Path(path).open(encoding="utf-8") as stream:
        for number, line in enumerate(stream, 1):
            data = json.loads(line)
            source = frames.get(data["frame"])
            if source is None or source["stamp_ns"] != data["stamp_ns"]:
                raise ValueError(f"第 {number} 行的帧号与时间戳不属于这份记录")
            if (
                not isinstance(data.get("kind"), str)
                or not isinstance(data.get("valid"), bool)
                or not isinstance(data.get("estimate"), dict)
                or not isinstance(data.get("output_ns"), int)
            ):
                raise TypeError(f"第 {number} 行缺少结果类型、有效性、输出时间或估计量")
            data["source_t"] = source["t"]
            result_rows.append(data)
    return result_rows
