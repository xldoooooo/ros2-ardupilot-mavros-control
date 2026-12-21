"""Replay annotated source frames. Timings cover the production mono8 detector only."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import time
from collections import Counter
from pathlib import Path

import av
import cv2
import numpy as np
import yaml

from ..detector import Detector, Track, overlay

# "spatial" retains the previous one-frame ROI without temporal association.
_PROFILES = {
    "native": (1., False, 15),
    "baseline": (.5, False, 15),
    "quarter": (.25, False, 15),
    "spatial": (.25, True, 15),
    "default": (.25, True, 15),
    "eighth": (.125, True, 15),
    "slow": (.25, True, 5),
    "ten": (.25, True, 10),
    "fast": (.25, True, 30),
    "all": (.25, True, 0),
}


def _frames(path, rotate):
    """Read phone frames by PTS, or verify the archived camera's actual JPEG packets."""
    with av.open(str(path)) as container:
        if path.suffix == ".mkv":
            sidecar = path.with_name(path.stem + "-frames.csv")
            with sidecar.open(encoding="utf-8-sig", newline="") as source:
                packets = (p for p in container.demux(video=0) if p.size)
                for i, (p, row) in enumerate(zip(packets, csv.DictReader(source), strict=True)):
                    pts = round(p.pts * p.time_base * 1000)
                    if (int(row["frame_0based"]) != i or int(row["pts_ms"]) != pts
                            or hashlib.sha256(p).hexdigest() != row["sha256"]):
                        raise ValueError(f"CSV/packet mismatch at {i}")
                    gray = cv2.imdecode(np.frombuffer(p, np.uint8), cv2.IMREAD_GRAYSCALE)
                    if gray is None:
                        raise ValueError(f"bad MJPEG frame at {i}")
                    yield i, pts * 1_000_000, gray
            return
        first = None
        for i, frame in enumerate(container.decode(video=0)):
            timestamp = round(frame.pts * frame.time_base * 1_000_000_000)
            if first is None:
                first = timestamp
            gray = cv2.cvtColor(frame.to_ndarray(format="bgr24"), cv2.COLOR_BGR2GRAY)
            if rotate:
                gray = cv2.rotate(gray, cv2.ROTATE_180)
            yield i, timestamp - first, gray


def _errors(mark, result):
    """Compare the overlapping stripe midpoints and axes, modulo 180 degrees."""
    width, *coords = mark
    errors = []
    for x, y, u, v in np.reshape(coords, (-1, 4)):
        slope = (u - x) / (v - y)
        best = None
        for a, b, c, d in result.segments:
            lower, upper = max(y, min(b, d)), min(v, max(b, d))
            if upper <= lower:
                continue
            middle = (lower + upper) / 2
            observed = (c - a) / (d - b)
            delta = a + observed * (middle - b) - x - slope * (middle - y)
            distance = float(abs(delta) / math.hypot(1, slope))
            angle = abs(math.degrees(math.atan(observed) - math.atan(slope)))
            if best is None or distance < best[0]:
                best = distance, min(angle, 180 - angle), distance / width
        errors.append(best)
    return errors


def _stats(values):
    if not values:
        return None
    levels = (50, 95, 99, 100)
    return {str(p): round(float(v), 4) for p, v in zip(levels, np.percentile(values, levels))}


def _summary(rows, marks, clips, split, times):
    """Use source time for rates and outages. Never count decimated frames as negatives."""
    selected = [r for r in rows if r["split"] == split]
    labelled = [m for m in marks if m["split"] == split]
    positive = [r for r in selected if r["visible"]]
    errors = [e for m in labelled for e in m["errors"]]
    hits = [e for e in errors if e is not None]
    span = sum(times[b] - times[a] for a, b, part, _, _ in clips if part == split)
    visible_span = sum(times[b] - times[a] for a, b, part, yes, _ in clips if part == split and yes)
    n = sum(b - a for a, b, part, _, _ in clips if part == split)
    reacquired = {}
    for i, (a, _, part, visible, scene) in enumerate(clips):
        if part == split and visible and i and not clips[i - 1][3]:
            end = next((c[0] for c in clips[i:] if c[2] != part or not c[3]), len(times) - 1)
            first = next((r for r in positive if r["hit"] and a <= r["frame"] < end), None)
            reacquired[scene] = round((first["t_ns"] - times[a]) / 1e6, 2) if first else None
    # Only compare consecutive detections within the same uninterrupted labelled run.
    gaps, run, longest, prev = [], 0, 0, None
    for row in rows:
        if row["split"] != split or not row["visible"]:
            prev, run = None, 0
        elif row["hit"]:
            if prev is not None:
                gaps.append((row["t_ns"] - prev) / 1e6)
            prev, run = row["t_ns"], 0
        else:
            run += 1
            longest = max(longest, run)
    return {
        "input": n, "processed": len(selected), "visible": len(positive),
        "observed_hz": round(sum(r["hit"] for r in positive) * 1e9 / visible_span, 3),
        "empty_hz": round((len(selected) - len(positive)) * 1e9 / (span - visible_span), 3),
        "miss": sum(not r["hit"] for r in positive),
        "wrong_target": sum(r["valid"] and not r["hit"] for r in positive),
        "false_alarm": sum(r["valid"] and not r["visible"] for r in selected),
        "longest_consecutive_miss": longest, "detection_gap_ms": _stats(gaps),
        "reacquisition_ms": reacquired,
        "spans": len(errors), "matched_spans": len(hits),
        "off_tape_spans": sum(e[2] > .5 for e in hits),
        "position_px": _stats([e[0] for e in hits]),
        "heading_deg": _stats([e[1] for e in hits]),
        "position_tape_widths": _stats([e[2] for e in hits]),
        "off_roi_hits": sum(m["displaced_hit"] is True for m in labelled),
        "off_roi_trials": sum(m["displaced_hit"] is not None for m in labelled),
        "thread_cpu_pct": round(sum(r["cpu_ns"] for r in selected) / span * 100, 3),
        "preprocess_ms": _stats([r["preprocess_ms"] for r in selected]),
        "detect_ms": _stats([r["detect_ms"] for r in selected]),
        "total_ms": _stats([r["total_ms"] for r in selected]),
        "roi": sum(r["roi"] for r in selected), "fallback": sum(r["fallback"] for r in selected),
        "assisted": sum(r["assisted"] for r in selected),
        "reasons": dict(Counter(r["reason"] for r in selected)),
        "misses_by_scene": dict(Counter(r["scene"] for r in positive if not r["hit"])),
    }


_COLD = None, (0., -1.), Track()


def _advance(result, prior, temporal):
    """Without odometry, hold a recent measured pixel location without extrapolating speed."""
    point, axis, track = prior
    if not result.valid:
        return prior if temporal and track.at(result.stamp_ns) else _COLD
    if not temporal:
        a, b, c, d = result.segments[0]
        return ((a + c) / 2, (b + d) / 2), (0., -1.), Track()
    a, b, c, d = max(result.segments, key=lambda s: math.dist(s[:2], s[2:]))
    center = (a + c) / 2, (b + d) / 2
    length = math.hypot(c - a, d - b)
    if point:
        shift = (center[0] - point[0]) * axis[1] - (center[1] - point[1]) * axis[0]
        if abs(shift) > 2 * result.width_px:
            track = Track()
    updated = track.observe(result)
    # A short fragment, or a choice made using the prior, cannot steer the heading.
    if updated is not track and abs(c - a) < .25 * length:
        axis = ((c - a) / length, (d - b) / length)
    elif not updated.at(result.stamp_ns):
        axis = (0., -1.)
    return center, axis, updated


def _replay(name, path, labels, profiles, output, pictures):
    """No odometry here. Use only recent measured image centres and directions."""
    detectors = {k: Detector(*_PROFILES[k][:2]) for k in profiles}
    records = {k: [] for k in profiles}
    measures = {k: [] for k in profiles}
    predictions, slots = {}, {}
    clips = labels["clips"]
    xmin, xmax = labels["corridor"]
    frames = []
    for start, stop, part, visible, scene in clips:
        if start != len(frames) or stop <= start:
            raise ValueError(f"invalid clip boundary at {start}")
        frames.extend([(part, visible, scene)] * (stop - start))
    timestamps = []
    for i, stamp, gray in _frames(path, labels["rotate"]):
        if timestamps and timestamps[-1] >= stamp:
            raise ValueError(f"nonmonotonic timestamp at {i}")
        timestamps.append(stamp)
        split, visible, scene = frames[i]
        if i == 0:
            for detector in detectors.values():
                for _ in range(5):
                    detector.detect(gray, stamp)
        if i and frames[i - 1][0] != split:
            predictions.clear()
        mark = labels["marks"].get(i)
        for key, detector in detectors.items():
            rate = _PROFILES[key][2]
            # Same integer period as the UVC capture scheduler. A late frame
            # advances once across any number of missed periods.
            slot = stamp // round(1_000_000_000 / rate) if rate else i
            due = slots.get(key) != slot
            example = pictures and key == "default" and i in labels["examples"]
            if not due and not mark and not example:
                continue
            start = time.perf_counter_ns()
            cpu = time.thread_time_ns()
            prior = predictions.get(key, _COLD)
            point, axis, track = prior
            result = detector.detect(gray, stamp, prediction=point, direction=axis, track=track)
            if due:
                predictions[key] = _advance(result, prior, key != "spatial")
            cpu = time.thread_time_ns() - cpu
            elapsed_ms = (time.perf_counter_ns() - start) / 1e6
            hit = visible and result.valid and all(
                xmin <= (p[0] + p[2]) / 2 <= xmax for p in result.segments)
            if hit and mark:
                hit = any(e and e[2] < .5 for e in _errors(mark, result))
            if due:
                slots[key] = slot
                records[key].append({
                    "frame": i, "t_ns": stamp, "split": split, "scene": scene, "visible": visible,
                    "valid": result.valid, "hit": hit, "quality": result.quality, "reason": result.reason,
                    "segments": result.segments, "width_px": result.width_px,
                    "track_confidence": track.at(stamp), "assisted": result.assisted,
                    "roi": result.used_roi, "fallback": result.fallback, "cpu_ns": cpu,
                    "preprocess_ms": result.preprocess_ms, "detect_ms": result.detect_ms,
                    "total_ms": elapsed_ms,
                })
            # Unscheduled keyframes are measured without feeding them back into playback.
            if mark:
                recovered = None
                if detector.use_roi:
                    off = detector.detect(gray, stamp, prediction=(gray.shape[1] * .1, gray.shape[0] * .5))
                    recovered = off.fallback and any(e and e[2] < .5 for e in _errors(mark, off))
                measures[key].append({"frame": i, "split": split, "errors": _errors(mark, result),
                                      "displaced_hit": recovered})
            if example or (pictures and key == "default" and due and (visible or result.valid) and not hit):
                image = overlay(gray, result)
                if mark:
                    for x, y, u, v in np.rint(np.reshape(mark[1:], (-1, 4))).astype(int):
                        cv2.line(image, (x, y), (u, v), (230, 50, 180), 1, cv2.LINE_AA)
                cv2.imwrite(str(output / f"{name}-{i:04d}.jpg"), image)
    if len(timestamps) != len(frames):
        raise ValueError(f"{name} does not match annotation length")
    timestamps.append(timestamps[-1] + timestamps[-1] - timestamps[-2])
    summaries = {}
    for key in profiles:
        result = {part: _summary(records[key], measures[key], clips, part, timestamps)
                  for part in ("tune", "check")}
        summaries[key] = result
        with (output / f"{name}-{key}.jsonl").open("w") as fh:
            for r in records[key]:
                print(json.dumps(r), file=fh)
        (output / f"{name}-{key}-marks.json").write_text(json.dumps(measures[key], indent=2))
        check = result["check"]
        print(name, key, f"miss {check['miss']}/{check['visible']} (wrong {check['wrong_target']})",
              f"false {check['false_alarm']}/{check['processed']-check['visible']}",
              f"cpu {check['thread_cpu_pct']}%", flush=True)
    return summaries


def main():
    """Run only the requested archive and configuration matrix."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flight", type=Path, help="flight.mkv next to flight-frames.csv")
    parser.add_argument("--assets", type=Path, default=Path("assets"))
    parser.add_argument("--sources", nargs="+", choices=("line1", "line2", "line3", "line4", "flight"),
                        default=["line1", "line2", "line3", "line4", "flight"])
    parser.add_argument("--profiles", nargs="+", choices=tuple(_PROFILES), default=list(_PROFILES))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--overlay", action="store_true", help="save default examples and mistakes")
    args = parser.parse_args()
    if "flight" in args.sources and args.flight is None:
        parser.error("--flight is required for the downcam archive")
    args.out.mkdir(exist_ok=True, parents=True)
    labels = yaml.safe_load(Path(__file__).with_name("labels.yaml").read_text())
    cv2.setNumThreads(1)
    results = {"opencv": cv2.__version__, "pyav": av.__version__, "sha256": {},
               "profiles": {k: _PROFILES[k] for k in args.profiles}}
    for name in args.sources:
        path = args.flight if name == "flight" else args.assets / f"{name}.mp4"
        with path.open("rb") as stream:
            results["sha256"][name] = hashlib.file_digest(stream, "sha256").hexdigest()
        results[name] = _replay(name, path, labels[name], args.profiles, args.out, args.overlay)
        (args.out / "summary.json").write_text(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
