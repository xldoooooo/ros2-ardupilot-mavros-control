"""Paced V2 replay and lossless JPEG archiving. All local measurement clocks
are monotonic nanoseconds. Source times and camera schedules stay independent.
"""

import hashlib
import json
import time
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

from ..recording import write_json

# Limit network backlog as well as decoded work. A slow offline renderer may
# finish the entire source, but its wall-clock overrun remains visible.
WINDOW = 12


def _archive(output, row, lens, result):
    """Check the decoded size, then write exactly the bytes received."""
    jpeg, stats = result.result(timeout=60)
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (lens["height"], lens["width"]):
        raise ValueError(f"UE {row['camera_id']} 帧 {row['frame']} 无法解码或尺寸不符")
    name = f"{row['camera_id']}_{row['frame']:06d}.jpg"
    with (output / name).open("xb") as file:
        file.write(jpeg)
    received = stats["ue_received_ns"]
    return dict(row, **stats, status="ok", width=lens["width"], height=lens["height"],
                rectified=lens["output_mode"] == "rectified", path=name, jpeg_bytes=len(jpeg),
                sha256=hashlib.sha256(jpeg).hexdigest(), received_ns=received, saved_ns=time.monotonic_ns(),
                latency_ms=(received - row["due_ns"]) * 1e-6)


def distribution(values):
    """Preserve sparse series and peaks instead of assigning absent measurements a zero."""
    if len(values) == 0:
        return {}
    return dict(zip(("median", "p95", "p99", "max"), np.percentile(values, (50, 95, 99, 100)).tolist()))


def _summary(rows, expected, mux, started, source_span):
    end = max(r["received_ns"] for r in rows)
    summary = {"protocol_version": 2, "session_id": mux.session_id, "rig_hash": mux.rig_hash,
               "layout_hash": mux.layout_hash, "clock": "monotonic_ns", "measurements": "offline_replay",
               "elapsed_s": (end - started) * 1e-9, "source_span_s": source_span * 1e-9, "cameras": {},
               "transport": mux.statistics()}
    for key in mux.cameras:
        series = [r for r in rows if r["camera_id"] == key]
        arrivals = sorted(r["received_ns"] for r in series)
        delivered = len(arrivals)
        summary["cameras"][key] = {
            "expected": expected[key], "received": mux.received.get(key, 0), "decoded": delivered,
            "missing": expected[key] - delivered, "peak": mux.peak[key], "reordered": mux.reordered[key],
            "fps": (delivered - 1) * 1e9 / (arrivals[-1] - arrivals[0]) if delivered >= 2 else None,
            "arrival_gap_ms": distribution(np.diff(arrivals)*1e-6),
            "latency_ms": distribution([r["latency_ms"] for r in series]),
            "roundtrip_ms": distribution([r["ue_roundtrip_ms"] for r in series]),
            "queue_ms": distribution([(r["ue_sent_ns"] - r["due_ns"]) * 1e-6 for r in series]),
            "save_ms": distribution([(r["saved_ns"] - r["received_ns"]) * 1e-6 for r in series])}
    return summary


def deliver(mux, states, output):
    """Submit complete groups on the source clock with simultaneous requests in flight."""
    pending, rows, expected = deque(), [], Counter()
    origin = started = source_start = source_end = None
    with (output / "delivery.jsonl").open("x", encoding="utf-8") as log, ThreadPoolExecutor(
            max_workers=max(3, len(mux.cameras) * 2), thread_name_prefix="jpeg") as workers:
        def retire():
            for job in pending.popleft():
                row = job.result()
                log.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
                rows.append(row)

        for state, payload in states:
            if origin is None:
                source_start = state["source_ns"]
                started = time.monotonic_ns()
                origin = started - source_start
            if source_end is not None and state["source_ns"] < source_end:
                raise ValueError("回放源时间倒退，请另开会话")
            source_end = state["source_ns"]
            if not state["captures"]:
                continue
            if len(pending) >= WINDOW:
                retire()
            remaining = origin + source_end - time.monotonic_ns()
            if remaining > 0:
                time.sleep(remaining * 1e-9)
            replies = mux.submit(state, payload)
            group = []
            for capture in state["captures"]:
                key = capture["camera_id"]
                expected[key] += 1
                row = {k: state[k] for k in ("frame", "t", "pose", "session_id", "rig_hash", "layout_hash",
                                              "source_ns", "rpm", "phase_rad", "plant_source_s") if k in state}
                row.update(capture, due_ns=origin + capture["exposure_ns"],
                           sample_delta_ns=source_end - capture["exposure_ns"])
                group.append(workers.submit(_archive, output, row, mux.cameras[key], replies[key]))
            pending.append(group)
        while pending:
            retire()
    if not rows:
        raise ValueError("所选范围内没有曝光")
    summary = _summary(rows, expected, mux, started, source_end - source_start)
    write_json(output / "delivery.json", summary)
    return summary
