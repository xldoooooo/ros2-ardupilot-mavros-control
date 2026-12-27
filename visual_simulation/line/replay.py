"""Reproduce vision from the delivered socket packets and original compressed images.

No ROS, camera or compiled extension is needed. The platform's BGR decoder would
round MJPEG pixels differently from production grayscale decode.
"""

import argparse
import json
from collections import Counter
from pathlib import Path

from line_follow.worker import FRAME_AGE_NS

from ..frames import read_results
from ..inspection_media.volume_io import read_jpeg
from ..recording import Recording
from .collect import trace
from .ros_input import observe, pipeline

# Wall times are measurements. Match the outputs, support and state decisions.
EVIDENCE = ("sync", "delta_ms", "valid", "quality", "roi", "fallback", "segments", "width_px",
            "track_confidence", "assisted")


def verify(record):
    """Replay actual delivery order including task fences and controller-confirmed history."""
    base = record.path
    frames = {row["stamp_ns"]: row for row in record.streams["frames"]}
    rows = read_results(record, base / "line.jsonl")
    results = {row["stamp_ns"]: row for row in rows}
    if not rows or len(results) != len(rows) or len(rows) != record.manifest["line_counts"]["images"]:
        raise ValueError("巡线输出缺失或时间戳重复")
    counts = Counter()
    reasons = Counter()
    state = vision = None
    for row in trace(base / "logs/line-input.jsonl"):
        if row.get("event") == "open":
            counts["opens"] += 1
            vision = pipeline(record.manifest["calibration"], record.manifest.get("line_settings"))
            state = None
        elif "event" in row:
            state = vision = None
        elif "state" in row:
            state = row["state"]
            vision.estimator.push(state)
            counts["states"] += 1
            counts["seeds"] += int("seed" in state)
        else:
            stamp = row["stamp_ns"]
            frame = frames[stamp]
            result = results.pop(stamp, None)
            if not result or result["output_ns"] != row["ready_ns"] or state is None:
                raise ValueError(f"复放帧 {frame['frame']} 缺少对应状态或唯一输出")
            if "reply" not in row:
                # Reject stale images before decode, exactly as in the live subscriber.
                if (
                    0 <= row["ready_ns"] - stamp <= FRAME_AGE_NS
                    or row["reason"] != "图像过期或时钟异常"
                    or row["sent"]
                    or result["valid"]
                    or result["estimate"]["geometry"] is not None
                    or result["reason"] != row["reason"]
                ):
                    raise ValueError(f"复放帧 {frame['frame']} 的过期判断不一致")
                counts["skipped"] += 1
                reasons[row["reason"]] += 1
                continue
            if not Path(frame["path"]).is_relative_to("frames") or frame["encoding"] != "jpeg":
                raise ValueError("需要同一记录的原始 MJPEG")
            reply, metrics = observe(vision, state, read_jpeg(base, frame), stamp)
            # JSON maps tuples from the detector to lists.
            metrics = json.loads(json.dumps(metrics, allow_nan=False))
            same = all(metrics.get(k) == row["metrics"].get(k) for k in EVIDENCE)
            estimate = result["estimate"]
            if (
                not same
                or reply != row["reply"]
                or result["reason"] != reply["reason"]
                or result["valid"] != ("geometry" in reply and row["sent"])
                or result["quality"] != metrics.get("quality", 0.0)
                or estimate["geometry"] != reply.get("geometry")
                or estimate["segments"] != metrics.get("segments", [])
            ):
                raise ValueError(f"复放帧 {frame['frame']} 的几何、历史或无效原因不一致")
            counts["matched"] += 1
            counts["proposals"] += int("geometry" in reply)
            reasons[reply["reason"]] += 1
    if results:
        raise ValueError("记录没有可复放的巡线输入或输入输出数量不匹配")
    return dict(counts, reasons=dict(reasons))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, nargs="+")
    for path in parser.parse_args().records:
        print(json.dumps({"record": path.name, **verify(Recording(path))}, ensure_ascii=False))


if __name__ == "__main__":
    main()
