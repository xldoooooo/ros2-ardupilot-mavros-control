"""Example frame consumer. Mean intensity needs no scene or truth information."""

import json
import time

import numpy as np

from .frames import inputs, result


def observe(frame):
    """Accept only the same data that would be available at deployment."""
    mean = float(np.mean(frame.image))
    return result(
        frame,
        time.time_ns(),
        "brightness",
        {"mean_bgr": mean, "label": f"Mean {mean:.1f}"},
        {"has_synchronized_raw": frame.raw is not None},
        frame.reason,
    )


def replay(recording, output):
    """Write a separate replay result; never change an original experiment."""
    output.parent.mkdir(exist_ok=True, parents=True)
    capture = {r["frame"]: r["t"] for r in recording.streams.get("frames", [])}
    with output.open("x", encoding="utf-8") as stream:
        for frame in inputs(recording):
            row = observe(frame)
            row["source_t"] = capture[frame.frame]
            row["clock"] = "replay_system"
            stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
