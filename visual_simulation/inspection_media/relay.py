"""Run the production CPU rectifier on a private MJPEG pipe, with no RTSP or hardware."""

import os
import select
import sys
from pathlib import Path
from types import SimpleNamespace

from video_service.relay_calibration import Calibration
from video_service.relay_cpu import run_cpu

from .gimbal import FPS

if __name__ == "__main__":
    # Synthetic frames carry source PTS. Do not substitute a fixed frame rate.
    directory = Path(sys.argv[1])
    # 1080p60 leaves 16.7 ms for MJPEG decoding, remapping and x264 on the relay.
    fast = len(sys.argv) > 2 and float(sys.argv[2]) > 30
    # 12 was fastest for our high-detail 1080p60 MJPEG sample on the i5-12600KF.
    workers = min(len(os.sched_getaffinity(0)), 12 if fast else 4)
    calibration = Calibration(directory / "intrinsics.yaml", "left")
    # Preload the decoder before the first exposure. Start its input timeout only
    # when the private pipe is readable, even after a long simulated pre-flight.
    import av  # noqa: F401

    select.select([sys.stdin], [], [])
    run_cpu(SimpleNamespace(input="pipe:0", output=str(directory / "processing.mp4"),
                            bitrate_value=8_000_000, gop=FPS, chroma_location="left",
                            cpu_threads=workers, progress=directory / "relay.progress", duration=None,
                            frames=None), calibration)
