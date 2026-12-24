"""Run the production CPU rectifier on a private MJPEG pipe, with no RTSP or hardware."""

import sys
from pathlib import Path
from types import SimpleNamespace

from video_service.relay_calibration import Calibration
from video_service.relay_cpu import run_cpu

from .gimbal import FPS

if __name__ == "__main__":
    # Synthetic frames carry source PTS. Do not substitute a fixed frame rate.
    directory = Path(sys.argv[1])
    run_cpu(SimpleNamespace(input="pipe:0", output=str(directory / "processing.mp4"),
                            bitrate_value=8_000_000, gop=FPS, chroma_location="left",
                            cpu_threads=4, progress=directory / "relay.progress", duration=None,
                            frames=None),
            Calibration(directory / "intrinsics.yaml", "left"))
