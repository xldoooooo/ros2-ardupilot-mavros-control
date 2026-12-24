"""Benchmark adapter for the same worker, with no flight, ROS or scene inputs."""
import argparse
import json
import os
import time
from contextlib import ExitStack, closing
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
from correction_service.config import load_camera_profile

from line_follow.bench.pack import schedule
from line_follow.camera import Camera
from line_follow.config import load_settings
from line_follow.detector import Detector, overlay
from line_follow.worker import Vision, connected, run
from project_configuration import config_dir


class Replay:
    """Timed packet ring. Advancing the source clock drops all superseded frames."""

    missing = invalid = received = 0

    def __init__(self, storage, index, scene, cadence):
        self.storage = storage
        self.frames, self.periods = schedule(index, scene, cadence)
        self.next_ns = time.monotonic_ns() + self.periods[0]
        self.current = ""

    def latest(self):
        """Return exactly the most recent scheduled packet, even after a decoder stall."""
        while (wait := self.next_ns - time.monotonic_ns()) > 0:
            time.sleep(wait * 1.e-9)
        now = time.monotonic_ns()
        while self.next_ns <= now:
            position = self.received % len(self.frames)
            stamp = self.next_ns
            self.received += 1
            self.next_ns += self.periods[self.received % len(self.frames)]
        self.current, _, _, offset, size = self.frames[position]
        # Read one packet. A growing file mapping would mask a real RSS trend.
        return stamp, now - stamp, self.received - 1, os.pread(self.storage, size, offset)


class Stages(Vision):
    """Keep the same IPC and selection overhead for the stage ablation."""

    def __init__(self, profile, args):
        settings = load_settings(Path("config/aircraft/uav002"))
        super().__init__(profile, settings=settings, detector=Detector(.5, False) if args.baseline else None)
        self.stage = args.stage
        self.slow = args.slow
        self.start = time.monotonic()

    def process(self, image, stamp_ns, state, *, metrics, **kwargs):
        """Isolate decode, or deliberately block the image side for a bounded interval."""
        if self.stage in ("capture", "decode"):
            if self.stage == "decode":
                start = time.monotonic_ns()
                gray = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_GRAYSCALE)
                if gray is None or gray.shape != self.shape:
                    raise ValueError("decode failed")
                metrics["decode_ms"] = (time.monotonic_ns() - start) * 1e-6
            from line_follow.worker import IDENTITY
            return dict({key: state[key] for key in IDENTITY}, stamp_ns=stamp_ns, reason=self.stage)
        metrics["slow"] = self.slow and 20 <= time.monotonic() - self.start < 30
        if metrics["slow"]:
            time.sleep(.18)
        return super().process(image, stamp_ns, state, metrics=metrics, **kwargs)


def preview(gray, detection, metrics):
    """Force overlay and JPEG encoding without publishing or storing any image."""
    start = time.monotonic_ns()
    ok, image = cv2.imencode(".jpg", overlay(gray, detection), [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise RuntimeError("preview failed")
    metrics.update(preview_ms=(time.monotonic_ns() - start) * 1.e-6, bytes=len(image))


def main(sock):
    """Direct the original controller socket to a real camera or verified JPEG packets."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stage", choices=("capture", "decode", "full", "preview"), default="full")
    parser.add_argument("--scene", default="line")
    parser.add_argument("--cadence", choices=("60", "120", "pts", "burst"), default="60")
    parser.add_argument("--baseline", action="store_true")
    parser.add_argument("--slow", action="store_true")
    parser.add_argument("--shared-replay", type=int, help="PID of a local replay server")
    parser.add_argument("--images", type=Path)
    args = parser.parse_args(json.loads(os.environ["LINE_BENCH_ARGS"]))
    path = Path(os.environ["LINE_BENCH_DIR"])
    if args.scene == "camera" and config_dir().name != "uav002":
        raise ValueError("Physical bench requires the refresh aircraft profile")
    profile = load_camera_profile(Path("config/aircraft/uav002/correction"))
    vision = Stages(profile, args)
    with ExitStack() as stack:
        log = stack.enter_context((path / "frames.jsonl").open("x", buffering=1))
        if args.shared_replay:
            # No /dev/ path means a missing replay server can never launch hardware.
            profile = replace(profile, camera=replace(profile.camera, device=f"replay-{args.shared_replay}"))
            reader = stack.enter_context(closing(Camera(profile, vision.settings.processing_rate_hz)))
            since = time.monotonic_ns()
        elif args.scene == "camera":
            reader = stack.enter_context(closing(Camera(
                profile, vision.settings.processing_rate_hz,
                gray=args.stage not in ("capture", "decode"), jpeg=args.stage in ("capture", "decode"),
            )))
            since = time.monotonic_ns()
        else:
            folder = args.images or path.parent / "images"
            file = stack.enter_context((folder / "packets.mjpg").open("rb"))
            since = time.monotonic_ns()
            reader = Replay(file.fileno(), json.loads((folder / "index.json").read_text()),
                            args.scene, args.cadence)
        (path / "vision.maps").write_text(Path("/proc/self/maps").read_text())
        with (path / "input.json").open("x") as metadata:
            json.dump({"args": vars(args), "cv2": cv2.__version__, "start": since,
                           "negotiated": [getattr(reader, "negotiated_num", None),
                                       getattr(reader, "negotiated_den", None)]}, metadata, default=str)
        def trace(row):
            row["scene"] = getattr(reader, "current", "camera")
            print(json.dumps(row, ensure_ascii=False), file=log)
        run(sock, reader, since, vision, trace=trace, preview=preview if args.stage == "preview" else None)


if __name__ == "__main__":
    connected(main)
