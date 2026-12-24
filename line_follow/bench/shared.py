"""Repeatable MJPEG comparison with the disconnected production 100 Hz consumer.

No ROS node or vehicle connection. Timing excludes startup. The private
replay socket never accepts a device path.
"""
import argparse
from contextlib import ExitStack, closing
import csv
from dataclasses import replace
import json
import os
from pathlib import Path
import socket
import threading
import time

import cv2
import numpy as np
import psutil
import _correction_native as native

from correction_service.config import load_config
from correction_service.detector import AprilTagDetector
from correction_service.shared_camera import Frame, Reader, Source, _address, serve
from correction_service.tag_watch import WATCH_HZ, WATCH_SCALE, visible
from .measure import launch, stats
from .play import Replay

# Use the same deterministic workload on machines with no recorded packets.
PROFILE = Path("config/aircraft/uav002/correction")
CASES = ("line", "tag", "shared-line", "shared-watch", "shared-tag", "shared-all")
# Compare identical vision workloads, including an idle recorder in the baseline.
AUTO_CASES = ("shared-idle", "shared-record")


def synthesize(folder):
    """Include a tape, textured background and moving target at full resolution."""
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    grid = draw(dictionary, 1, 152)
    rng = np.random.default_rng(41)
    index = []
    folder.mkdir()
    with (folder / "packets.mjpg").open("xb") as file:
        for i in range(24):
            image = rng.normal(192, 6, (1200, 1920)).astype(np.uint8)
            image[30:-30, 943:958] = 20
            y = 400 + 6 * i
            image[y:y + 152, 1120:1272] = grid
            packet = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])[1]
            index.append(["line", i, round(1000 * i / 60), file.tell(), len(packet)])
            file.write(packet)
    (folder / "index.json").write_text(json.dumps(index))


def capture(source, replay):
    """Replace the kernel source only, leaving the fan-out and slot selection intact."""
    while not source.done.is_set():
        mono, _, seq, jpeg = replay.latest()
        stamp = time.time_ns() - (time.monotonic_ns() - mono)
        source.offer(Frame(seq, mono, stamp, jpeg), (seq + 1, 0, 0))


def consume(role, profile, reader, stop, rows, movie):
    """Run the same ID-only decoder, formal pose solver or original JPEG muxer."""
    detector = native.Detector(WATCH_SCALE, False) if role == "watch" else (
        AprilTagDetector(profile.intrinsics, profile.detection)
    )
    tags = {1: profile.tags[1]}
    limit = native.CaptureRateLimiter(profile.detection.processing_rate_hz)
    while not stop.is_set():
        item = reader.latest()
        if item is None:
            continue
        if role == "tag-direct":
            mono, _, seq, jpeg = item
            if not limit.accept(mono):
                continue
            stamp = time.time_ns() - (time.monotonic_ns() - mono)
            hit = bool(detector.detect_compressed(jpeg, tags).detections)
        else:
            seq, stamp = item.sequence, item.stamp_ns
            if role == "watch":
                hit = visible(detector, item.gray, 1)
            elif role == "record":
                movie.write(stamp, item.jpeg)
                hit = bool(item.jpeg)
            elif role == "slow":
                # Deliberately miss most of the selections on this client only.
                time.sleep(.22)
                hit = True
            else:
                hit = bool(detector.detect(item.gray, tags).detections)
        rows.append((stamp, time.time_ns(), seq, hit))


def usage():
    """Account for the harness, C++ consumer and vision process on a single-core basis."""
    proc = psutil.Process()
    total = rss = written = 0
    for process in [proc] + proc.children(recursive=True):
        times = process.cpu_times()
        total += times.user + times.system
        rss += process.memory_info().rss
        written += process.io_counters().write_bytes
    return total, rss / 2**20, written


def recording_trace(folder):
    """Read completed frame timings from the recorder without instrumenting its hot path."""
    paths = list(folder.rglob("frames.csv"))
    if len(paths) != 1:
        raise RuntimeError(f"Expected one recording, found {len(paths)} in {folder}")
    rows = []
    with paths[0].open() as file:
        for frame in csv.DictReader(file):
            stamp = int(frame["stamp_ns"])
            ready = stamp + round(float(frame["age_ms"]) * 1e6)
            rows.append((stamp, ready, int(frame["sequence"]), True))
    return rows


def measure(case, args):
    """Use the same full-resolution stream, rate and line controls across cases."""
    folder = args.output / case
    folder.mkdir()
    profile = load_config(PROFILE)
    profile = replace(profile, camera=replace(profile.camera, device=f"replay-{os.getpid()}"))
    packets = args.output / "images"
    index = json.loads((packets / "index.json").read_text())
    options = ["--scene", "line", "--images", str(packets)]
    program = Path("line_follow/bench/input.sh").resolve()
    tasks = []
    traces = {}
    stop = threading.Event()
    recorder = None
    with ExitStack() as stack:
        file = stack.enter_context((packets / "packets.mjpg").open("rb"))
        replay = Replay(file.fileno(), index, "line", "60")
        if case.startswith("shared-"):
            server = stack.enter_context(socket.socket(socket.AF_UNIX))
            server.bind(_address(profile))
            server.listen()
            source = Source(profile)
            source.capture = lambda: capture(source, replay)
            thread = threading.Thread(target=serve, args=(server, source))
            thread.start()
            stack.callback(thread.join)
            options += ["--shared-replay", str(os.getpid())]
        if case in AUTO_CASES:
            from video_service.downcam_recorder import Recorder
            from video_service.downcam_store import DowncamStore

            store = DowncamStore(folder / "auto", PROFILE.parent.name)
            store.configure({"enabled": case == "shared-record"})
            recorder = stack.enter_context(closing(Recorder(store, profile)))
            recorder.landed_state(2)  # Local IN_AIR input only. No MAVROS or vehicle link.
            recorder.start()
        for role in {
            "tag": ["tag-direct"],
            "shared-watch": ["watch"],
            "shared-tag": ["tag"],
            "shared-idle": ["watch", "tag"],
            "shared-record": ["watch", "tag"],
            "shared-all": ["watch", "tag", "record", "slow"],
        }.get(case, []):
            reader = replay
            if role != "tag-direct":
                hz = 0. if role == "record" else WATCH_HZ if role == "watch" else profile.detection.processing_rate_hz
                reader = stack.enter_context(closing(Reader(
                    profile, hz=hz, gray=role != "record", jpeg=role == "record",
                )))
            traces[role] = []
            movie = None
            if role == "record":
                from scripts.diagnostics.record_downcam import Video
                movie = stack.enter_context(closing(Video(folder, profile.camera)))
            task = threading.Thread(target=consume, args=(role, profile, reader, stop, traces[role], movie))
            tasks.append(task)
            task.start()
        command = [str(args.consumer), str(program) if case != "tag" else "", str(folder), *options]
        stack.enter_context(launch(folder, "line", command))
        for task in tasks:
            stack.callback(task.join)
        stack.callback(stop.set)
        time.sleep(1.)
        start = time.time_ns()
        before, rss, initial_written = usage()
        while time.time_ns() - start < args.seconds * 1e9:
            time.sleep(.2)
            if recorder is not None:
                recorder.landed_state(2)
            after, memory, written = usage()
            rss = max(memory, rss)
        end = time.time_ns()
        if any(not task.is_alive() for task in tasks):
            raise RuntimeError("A camera consumer failed")
    duration = (end - start) * 1e-9
    with (folder / "consume.csv").open() as file:
        ticks = [int(row["used"]) for row in csv.DictReader(file) if start <= int(row["used"]) < end]
    result = dict(cpu_pct=round(100 * (after - before) / duration, 2), rss_mib=round(rss, 1),
                  write_mib_s=round((written - initial_written) / 2**20 / duration, 3),
                  abs_jitter_ms=stats(abs(np.diff(ticks) * 1e-6 - 10.)))
    if case == "shared-record":
        traces["record"] = recording_trace(folder)
    elif case == "shared-idle" and any(folder.rglob("*.mkv")):
        raise RuntimeError("Disabled recorder wrote video")
    if case != "tag":
        lines = (folder / "frames.jsonl").read_text().splitlines()
        frames = list(map(json.loads, lines))
        traces["line"] = [(f["stamp_ns"], f["ready_ns"], f["seq"], f["geometry"]) for f in frames]
        if not frames:
            raise RuntimeError("No line frames")
        result["dropped"] = frames[-1]["dropped"] - frames[0]["dropped"]
        result["expired"] = frames[-1]["expired"] - frames[0]["expired"]
    for role, rows in traces.items():
        samples = [row for row in rows if start <= row[0] < end]
        if not samples:
            raise RuntimeError(f"No samples for {role}")
        stamps, ready, seq, hit = zip(*samples)
        result[role] = dict(hz=round(len(samples) / duration, 2), hits=sum(map(int, hit)),
                            skipped=seq[-1] - seq[0] + 1 - len(seq),
                            age_ms=stats((np.array(ready) - stamps) * 1e-6))
    print(case, json.dumps(result), flush=True)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("consumer", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=8.)
    parser.add_argument("--auto-recording", action="store_true",
                        help="Compare line + watch + pose with automatic recording off and on")
    options = parser.parse_args()
    options.output = options.output.resolve()
    options.output.mkdir(parents=True)
    cv2.setNumThreads(1)
    synthesize(options.output / "images")
    cases = AUTO_CASES if options.auto_recording else CASES
    results = {case: measure(case, options) for case in cases}
    (options.output / "summary.json").write_text(json.dumps(results, indent=2))
