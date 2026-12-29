#!/usr/bin/env python3
"""Record UQ212 video during straight flight and Tag calibration on uav003."""

import argparse
from contextlib import closing
from datetime import datetime
from fractions import Fraction
import os
from pathlib import Path
import shutil
import signal
import socket
import sys
from threading import Event
import time

# Use the local aircraft selector and the same source package as the deployed service.
ROOT = Path(__file__).resolve().parents[2]
# Match runtime_camera_pythonpath even when another workspace was sourced last.
NATIVE_SITE = ROOT / "install/correction_native/lib" / ("python%d.%d" % sys.version_info[:2]) / "site-packages"
sys.path[:0] = [str(ROOT / "correction_service"), str(NATIVE_SITE), str(ROOT)]
from project_configuration import config_dir
from correction_service.config import load_camera_profile

RESERVE = 10 * 1024**3  # Keep room for flight and system logs.
SEGMENT_MS = 30_000  # Bound the amount of video exposed to a power loss.
TIME_BASE = Fraction(1, 1000)  # Matroska timestamps are in milliseconds.


class Video:
    """Mux original JPEGs with their actual acquisition times."""

    def __init__(self, folder, camera):
        """Create segments lazily so a missing camera never yields an empty movie."""
        self.folder = folder
        self.camera = camera
        self.movie = None
        self.start = None
        self.last = -1
        self.count = self.segment = 0

    def new_segment(self, stamp):
        """Start a separately playable MKV at the next frame."""
        import av

        self.close()
        stem = f"down_{self.segment:05d}"
        self.segment += 1
        self.start = stamp
        self.movie = av.open(str(self.folder / f"{stem}.mkv"), "w",
                             options={"cluster_time_limit": "1000"})
        self.stream = self.movie.add_stream("mjpeg", rate=self.camera.fps)
        # PyAV opens the codec context for the muxer even when copying packets.
        self.stream.pix_fmt = "yuvj422p"
        self.stream.width, self.stream.height = self.camera.width, self.camera.height
        self.stream.time_base = TIME_BASE

    def write(self, stamp, jpeg):
        """Preserve time differences even when the disk or camera skips frames."""
        import av

        if self.start is None or stamp - self.start >= SEGMENT_MS * 1_000_000:
            self.new_segment(stamp)
        pts = round((stamp - self.start) / 1_000_000)
        packet = av.Packet(jpeg)
        packet.stream = self.stream
        packet.time_base = TIME_BASE
        packet.pts = packet.dts = pts
        packet.is_keyframe = True
        self.movie.mux(packet)
        self.last = stamp
        self.count += 1

    def close(self):
        """Finish the last Matroska index on normal stop."""
        if self.movie is not None:
            self.movie.close()
            self.movie = None


def record(folder, config, duration, stop):
    """Mux original JPEGs. A slow disk skips frames on this connection only."""
    from correction_service.shared_camera import Reader

    start = check = notice = time.monotonic()
    last_sequence = None
    skipped = 0
    reader = None
    with closing(Video(folder, config.camera)) as video:
        try:
            while not stop.is_set():
                try:
                    if reader is None:
                        reader = Reader(config, gray=False, jpeg=True)
                    frame = reader.latest()
                except ConnectionError as exc:
                    # The unit that launched the capture process may have stopped.
                    if reader is not None:
                        reader.close()
                        reader = None
                    last_sequence = None
                    print(f"共享采集连接中断，等待重连：{exc}", flush=True)
                    stop.wait(1.)
                    frame = None
                if frame is not None and frame.stamp_ns > video.last:
                    if last_sequence is not None:
                        skipped += max(0, frame.sequence - last_sequence - 1)
                    last_sequence = frame.sequence
                    video.write(frame.stamp_ns, frame.jpeg)
                now = time.monotonic()
                if now >= check:
                    check = now + 1
                    if now - start >= duration or (folder / "STOP").exists():
                        break
                    if shutil.disk_usage(folder).free < RESERVE:
                        print("剩余空间不足 10 GiB，结束采集", flush=True)
                        return 1
                if now >= notice:
                    notice = now + 5
                    age = f"{(time.time_ns() - video.last) / 1e9:.2f}s" if video.count else "未收到"
                    print(f"共享采集 {video.count} 帧，序号间隔丢失 {skipped} 帧，末帧距今 {age}", flush=True)
        finally:
            if reader is not None:
                reader.close()
    print(f"采集结束 {folder}，共享采集 {video.count} 帧", flush=True)
    return int(not video.count)


def main():
    """Only an explicit invocation on uav003 can open the down camera."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path.home() / "recordings" / "downcam")
    parser.add_argument("--duration", type=int, default=3600, help="Maximum seconds")
    parser.add_argument("--check", action="store_true", help="Check prerequisites without capture")
    args = parser.parse_args()
    aircraft = config_dir()
    if aircraft.name != "uav003" or args.duration <= 0:
        parser.error("仅用于 uav003，录制时长必须为正整数")
    config = load_camera_profile(aircraft / "correction")
    try:
        import av
        from correction_service.shared_camera import Reader
    except ImportError as exc:
        parser.error(f"请检查项目 PyAV 及原生采集环境：{exc}")
    if not os.access(config.camera.device, os.R_OK | os.W_OK):
        parser.error("请检查下视相机设备权限")
    if not shutil.which("v4l2-ctl"):
        parser.error("需要 v4l2-ctl 核对下视镜头")
    lock = socket.socket(socket.AF_UNIX)
    try:
        lock.bind(b"\0downcam-uav003-recorder")
    except OSError as exc:
        parser.error(f"已有录制进程或无法取得本机锁：{exc}")
    if args.check:
        print(f"uav003 {config.camera.device}，共享采集依赖与设备权限就绪")
        lock.close()
        return 0
    os.umask(0o077)
    folder = args.output.expanduser().resolve() / datetime.now().strftime("%Y%m%d-%H%M%S")
    folder.mkdir(parents=True)
    if shutil.disk_usage(folder).free < RESERVE:
        parser.error("剩余空间不足 10 GiB")
    print(f"本次采集目录 {folder}", flush=True)
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    try:
        with lock:
            return record(folder, config, args.duration, stop)
    except (OSError, RuntimeError) as exc:
        print(f"下视录像停止：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
