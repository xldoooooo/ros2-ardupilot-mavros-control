#!/usr/bin/env python3
"""Record UQ212 video during straight flight and Tag calibration on uav003."""

import argparse
from contextlib import closing, ExitStack
from datetime import datetime
import fcntl
from fractions import Fraction
import os
from pathlib import Path
from queue import Empty, Full, Queue
import shutil
import signal
import sys
from threading import Event, Thread
import time

# Use the local aircraft selector and the same source package as the deployed service.
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "correction_service")]
from project_configuration import config_dir
from correction_service.camera_priority import CameraPriority
from correction_service.config import load_config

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
        self.count = self.direct = self.segment = 0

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

    def write(self, stamp, source, jpeg):
        """Use real time differences across handovers rather than interpolated frames."""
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
        self.direct += int(source == "uvc")

    def close(self):
        """Finish the last Matroska index on normal stop."""
        if self.movie is not None:
            self.movie.close()
            self.movie = None


def capture(priority, cfg, stop, frames):
    """Keep disk IO and ROS callbacks out of the camera release path."""
    from _correction_native import UvcCapture

    try:
        while not stop.is_set():
            with priority.video_slot() as allowed:
                if allowed:
                    with closing(UvcCapture(cfg.device, cfg.width, cfg.height, cfg.fps)) as reader:
                        print("直飞段采集 UVC", flush=True)
                        while not stop.is_set() and priority.video_allowed():
                            sample = reader.latest()
                            if sample is not None:
                                mono, _, _, jpeg = sample
                                stamp = time.time_ns() - (time.monotonic_ns() - mono)
                                frames(stamp, "uvc", jpeg)
                    print("已释放下视相机", flush=True)
            while not stop.wait(.05) and not priority.video_allowed():
                pass
    except Exception as error:
        print(f"下视采集异常：{error}", flush=True)


def record(folder, config, duration, stop):
    """Save a bounded stream until signal, STOP file, timeout or low disk space."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CompressedImage

    # A slow disk can drop video but cannot delay the Tag handover.
    pending = Queue(maxsize=16)
    dropped = 0

    def offer(*frame):
        """Never block acquisition on a full queue."""
        nonlocal dropped
        try:
            pending.put_nowait(frame)
        except Full:
            dropped += 1

    def tag_frame(msg):
        """Use the same stamped JPEG as the calibration detector."""
        stamp = msg.header.stamp
        offer(stamp.sec * 10**9 + stamp.nanosec, "tag", bytes(msg.data))

    with ExitStack() as stack:
        priority = stack.enter_context(closing(CameraPriority(config.logging.directory)))
        fcntl.flock(priority.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        priority.video_allowed()
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("downcam_recorder")
        stack.callback(node.destroy_node)
        node.create_subscription(CompressedImage, config.topics["camera_image"] + "/compressed",
                                 tag_frame, qos_profile_sensor_data)
        video = stack.enter_context(closing(Video(folder, config.camera)))
        thread = Thread(target=capture, args=(priority, config.camera, stop, offer))
        thread.start()
        stack.callback(thread.join)
        stack.callback(stop.set)
        start = check = notice = time.monotonic()
        failed = False
        while not stop.is_set() and thread.is_alive():
            rclpy.spin_once(node, timeout_sec=.01 if pending.empty() else 0.)
            try:
                stamp, source, jpeg = pending.get_nowait()
                if stamp <= video.last:
                    dropped += 1
                else:
                    video.write(stamp, source, jpeg)
            except Empty:
                pass
            now = time.monotonic()
            if now >= check:
                check = now + 1
                if now - start >= duration or (folder / "STOP").exists():
                    break
                if shutil.disk_usage(folder).free < RESERVE:
                    print("剩余空间不足 10 GiB，结束采集", flush=True)
                    failed = True
                    break
            if now >= notice:
                notice = now + 5
                age = f"{(time.time_ns() - video.last) / 1e9:.2f}s" if video.count else "未收到"
                print(f"直采 {video.direct} 帧，Tag {video.count - video.direct} 帧，"
                      f"队列或倒序丢弃 {dropped} 帧，末帧距今 {age}", flush=True)
        failed = failed or (not stop.is_set() and not thread.is_alive())
        stop.set()
        thread.join()
        while not pending.empty():
            frame = pending.get_nowait()
            if frame[0] > video.last:
                video.write(*frame)
    print(f"采集结束 {folder}，直采 {video.direct} 帧，Tag {video.count - video.direct} 帧", flush=True)
    return int(failed or not video.direct)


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
    config = load_config(aircraft / "correction")
    if not config.detection.roi_enabled:
        parser.error("当前 Tag 配置未发布 JPEG")
    # Only receive local Tag frames when two planes use the same ROS domain.
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    for key in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER"):
        os.environ.pop(key, None)
    try:
        import av
        from _correction_native import UvcCapture
        import rclpy
    except ImportError as exc:
        parser.error(f"请检查项目 PyAV、ROS 及原生采集环境：{exc}")
    if not os.access(config.camera.device, os.R_OK | os.W_OK):
        parser.error("请检查下视相机设备权限")
    try:
        with closing(CameraPriority(config.logging.directory)) as priority:
            fcntl.flock(priority.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            print(f"uav003 {config.camera.device}，校准服务交接就绪，空闲 {priority.video_allowed()}")
    except BlockingIOError:
        parser.error("已有录制进程")
    except (OSError, RuntimeError) as exc:
        parser.error(str(exc))
    if args.check:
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
    return record(folder, config, args.duration, stop)


if __name__ == "__main__":
    raise SystemExit(main())
