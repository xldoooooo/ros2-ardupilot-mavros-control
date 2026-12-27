"""Deliver Feed's original JPEGs through the production local downcam protocol.

The only producer is Feed. No capture subprocess, hardware fallback or media
server is started. Every reader sees a non-device address unique to this run.
"""

import socket
import sys
import threading
import time
from dataclasses import replace
from inspect import getfile
from pathlib import Path

import numpy as np
from correction_service.config import load_camera_profile
from correction_service.shared_camera import Frame, Source, _address

from ..recording import sha256
from .isolation import workspace


def virtual_profile(profile):
    """A failed connection must never start shared_camera's /dev/ capture path."""
    if profile.camera.device != "/dev/visual_simulation_no_uvc":
        raise ValueError("只允许本会话生成的虚拟下视档案")
    address = str(Path(profile.config_dir).resolve() / "virtual-downcam")
    if address.startswith("/dev/"):
        raise ValueError("虚拟下视地址不能是设备文件")
    return replace(profile, camera=replace(profile.camera, device=address))


class SharedCamera:
    """Reuse Source.serve and the normal flight recorder inside the private ROS graph."""

    def __init__(self, rec, node):
        from .isolation import check_namespace

        check_namespace()
        self.rec = rec
        self.profile = virtual_profile(load_camera_profile(rec.path / "config/correction"))
        self.source = Source(self.profile)
        self.listener = socket.socket(socket.AF_UNIX)
        self.listener.bind(_address(self.profile))
        self.listener.listen()
        self.listener.settimeout(.1)
        self.readers = 0
        self._lock = threading.Lock()
        self.worker = threading.Thread(target=self._serve, daemon=True)
        self.worker.start()
        self.received = self.missing = self.last = 0
        self.recorder = None
        self.previous = None
        self._record(node)

    def _serve(self):
        """A slow reader waits only on its own connection. Never call Source.capture."""
        while not self.source.done.is_set():
            try:
                sock, _ = self.listener.accept()
            except TimeoutError:
                continue
            with self._lock:
                self.readers += 1
            threading.Thread(target=self._serve_reader, args=(sock,), daemon=True).start()

    def _serve_reader(self, sock):
        """Keep the virtual source live through the last shared camera or recorder lease."""
        try:
            self.source.serve(sock)
        finally:
            with self._lock:
                self.readers -= 1

    def _record(self, node):
        """Drive keepalive and optional MJPEG muxing from actual SITL landed state."""
        from mavros_msgs.msg import ExtendedState
        from rclpy.qos import qos_profile_sensor_data

        # The diagnostics Video module adjusts sys.path for direct execution.
        # Preserve the isolated overlay for the controller imported by Mission.
        paths = sys.path[:]
        try:
            sys.path.insert(0, str(workspace()))
            from video_service.downcam_recorder import Recorder, Video
            from video_service.downcam_store import DowncamStore

            self.rec.update(shared_sources={
                str(Path(getfile(cls)).resolve()): sha256(getfile(cls))
                for cls in (Source, Recorder, DowncamStore, Video)
            })
            store = DowncamStore(self.rec.path / "downcam", "simulation")
            store.configure({"enabled": self.rec.manifest["experiment"]["shared_recording"], "cleanup": False})
            self.recorder = Recorder(store, self.profile)
            node.create_subscription(ExtendedState, "/mavros/extended_state", self._flight, qos_profile_sensor_data)
            self.recorder.start()
        except (ImportError, OSError, ValueError) as exc:
            self.recorder = None
            self.rec.event("downcam_error", f"下视保活和录像不可用，其他图像读者继续工作：{exc}")
        finally:
            sys.path[:] = paths

    def _flight(self, msg):
        """Record actual held, recording and failure transitions independently of the task."""
        if self.source.done.is_set() or self.recorder is None:
            return
        self.recorder.landed_state(msg.landed_state)
        status = self.recorder.status()
        current = status["camera_held"], status["state"], status["error"]
        if current != self.previous:
            self.previous = current
            self.rec.event("downcam", status["error"] or status["state"], **status)

    def offer(self, row, data, *, gray=None):
        """Use physical exposure for cadence, retaining any separate injected timestamp bias."""
        seq = row["frame"]
        if seq <= self.last:
            self.rec.event("downcam_stale", "共享下视丢弃迟到帧", frame=seq)
            return False
        if gray is not None:
            # Source sends a predecoded frame directly as packed mono8 bytes.
            cfg = self.profile.camera
            if gray.dtype != np.uint8 or gray.shape != (cfg.height, cfg.width):
                raise ValueError("共享下视灰度格式或尺寸与标定不符")
            gray = np.ascontiguousarray(gray)
            gray.setflags(write=False)
        self.received += 1
        self.missing += seq - self.last - 1
        self.last = seq
        mono = time.monotonic_ns() - (time.time_ns() - row["sample_ns"])
        row["mono_ns"] = mono
        self.source.offer(Frame(seq, mono, row["stamp_ns"], data, gray=gray), (self.received, 0, self.missing))
        return True

    def close(self):
        """Finish muxing before closing the session's shared socket."""
        self.source.done.set()
        if self.recorder is not None:
            self.recorder.close()
        self.worker.join()
        self.listener.close()
        self.rec.update(shared_downcam={"offered": self.received, "sequence_gaps": self.missing})
