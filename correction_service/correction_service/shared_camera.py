"""Demand-driven local MJPEG capture with per-consumer, latest-only reads.

One Linux abstract socket owns one UVC device. Each worker pulls at its own
capture-time cadence. The socket carries pixels only on this host.
"""
from contextlib import closing
from dataclasses import dataclass
import errno
import hashlib
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import _correction_native
from _correction_native import UvcCapture

from .camera_process import LensControls
from .config import load_camera_profile

# Leave the stream open across a short observation -> formal sampling transition.
IDLE_S = 1.
# A stalled UVC descriptor must not hold every reader indefinitely.
STREAM_GAP_NS = 2_000_000_000
# Each connection negotiates its data once. Replies carry a sequence, both
# capture clocks, byte counts, acquisition statistics and any diagnostic length.
_REQUEST = struct.Struct("=32sd??")
_REPLY = struct.Struct("=IqqIIQQQI")
_CREDENTIALS = struct.Struct("=iii")  # Linux SO_PEERCRED: pid, uid, gid.


def _identity(profile):
    """Refuse mixed calibration, dimensions, frame rate or lens controls."""
    cfg = profile.camera
    lens = profile.intrinsics
    values = (cfg.width, cfg.height, cfg.fps, cfg.max_capture_age_ms, tuple(profile.lens_controls.items()),
              lens.camera_matrix.tolist(), lens.distortion.tolist(), profile.t_fcu_camera.tolist())
    return hashlib.sha256(repr(values).encode()).digest()


def _address(profile):
    device = os.path.realpath(profile.camera.device)
    return b"\0downcam-v1-" + hashlib.sha256(os.fsencode(device)).digest()


def _peer(sock):
    _, uid, _ = _CREDENTIALS.unpack(sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, _CREDENTIALS.size))
    if uid != os.getuid():
        raise PermissionError("共享下视相机仅接受同一用户的连接")


def _read(sock, size):
    """A partial response on disconnect is never a frame."""
    data = bytearray(size)
    view = memoryview(data)
    while view:
        received = sock.recv_into(view)
        if not received:
            raise ConnectionError("共享下视采集进程已退出")
        view = view[received:]
    return data


def _connect(profile):
    """The winner of bind() passes its listener to a detached capture process."""
    address = _address(profile)
    for attempt in range(3):
        sock = socket.socket(socket.AF_UNIX)
        sock.settimeout(3.)
        try:
            sock.connect(address)
            _peer(sock)
            return sock
        except ConnectionRefusedError:
            sock.close()
            if attempt == 2 or not profile.camera.device.startswith("/dev/"):
                raise
            if profile.config_dir.parent.name == "simulation":
                raise RuntimeError("仿真档案禁止启动实机下视相机")
        except Exception:
            sock.close()
            raise
        with socket.socket(socket.AF_UNIX) as server:
            try:
                server.bind(address)
            except OSError as exc:
                if exc.errno != errno.EADDRINUSE:
                    raise
                time.sleep(.02)
                continue
            server.listen()
            fd = server.fileno()
            # Manual recorders can import the source via sys.path only. Keep
            # their camera worker on the identical checkout, even outside it.
            package = str(Path(__file__).resolve().parents[1])
            native = str(Path(_correction_native.__file__).resolve().parent)
            env = os.environ.copy()
            env["PYTHONPATH"] = os.pathsep.join((package, native, env.get("PYTHONPATH", "")))
            proc = subprocess.Popen(
                [sys.executable, "-m", "correction_service.shared_camera",
                 str(fd), str(profile.config_dir), _identity(profile).hex()],
                pass_fds=(fd,), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                start_new_session=True, env=env, cwd=package,
            )
            threading.Thread(target=proc.wait, daemon=True).start()


@dataclass
class Frame:
    """Pixels and metadata belong to one immutable acquisition."""
    sequence: int
    mono_ns: int
    stamp_ns: int
    jpeg: bytes
    gray: np.ndarray | None = None


class Reader:
    """Pull the newest frame. Disable both payloads for a metadata-only flight lease."""

    def __init__(self, profile, *, hz=0., gray=True, jpeg=False):
        self.shape = profile.camera.height, profile.camera.width
        self.received = self.invalid = self.missing = 0
        self.sock = _connect(profile)
        try:
            self.sock.sendall(_REQUEST.pack(_identity(profile), hz, gray, jpeg))
        except Exception:
            self.close()
            raise

    def _queued_rejection(self):
        """Only a complete, already queued handshake rejection can explain a failed query."""
        timeout = self.sock.gettimeout()
        self.sock.setblocking(False)
        try:
            seq, mono, stamp, jpeg, pixels, *_, size = _REPLY.unpack(_read(self.sock, _REPLY.size))
            # Source.serve sends at most 240 characters, up to four UTF-8 bytes each.
            if seq or mono or stamp or jpeg or pixels or not 0 < size <= 240 * 4:
                return None
            return _read(self.sock, size).decode()
        finally:
            self.sock.settimeout(timeout)

    def latest(self):
        """The source may reject the handshake and close before the first query."""
        try:
            self.sock.sendall(b"?")
        except BrokenPipeError as exc:
            try:
                rejection = self._queued_rejection()
            except (OSError, UnicodeDecodeError):
                rejection = None
            if rejection:
                raise RuntimeError(rejection) from exc
            raise
        seq, mono, stamp, size, pixels, self.received, self.invalid, self.missing, error = (
            _REPLY.unpack(_read(self.sock, _REPLY.size))
        )
        if error:
            raise RuntimeError(_read(self.sock, error).decode())
        if not mono:
            return None
        if pixels not in (0, self.shape[0] * self.shape[1]):
            raise RuntimeError("下视图像分辨率与标定不一致")
        frame = Frame(seq, mono, stamp, bytes(_read(self.sock, size)) if size else b"")
        if pixels:
            frame.gray = np.frombuffer(_read(self.sock, pixels), np.uint8).reshape(self.shape)
            frame.gray.setflags(write=False)
        return frame

    def close(self):
        self.sock.close()


class Source:
    """One slot shared across connections. Never hold its lock during JPEG decode or IO."""

    def __init__(self, profile):
        self.profile = profile
        self.condition = threading.Condition()
        self.done = threading.Event()
        self.latest = None
        self.error = ""
        self.counts = (0, 0, 0)

    def capture(self):
        """Verify controls after STREAMON. Reject every frame before successful readback."""
        cfg = self.profile.camera
        try:
            if shutil.which("fuser") and subprocess.run(
                ["fuser", cfg.device], capture_output=True, timeout=3., check=False,
            ).returncode == 0:
                raise RuntimeError("下视相机已被其他进程占用")
            with closing(UvcCapture(cfg.device, cfg.width, cfg.height, cfg.fps)) as reader:
                deadline = time.monotonic() + 5.
                while reader.latest() is None:
                    if time.monotonic() > deadline or self.done.is_set():
                        raise RuntimeError("下视相机未交付首帧")
                if self.done.wait(1.):
                    return
                LensControls(cfg, self.profile.lens_controls).apply_lens_controls()
                last = time.monotonic_ns()
                while not self.done.is_set():
                    item = reader.latest()
                    if time.monotonic_ns() - last > STREAM_GAP_NS:
                        raise RuntimeError("下视采集中断，需重新开流")
                    if item is None:
                        continue
                    mono, _, seq, jpeg = item
                    age = time.monotonic_ns() - mono
                    if mono <= last or not 0 <= age <= cfg.max_capture_age_ms * 1e6:
                        continue
                    last = mono
                    frame = Frame(seq, mono, time.time_ns() - age, jpeg)
                    self.offer(frame, (reader.received, reader.invalid, reader.missing))
        except Exception as exc:
            with self.condition:
                self.error = str(exc)
                self.condition.notify_all()

    def offer(self, frame, counts):
        """Publish one shared, lazily decoded frame, superseding the previous slot."""
        with self.condition:
            self.latest = frame, threading.Lock()
            self.counts = counts
            self.condition.notify_all()

    def serve(self, sock):
        """Align equal rates to the same acquisition slots and skip missed periods."""
        with sock:
            sock.settimeout(3.)
            try:
                _peer(sock)
                key, hz, gray, jpeg = _REQUEST.unpack(_read(sock, _REQUEST.size))
                if key != _identity(self.profile):
                    raise ValueError("共享下视相机标定或镜头参数不一致")
                # A flight lease needs only the frame header, even when nobody needs pixels.
                if not 0 <= hz <= 1000:
                    raise ValueError("无效的相机选帧参数")
                after = time.monotonic_ns()
                while sock.recv(1) == b"?":
                    with self.condition:
                        ready = self.condition.wait_for(
                            lambda: self.error or (self.latest and self.latest[0].mono_ns >= after),
                            timeout=.2,
                        )
                        if self.error:
                            raise RuntimeError(self.error)
                        sample = self.latest if ready else None
                        counts = self.counts
                    if sample is None:
                        sock.sendall(_REPLY.pack(0, 0, 0, 0, 0, *counts, 0))
                        continue
                    frame, lock = sample
                    after = frame.mono_ns + 1
                    if hz:
                        slot = int(frame.mono_ns * hz / 1e9)
                        after = max(after, round((slot + 1) * 1e9 / hz))
                    if gray:
                        with lock:
                            if frame.gray is None:
                                decoded = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
                                cfg = self.profile.camera
                                if decoded is None or decoded.shape != (cfg.height, cfg.width):
                                    raise ValueError("下视图像解码失败或分辨率错误")
                                decoded.setflags(write=False)
                                frame.gray = decoded
                    sock.sendall(_REPLY.pack(
                        frame.sequence, frame.mono_ns, frame.stamp_ns,
                        len(frame.jpeg) if jpeg else 0, frame.gray.size if gray else 0, *counts, 0,
                    ))
                    if jpeg:
                        sock.sendall(frame.jpeg)
                    if gray:
                        sock.sendall(frame.gray)
            except OSError:
                return
            except Exception as exc:
                error = str(exc)[:240].encode()
                try:
                    sock.sendall(_REPLY.pack(0, 0, 0, 0, 0, *self.counts, len(error)) + error)
                except OSError:
                    pass


def serve(server, source):
    """Drive the one native camera until the last consumer has disconnected."""
    server.settimeout(.1)
    clients = []
    capture = threading.Thread(target=source.capture)
    capture.start()
    idle_since = time.monotonic()
    try:
        while True:
            try:
                sock, _ = server.accept()
            except TimeoutError:
                clients = [client for client in clients if client.is_alive()]
                if clients:
                    idle_since = time.monotonic()
                elif source.error or time.monotonic() - idle_since >= IDLE_S:
                    return
            else:
                client = threading.Thread(target=source.serve, args=(sock,))
                clients.append(client)
                client.start()
                idle_since = time.monotonic()
    finally:
        source.done.set()
        capture.join()


if __name__ == "__main__":
    cv2.setNumThreads(1)
    with socket.socket(fileno=int(sys.argv[1])) as listener:
        profile = load_camera_profile(sys.argv[2])
        # Never open a device or change controls if files changed after startup.
        if listener.getsockname() != _address(profile) or _identity(profile).hex() != sys.argv[3]:
            raise RuntimeError("启动时下视相机档案已改变，请重新加载逐机标定")
        serve(listener, Source(profile))
