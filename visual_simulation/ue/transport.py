"""Protocol 2 on a private TCP connection. A single receiver demultiplexes camera replies.

The producer owns send order. Encoders may complete in any order. The table of
outstanding exposures is the only source of authority for accepting images.
"""

import io
import json
import select
import socket
import struct
import sys
import threading
import time
import warnings
from collections import Counter
from concurrent.futures import Future

import numpy as np

from .bridge import MAX_HEADER, _packet

# One native message, including all sections of a direct reply, must fit this bound.
MAX_JPEG = 16 * 1024 * 1024
# An opted-in session can still issue individual JPEG-only preview requests.
_GPU_VIDEO = "nvenc-v1"
# Bound sends independently of the potentially idle receive thread.
SEND_TIMEOUT_S = 30
# Check for local cancellation even when the peer has sent only part of a JPEG.
STOP_POLL_S = 0.2
SOF = frozenset((0xc0, 0xc1, 0xc2, 0xc3, 0xc5, 0xc6, 0xc7, 0xc9, 0xca, 0xcb, 0xcd, 0xce, 0xcf))


class _ReplyInput(io.RawIOBase):
    """Keep a single buffer across the timed handshake and interruptible replies."""

    def __init__(self, connection):
        self.connection = connection
        self.stop = threading.Event()

    def readable(self):
        return True

    def readinto(self, buffer):
        # WinSock shutdown need not interrupt an outstanding blocking recv.
        # Only this thread reads the socket. A quiet interval is never EOF.
        while not self.stop.is_set():
            if self.connection.gettimeout() is not None or select.select([self.connection], [], [], STOP_POLL_S)[0]:
                return self.connection.recv_into(buffer)
        return 0


def _exact(stream, size):
    data = stream.read(size)
    if len(data) != size:
        raise ConnectionError(f"UE 回包中断，收到 {len(data)}/{size} 字节")
    return data


def read_message(stream):
    """Buffered reads tolerate fragmented headers and consecutive replies."""
    length, = struct.unpack("<I", _exact(stream, 4))
    if not 0 < length <= MAX_HEADER:
        raise ValueError(f"UE 多路协议头长度异常 {length}")
    header = json.loads(_exact(stream, length).decode("utf-8"))
    if not isinstance(header, dict) or header.get("protocol_version") != 2:
        raise ValueError("UE 需要协议 2，不支持回退到旧双路回包")
    size = header.get("payload_bytes")
    if type(size) is not int or not 0 <= size <= MAX_JPEG:
        raise ValueError(f"UE 图像长度越界 {size}")
    return header, _exact(stream, size)


def jpeg_dimensions(data):
    """Validate the embedded dimensions before dispatch to the per-lens decode worker."""
    if data[:2] != b"\xff\xd8" or data[-2:] != b"\xff\xd9":
        raise ValueError("UE JPEG 不完整")
    pos = 2
    while pos + 4 <= len(data) and data[pos] == 0xff:
        marker = data[pos + 1]
        if marker == 0xff:
            pos += 1
            continue
        length, = struct.unpack_from(">H", data, pos + 2)
        if length < 2 or pos + length + 2 > len(data) or marker == 0xda:
            break
        if marker in SOF and length >= 8:
            h, w = struct.unpack_from(">HH", data, pos + 5)
            return w, h
        pos += length + 2
    raise ValueError("UE JPEG 缺少有效尺寸")


def _check_video_request(camera, request):
    """Validate the contract for one exposure before reserving a wire slot."""
    if (not isinstance(request, dict) or request.keys() != {"record", "first", "gray", "jpeg"}
            or any(type(value) is not bool for value in request.values())):
        raise ValueError("UE gpu_video 需要 record、first、gray、jpeg 四个布尔值")
    if (request["gray"] != (camera.get("role") == "navigation")
            or not request["record"] and (request["first"] or not request["gray"] or request["jpeg"])):
        raise ValueError("UE gpu_video 与相机角色或录像状态不符")


def parse_nvenc(header, data, camera, gpu_video):
    """Split one requested Annex B / mono8 / JPEG reply without converting any pixels."""
    _check_video_request(camera, gpu_video)
    size = width, height = camera["width"], camera["height"]
    if (header.get("encoding") != _GPU_VIDEO or header.get("status") != "ok"
            or (header.get("width"), header.get("height")) != size):
        raise ValueError("UE 直通回包编码、状态或尺寸不符")
    lengths = [header.get(k) for k in ("h264_bytes", "gray_bytes", "jpeg_bytes", "payload_bytes")]
    if any(type(n) is not int or n < 0 for n in lengths):
        raise ValueError("UE 直通分段长度必须为非负整数")
    video, gray, jpeg, total = lengths
    keyframe = header.get("keyframe")
    if (total != video + gray + jpeg or total != len(data) or total > MAX_JPEG
            or bool(video) != gpu_video["record"] or bool(jpeg) != gpu_video["jpeg"]
            or gray != (width * height if gpu_video["gray"] else 0)):
        raise ValueError("UE 直通分段长度与曝光请求不符")
    if type(keyframe) is not bool or (gpu_video["first"] and not keyframe) or (keyframe and not video):
        raise ValueError("UE 直通关键帧标记与录像请求不符")
    diagnostics = {"_gray": None}
    if video:
        from ..inspection_media.rig_video import _parameter_sets

        packet = data[:video]
        _parameter_sets(packet, keyframe)
        diagnostics.update(_h264=packet, keyframe=keyframe)
    if gray:
        # The immutable receive buffer owns this packed mono8 view until the last reader releases it.
        diagnostics["_gray"] = np.frombuffer(data, np.uint8, count=gray, offset=video).reshape(height, width)
    image = data[video + gray:]
    if jpeg and jpeg_dimensions(image) != size:
        raise ValueError("UE 直通 JPEG 实际尺寸不符")
    return image, diagnostics


def check_ready(header, payload, site, layout_hash, rig_hash, cameras, *, direct=False):
    """Do not expose an old scene, stale assembly or missing output to consumers."""
    if (payload or header.get("status") != "ready" or header.get("scene") != site
            or header.get("layout_hash") != layout_hash or header.get("rig_hash") != rig_hash):
        raise ValueError("UE 场景、布局或装配摘要不匹配，请核对原生层和 camera_rig.json")
    if direct and header.get("gpu_video") != _GPU_VIDEO:
        raise ValueError(f"UE 未声明 gpu_video={_GPU_VIDEO}，需重编 UE 后才能启用显卡直通")
    entries = header.get("cameras")
    if not isinstance(entries, list) or len(entries) != len(cameras):
        raise ValueError("UE 实例数量与采集清单不符")
    expected = {key: (c["width"], c["height"], c["output_mode"]) for key, c in cameras.items()}
    actual = {c["camera_id"]: (c["width"], c["height"], c["output_mode"]) for c in entries}
    if actual != expected:
        raise ValueError(f"UE 实例、原始/校正模式或尺寸不匹配 {actual}")


def check_delivery(stats):
    """Validate settled wire traffic separately from intentional post-receive sensor losses."""
    if optional := stats["optional_errors"]:
        warnings.warn(f"UE 选配相机回包异常 {optional}", RuntimeWarning)
    if stats["session_errors"] or stats["required_errors"]:
        raise RuntimeError(f"UE 回包核验失败，会话 {stats['session_errors']}，必需相机 {stats['required_errors']}")


class Multiplexer:
    """Own a session's pending futures, with independent bounds for each lens."""

    def __init__(self, connection, site, layout_hash, rig_hash, cameras, session_id, *, capacity=16, direct=False):
        self.connection = connection
        self.site, self.layout_hash = site, layout_hash
        self.rig_hash, self.cameras, self.session_id = rig_hash, cameras, session_id
        self.capacity = capacity
        self.pending = {}
        self.lock = threading.Lock()
        self.sent, self.last, self.received = {}, {}, {}
        self.peak, self.depth, self.errors, self.reordered = Counter(), Counter(), Counter(), Counter()
        self.submitted, self.abandoned = Counter(), Counter()
        self.session_errors = Counter()
        self.camera_errors = {name: Counter() for name in cameras}
        self.failure = None
        self.closed = False
        self.stream = io.BufferedReader(_ReplyInput(connection))
        check_ready(*read_message(self.stream), site, layout_hash, rig_hash, cameras, direct=direct)
        self.direct = direct
        # Pausing a workbench or waiting for a consumer is not a camera timeout.
        # The consumer bounds each requested exposure separately.
        connection.settimeout(None)
        if sys.platform == "win32":
            timeout = SEND_TIMEOUT_S * 1000
        else:
            timeout = struct.pack("@ll", SEND_TIMEOUT_S, 0)
        connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, timeout)
        self.reader = threading.Thread(target=self._receive, name="ue-replies", daemon=True)
        self.reader.start()

    def _reject(self, reason, name=None):
        """Called under the pending lock. Unannounced IDs cannot be assigned to an optional lens."""
        self.errors[reason] += 1
        self.camera_errors.get(name, self.session_errors)[reason] += 1

    def submit(self, row, payload, diagnostics=None):
        """Send one physical snapshot, returning handles without awaiting any image."""
        if (row.get("session_id") != self.session_id or row.get("rig_hash") != self.rig_hash
                or row.get("layout_hash") != self.layout_hash or row.get("protocol_version") != 2):
            raise ValueError("请求与已握手的会话或数据不符")
        captures = row["captures"]
        group = {}
        accepted = []
        with self.lock:
            if self.failure:
                raise self.failure
            if self.closed:
                raise ConnectionError("UE 会话已关闭")
            for event in captures:
                name, seq = event["camera_id"], event["seq"]
                if (name not in self.cameras or name in group or type(seq) is not int
                        or seq <= self.sent.get(name, -1)):
                    raise ValueError(f"未知或重复曝光 {name}/{seq}")
                if "gpu_video" in event:
                    if not self.direct:
                        raise ValueError(f"UE {name}/{seq} 未协商显卡直通")
                    _check_video_request(self.cameras[name], event["gpu_video"])
                    # Keep exactly the flags sent for this sequence, even if the caller reuses the request.
                    event = dict(event, gpu_video=dict(event["gpu_video"]))
                future = group[name] = Future()
                if self.depth[name] >= self.capacity:
                    future.set_exception(BufferError(f"UE {name} 在途队列已满"))
                    self._reject("queue_full", name)
                else:
                    accepted.append(event)
            if not accepted:
                return group
            packet = _packet(self.site, dict(row, captures=accepted), payload, None)
            started = time.monotonic_ns()
            for event in accepted:
                name, seq = event["camera_id"], event["seq"]
                self.sent[name] = seq
                self.submitted[name] += 1
                self.depth[name] += 1
                self.peak[name] = max(self.peak[name], self.depth[name])
                self.pending[name, seq] = (group[name], row["frame"], event["exposure_ns"], started,
                                           diagnostics or {}, event.get("gpu_video"))
        try:
            self.connection.sendall(packet)
        except OSError as exc:
            self._fail(exc)
            raise
        return group

    def _receive(self):
        try:
            while True:
                header, data = read_message(self.stream)
                received = time.monotonic_ns()
                name, seq = header.get("camera_id"), header.get("seq")
                with self.lock:
                    if header.get("session_id") != self.session_id:
                        self._reject("stale_session", name if isinstance(name, str) else None)
                        continue
                    if not isinstance(name, str) or type(seq) is not int:
                        # The complete packet was consumed. A malformed ID cannot
                        # settle any exposure but does not break stream framing.
                        self._reject("wrong_route", name if isinstance(name, str) else None)
                        continue
                    pending = self.pending.get((name, seq))
                    if pending is None:
                        self._reject("duplicate" if 0 <= seq <= self.sent.get(name, -1) else "wrong_route", name)
                        continue
                future, frame, exposure_ns, started, diagnostics, gpu_video = pending
                error = None
                try:
                    lens = self.cameras[name]
                    size = (lens["width"], lens["height"])
                    if (header.get("rig_hash") != self.rig_hash or header.get("frame") != frame
                            or header.get("exposure_ns") != exposure_ns
                            or (header.get("width"), header.get("height")) != size):
                        raise ValueError(f"UE {name}/{seq} 回包错路、错时或尺寸不符")
                    # Native failures use the original JPEG error envelope in both modes.
                    if header.get("status") != "ok":
                        raise ValueError(f"UE {name}/{seq} 成像失败 {header.get('error')}")
                    result = dict(diagnostics, ue_sent_ns=started, ue_received_ns=received,
                                  ue_roundtrip_ms=(received - started) * 1e-6)
                    if gpu_video is not None:
                        data, extra = parse_nvenc(header, data, lens, gpu_video)
                        result.update(extra)
                    elif header.get("encoding") != "jpeg" or jpeg_dimensions(data) != size:
                        raise ValueError(f"UE {name}/{seq} JPEG 编码或实际尺寸不符")
                except ValueError as exc:
                    error = exc
                with self.lock:
                    # A concurrent send failure may already have settled this future.
                    if self.pending.pop((name, seq), None) is None:
                        continue
                    self.depth[name] -= 1
                    if error:
                        self._reject("invalid", name)
                    else:
                        self.reordered[name] += int(seq < self.last.get(name, -1))
                        self.last[name] = max(seq, self.last.get(name, -1))
                        self.received[name] = self.received.get(name, 0) + 1
                if error:
                    future.set_exception(error)
                    continue
                future.set_result((data, result))
        except (OSError, TypeError, ValueError, KeyError, struct.error) as exc:
            self._fail(exc)

    def _fail(self, error, *, closing=False):
        with self.lock:
            if self.closed:
                return
            if closing:
                self.closed = True
            elif self.failure:
                return
            else:
                self.failure = error
                if not isinstance(error, OSError):
                    self._reject("protocol")
            outstanding, self.pending = self.pending, {}
            self.depth.clear()
            for name, _ in outstanding:
                self.abandoned[name] += 1
                self._reject("abandoned", name)
        for future, *_ in outstanding.values():
            future.set_exception(error)

    def close(self):
        """Cancel pending reads and settle outstanding exposures before returning."""
        self._fail(ConnectionError("UE 会话已结束"), closing=True)
        self.stream.raw.stop.set()
        try:
            self.connection.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.reader.join()
        self.stream.close()

    def statistics(self):
        """Keep unresolved requests visible after shutdown. Sequence gaps can reflect idle cameras."""
        with self.lock:
            required, optional = {}, {}
            for name, errors in self.camera_errors.items():
                if errors:
                    target = required if self.cameras[name].get("required", True) else optional
                    target[name] = dict(errors)
            return {
                "submitted": dict(self.submitted), "received": dict(self.received), "peak": dict(self.peak),
                "errors": dict(self.errors), "session_errors": dict(self.session_errors),
                "required_errors": required, "optional_errors": optional, "reordered": dict(self.reordered),
                "pending": len(self.pending), "abandoned": dict(self.abandoned),
                "outstanding": len(self.pending) + sum(self.abandoned.values()),
            }
