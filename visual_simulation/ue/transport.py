"""Protocol 2 on a private TCP connection. A single receiver demultiplexes JPEGs.

The producer owns send order. Encoders may complete in any order. The table of
outstanding exposures is the only source of authority for accepting images.
"""

import json
import socket
import struct
import sys
import threading
import time
from collections import Counter
from concurrent.futures import Future

from .bridge import MAX_HEADER, _packet

# Match native bounds. Do not allocate an attacker-controlled length or decode an
# untrusted resolution before inspecting the JPEG's own Start Of Frame marker.
MAX_JPEG = 16 * 1024 * 1024
# Bound sends independently of the potentially idle receive thread.
SEND_TIMEOUT_S = 30
SOF = frozenset((0xc0, 0xc1, 0xc2, 0xc3, 0xc5, 0xc6, 0xc7, 0xc9, 0xca, 0xcb, 0xcd, 0xce, 0xcf))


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


def check_ready(header, payload, site, layout_hash, rig_hash, cameras):
    """Do not expose an old scene, stale assembly or missing output to consumers."""
    if (payload or header.get("status") != "ready" or header.get("scene") != site
            or header.get("layout_hash") != layout_hash or header.get("rig_hash") != rig_hash):
        raise ValueError("UE 场景、布局或装配摘要不匹配，请核对原生层和 camera_rig.json")
    entries = header.get("cameras")
    if not isinstance(entries, list) or len(entries) != len(cameras):
        raise ValueError("UE 实例数量与采集清单不符")
    expected = {key: (c["width"], c["height"], c["output_mode"]) for key, c in cameras.items()}
    actual = {c["camera_id"]: (c["width"], c["height"], c["output_mode"]) for c in entries}
    if actual != expected:
        raise ValueError(f"UE 实例、原始/校正模式或尺寸不匹配 {actual}")


class Multiplexer:
    """Own a session's pending futures, with independent bounds for each lens."""

    def __init__(self, connection, stream, site, layout_hash, rig_hash, cameras, session_id, *, capacity=16):
        self.connection, self.stream = connection, stream
        self.site, self.layout_hash = site, layout_hash
        self.rig_hash, self.cameras, self.session_id = rig_hash, cameras, session_id
        self.capacity = capacity
        self.pending = {}
        self.lock = threading.Lock()
        self.sent, self.last, self.received = {}, {}, {}
        self.peak, self.depth, self.errors, self.reordered = Counter(), Counter(), Counter(), Counter()
        self.failure = None
        self.closed = False
        check_ready(*read_message(stream), site, layout_hash, rig_hash, cameras)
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
                future = group[name] = Future()
                if self.depth[name] >= self.capacity:
                    future.set_exception(BufferError(f"UE {name} 在途队列已满"))
                    self.errors["queue_full"] += 1
                else:
                    accepted.append(event)
            if not accepted:
                return group
            packet = _packet(self.site, dict(row, captures=accepted), payload, None)
            started = time.monotonic_ns()
            for event in accepted:
                name, seq = event["camera_id"], event["seq"]
                self.sent[name] = seq
                self.depth[name] += 1
                self.peak[name] = max(self.peak[name], self.depth[name])
                self.pending[name, seq] = (group[name], row["frame"], event["exposure_ns"], started,
                                           diagnostics or {})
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
                if header.get("session_id") != self.session_id:
                    self.errors["stale_session"] += 1
                    continue
                name, seq = header.get("camera_id"), header.get("seq")
                if not isinstance(name, str) or type(seq) is not int:
                    raise ValueError("UE 回包缺少实例或整数序号")
                with self.lock:
                    pending = self.pending.pop((name, seq), None)
                    if pending:
                        self.depth[name] -= 1
                if pending is None:
                    self.errors["duplicate" if 0 <= seq <= self.sent.get(name, -1) else "wrong_route"] += 1
                    continue
                future, frame, exposure_ns, started, diagnostics = pending
                try:
                    lens = self.cameras[name]
                    size = (lens["width"], lens["height"])
                    if (header.get("rig_hash") != self.rig_hash or header.get("frame") != frame
                            or header.get("exposure_ns") != exposure_ns or header.get("encoding") != "jpeg"
                            or (header.get("width"), header.get("height")) != size):
                        raise ValueError(f"UE {name}/{seq} 回包错路、错时或尺寸不符")
                    if header.get("status") != "ok":
                        raise ValueError(f"UE {name}/{seq} 成像失败 {header.get('error')}")
                    if jpeg_dimensions(data) != size:
                        raise ValueError(f"UE {name}/{seq} JPEG 实际尺寸不符")
                except ValueError as exc:
                    self.errors["invalid"] += 1
                    future.set_exception(exc)
                    continue
                self.reordered[name] += int(seq < self.last.get(name, -1))
                self.last[name] = max(seq, self.last.get(name, -1))
                self.received[name] = self.received.get(name, 0) + 1
                future.set_result((data, dict(diagnostics, ue_sent_ns=started, ue_received_ns=received,
                                              ue_roundtrip_ms=(received - started) * 1e-6)))
        except (OSError, TypeError, ValueError, KeyError, struct.error) as exc:
            self._fail(exc)

    def _fail(self, error):
        with self.lock:
            if self.closed:
                return
            self.failure = error
            outstanding, self.pending = self.pending, {}
            self.depth.clear()
        for future, *_ in outstanding.values():
            future.set_exception(error)

    def close(self):
        """Shutdown wakes a blocked reader and releases any outstanding consumers."""
        self._fail(ConnectionError("UE 会话已结束"))
        self.closed = True
        try:
            self.connection.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.reader.join()

    def statistics(self):
        """Count only validated replies. Gaps in requested sequences can reflect idle cameras."""
        return {"received": dict(self.received), "peak": dict(self.peak), "errors": dict(self.errors),
                    "reordered": dict(self.reordered), "outstanding": len(self.pending)}
