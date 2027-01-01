"""Inspect X11 Present, Damage and optional counter pixels of one verified local viewer.

The pixel probe reads only a marker row from a named, isolated window pixmap.
No measurement here establishes physical scanout behind a compositor.
"""

import ctypes as ct
import os
import re
import struct
import threading
import time
from itertools import pairwise

from visual_simulation.metrics import stats

# X11/extensions/presenttokens.h and xcb/xproto.h. XCB inserts full_sequence
# after byte 32 of a GenericEvent, between the wire protocol's UST and MSC.
_GENERIC, _COMPLETE, _PIXMAP, _SKIP = 35, 1, 0, 2
_COMPLETE_EVENT = struct.Struct("=BBHIHBBIIIQ4xQ")
# X11/extensions/damageproto.h. A change may span multiple raw rectangles.
_DAMAGE_EVENT = struct.Struct("=BBHIIIhhHHhhHH")
_MORE = 0x80  # DamageNotifyMore


class _Screens(ct.Structure):
    _fields_ = [("data", ct.POINTER(ct.c_uint32)), ("remaining", ct.c_int), ("index", ct.c_int)]


class _Cookie(ct.Structure):
    _fields_ = [("sequence", ct.c_uint32)]


def _bind(lib, name, result, *args):
    function = getattr(lib, name)
    function.restype, function.argtypes = result, args
    return function


class _Connection:
    """One private XCB socket per consumer. Pixel readback never runs on the UI's connection."""

    connection = None

    def _connect(self):
        """Load optional runtime libraries only when the diagnostic is explicitly requested."""
        if not re.fullmatch(r"(?:unix)?:\d+(?:\.\d+)?", os.getenv("DISPLAY", "")):
            raise RuntimeError("需要本机 X11 DISPLAY")
        ptr, u32 = ct.c_void_p, ct.c_uint32
        self.free = _bind(ct.CDLL(None), "free", None, ptr)
        self.xcb = x = ct.CDLL("libxcb.so.1")
        _bind(x, "xcb_connect", ptr, ct.c_char_p, ct.POINTER(ct.c_int))
        _bind(x, "xcb_disconnect", None, ptr)
        _bind(x, "xcb_connection_has_error", ct.c_int, ptr)
        _bind(x, "xcb_get_setup", ptr, ptr)
        _bind(x, "xcb_setup_roots_iterator", _Screens, ptr)
        _bind(x, "xcb_screen_next", None, ct.POINTER(_Screens))
        _bind(x, "xcb_generate_id", u32, ptr)
        _bind(x, "xcb_request_check", ptr, ptr, _Cookie)
        _bind(x, "xcb_poll_for_event", ptr, ptr)
        for name, args in (
            ("query_extension", (ct.c_uint16, ct.c_char_p)),
            ("intern_atom", (ct.c_uint8, ct.c_uint16, ct.c_char_p)),
            ("get_property", (ct.c_uint8, u32, u32, u32, u32, u32)),
            ("query_tree", (u32,)),
            ("get_window_attributes", (u32,)),
            ("get_geometry", (u32,)),
        ):
            _bind(x, f"xcb_{name}", _Cookie, ptr, *args)
            _bind(x, f"xcb_{name}_reply", ptr, ptr, _Cookie, ptr)
        index = ct.c_int()
        self.connection = x.xcb_connect(None, ct.byref(index))
        if not self.connection or x.xcb_connection_has_error(self.connection):
            raise RuntimeError("无法连接本地 X11")
        screens = x.xcb_setup_roots_iterator(x.xcb_get_setup(self.connection))
        for _ in range(index.value):
            x.xcb_screen_next(ct.byref(screens))
        if not screens.remaining:
            raise RuntimeError("未找到本地 X11 屏幕")
        self.root = screens.data[0]

    def _reply(self, name, *args, lib=None):
        """Copy the X11 reply and any payload, then release XCB's allocation."""
        lib = lib or self.xcb
        cookie = getattr(lib, f"xcb_{name}")(self.connection, *args)
        ptr = getattr(lib, f"xcb_{name}_reply")(self.connection, cookie, None)
        if not ptr:
            return b""  # A window may disappear between enumeration and a property read.
        try:
            return ct.string_at(ptr, 32 + 4 * ct.c_uint32.from_address(ptr + 4).value)
        finally:
            self.free(ptr)

    def _atom(self, name):
        value = self._reply("intern_atom", 1, len(name), name)  # only_if_exists
        return struct.unpack_from("=I", value, 8)[0] if value else 0

    def _property(self, window, atom):
        reply = self._reply("get_property", 0, window, atom, 0, 0, 4096) if atom else b""
        return reply[32:] if reply and reply[1] == 32 else b""

    def _select(self, pid):
        """Read only PID properties of other clients. No desktop images, names or input."""
        windows = self._property(self.root, self._atom(b"_NET_CLIENT_LIST"))
        if not windows:  # Bare X servers without an EWMH window manager.
            windows = self._reply("query_tree", self.root)[32:]
        pid_atom = self._atom(b"_NET_WM_PID")
        candidates = []
        for (window,) in struct.iter_unpack("=I", windows):
            if self._property(window, pid_atom) != struct.pack("=I", pid):
                continue
            attributes = self._reply("get_window_attributes", window)
            geometry = self._reply("get_geometry", window)
            if attributes and attributes[26] == 2 and geometry:  # XCB_MAP_STATE_VIEWABLE
                width, height = struct.unpack_from("=HH", geometry, 16)
                candidates.append((width * height, window, width, height))
        if not candidates:
            raise RuntimeError(f"未找到 PID {pid} 的可见 X11 窗口")
        _, self.window, width, height = max(candidates)
        self.data.update(xid=self.window, width=width, height=height)

    def _extension(self, name, version=(1, 0)):
        extension = self._reply("query_extension", len(name), name.encode())
        if not extension or not extension[8]:
            raise RuntimeError(f"X11 服务不支持 {name}")
        lib = ct.CDLL(f"libxcb-{name.lower()}.so.0")
        query = name.lower() + "_query_version"
        _bind(lib, f"xcb_{query}", _Cookie, ct.c_void_p, ct.c_uint32, ct.c_uint32)
        _bind(lib, f"xcb_{query}_reply", ct.c_void_p, ct.c_void_p, _Cookie, ct.c_void_p)
        reply = self._reply(query, *version, lib=lib)
        if not reply or struct.unpack_from("=II", reply, 8) < version:
            raise RuntimeError(f"{name} 版本查询失败")
        return lib, extension

    def _check(self, request):
        error = self.xcb.xcb_request_check(self.connection, request)
        if error:
            code = ct.c_uint8.from_address(error + 1).value
            self.free(error)
            raise RuntimeError(f"订阅 X11 失败 · X11 错误 {code}")


def _decode(row, width):
    """SFarmTwinOverlay draws 1010, a little-endian 16-bit counter and 1100."""
    bits = []
    for i in range(24):
        center = ((2 * i + 1) * width // 640) * 4
        rgb = row[center:center + 3]
        # Accept only near-black or near-white centers, independent of RGB/BGR ordering.
        if len(rgb) != 3 or (max(rgb) > 63 and min(rgb) < 192):
            return None
        bits.append(int(min(rgb) >= 192))
    if bits[:4] != [1, 0, 1, 0] or bits[20:] != [1, 1, 0, 0]:
        return None
    return sum(bit << i for i, bit in enumerate(bits[4:20]))


class _Counter(_Connection):
    """Never read a window or the root drawable directly, even when apparently unobscured."""

    def __init__(self, data):
        self.data = data
        self.data["pixels"] = []
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="twin-x11-counter", daemon=True)
        self.thread.start()

    def _bind_pixmap(self):
        """Pin already-composited storage. Do not request redirection or change drawing behavior."""
        ptr, u32 = ct.c_void_p, ct.c_uint32
        lib, _ = self._extension("Composite", (0, 2))
        name = _bind(lib, "xcb_composite_name_window_pixmap_checked", _Cookie, ptr, u32, u32)
        watch = _bind(self.xcb, "xcb_change_window_attributes_checked", _Cookie, ptr, u32, u32, ptr)
        _bind(self.xcb, "xcb_get_image", _Cookie, ptr, ct.c_uint8, u32, ct.c_int16, ct.c_int16,
              ct.c_uint16, ct.c_uint16, u32)
        _bind(self.xcb, "xcb_get_image_reply", ptr, ptr, _Cookie, ptr)
        window, width, height = self.data["xid"], self.data["width"], self.data["height"]
        atom, pid = self._atom(b"_NET_WM_PID"), struct.pack("=I", self.data["pid"])
        if self._property(window, atom) != pid:
            raise RuntimeError("窗口 PID 已变化，拒绝采样")
        # Per-connection StructureNotify. A named pixmap freezes when resized or unmapped.
        self._check(watch(self.connection, window, 1 << 11, ct.byref(u32(1 << 17))))
        pixmap = self.xcb.xcb_generate_id(self.connection)
        try:
            self._check(name(self.connection, window, pixmap))
        except RuntimeError as exc:
            raise RuntimeError("无法取得独立窗口 Pixmap，可能未开启合成，已停用像素采样") from exc
        geometry = self._reply("get_geometry", pixmap)
        window_geo = self._reply("get_geometry", window)
        if not geometry or not window_geo or self._property(window, atom) != pid:
            raise RuntimeError("采样窗口已失效")
        w, h, border = struct.unpack_from("=HHH", window_geo, 16)
        if ((w, h) != (width, height) or w < 320 or h < 180
                or struct.unpack_from("=HH", geometry, 16) != (w + 2 * border, h + 2 * border)):
            raise RuntimeError("命名 Pixmap 与视口尺寸不符")
        setup = self.xcb.xcb_get_setup(self.connection)
        if geometry[1] not in (24, 32) or ct.c_uint8.from_address(setup + 30).value != 0:
            raise RuntimeError("计数条需要 X11 小端 24/32 位色深")
        # One row through the centers of exactly 24 cells, each width/320 by height/180.
        return pixmap, border, border + h // 360, (w * 24 + 319) // 320

    def _mapped(self):
        while event := self.xcb.xcb_poll_for_event(self.connection):
            try:
                kind = ct.c_uint8.from_address(event).value
                if kind in (17, 18):  # DestroyNotify or UnmapNotify
                    return False
                if kind == 22:  # ConfigureNotify
                    size = struct.unpack("=HH", ct.string_at(event + 20, 4))
                    if size != (self.data["width"], self.data["height"]):
                        raise RuntimeError("窗口已改变尺寸，停止读取旧 Pixmap")
            finally:
                self.free(event)
        return True

    def _run(self):
        """Sample at most 100 Hz. Retain only completion time, decoded ID and read duration."""
        try:
            self._connect()
            pixmap, x, y, length = self._bind_pixmap()
            while not self.stop.is_set() and self._mapped():
                start = time.monotonic_ns()
                reply = self._reply("get_image", 2, pixmap, x, y, length, 1, 0xFFFFFF)  # ZPixmap
                end = time.monotonic_ns()
                if self.stop.is_set() or not self._mapped():
                    break
                if len(reply) != 32 + length * 4:
                    raise RuntimeError("计数条缺失或 X11 像素格式不支持")
                value = _decode(reply[32:], self.data["width"])
                self.data["pixels"].append([end, value, end - start])
                self.stop.wait(max(0, .01 - (time.monotonic_ns() - start) * 1e-9))
        except (OSError, RuntimeError, AttributeError) as exc:
            self.data["pixel_error"] = str(exc)
        finally:
            if self.connection:
                self.xcb.xcb_disconnect(self.connection)  # Releases only our pixmap name and event selection.


class Present(_Connection):
    """Subscribe only to the largest mapped client owned by the supplied local PID."""

    def __init__(self, pid, *, pixels=False):
        self.data = {"pid": pid, "events": [], "damage": []}
        self.counter = None
        self.opcode = self.damage_event = None
        self.rectangles = self.full = 0
        try:
            self._connect()
            self._select(pid)
        except (OSError, AttributeError, RuntimeError) as exc:
            self.data["error"] = str(exc)
            self.close()
            return
        for name, attach in (("present", self._present), ("damage", self._damage)):
            try:
                attach()
            except (OSError, AttributeError, RuntimeError) as exc:
                self.data[name + "_error"] = str(exc)
        if pixels:
            self.counter = _Counter(self.data)

    def _present(self):
        lib, extension = self._extension("Present")
        subscribe = _bind(lib, "xcb_present_select_input_checked", _Cookie, ct.c_void_p,
                          ct.c_uint32, ct.c_uint32, ct.c_uint32)
        self.eid = self.xcb.xcb_generate_id(self.connection)
        self._check(subscribe(self.connection, self.eid, self.window, 1 << _COMPLETE))
        self.opcode = extension[9]

    def _damage(self):
        """Subscribe to raw changes without subtracting or modifying any application region."""
        lib, extension = self._extension("DAMAGE")
        create = _bind(lib, "xcb_damage_create_checked", _Cookie, ct.c_void_p, ct.c_uint32, ct.c_uint32, ct.c_uint8)
        self.did = self.xcb.xcb_generate_id(self.connection)
        self._check(create(self.connection, self.did, self.window, 0))  # DamageReportRawRectangles
        # Creation can report the existing contents. Drain those before enabling measurement.
        self.poll()
        self.damage_event = extension[10]

    def _change(self, event):
        """Count changes and rectangles separately, coalescing identical server millisecond stamps."""
        _, level, _, window, damage, stamp, x, y, width, height, _, _, w, h = _DAMAGE_EVENT.unpack(
            ct.string_at(event, _DAMAGE_EVENT.size))
        if (window, damage) != (self.window, self.did):
            return
        self.rectangles += 1
        self.full |= int(x <= 0 and y <= 0 and x + width >= w and y + height >= h)
        if level & _MORE:
            return
        rows = self.data["damage"]
        if not rows or rows[-1][1] != stamp:
            rows.append([time.monotonic_ns(), stamp, 0, 0, 0])
        rows[-1][2] += 1
        rows[-1][3] += self.rectangles
        rows[-1][4] += self.full
        self.rectangles = self.full = 0

    def poll(self):
        """Drain a dedicated connection without waiting for any new X11 traffic."""
        if not self.connection or "error" in self.data:
            return
        while event := self.xcb.xcb_poll_for_event(self.connection):
            try:
                kind, opcode, _, length, event_type = struct.unpack("=BBHIH", ct.string_at(event, 10))
                if kind == self.damage_event:
                    self._change(event)
                    continue
                if (kind, opcode, length, event_type) != (_GENERIC, self.opcode, 2, _COMPLETE):
                    continue
                *_, target, mode, eid, window, serial, ust, msc = _COMPLETE_EVENT.unpack(
                    ct.string_at(event, _COMPLETE_EVENT.size))
                if (target, eid, window) == (_PIXMAP, self.eid, self.window):
                    self.data["events"].append([time.monotonic_ns(), ust, msc, mode, serial])
            finally:
                self.free(event)
        if self.xcb.xcb_connection_has_error(self.connection):
            self.data["error"] = "X11 连接已断开"

    def close(self):
        if self.counter:
            self.counter.stop.set()
        if self.connection:
            self.poll()
            self.xcb.xcb_disconnect(self.connection)
            self.connection = None


def _updates(data, begin, end):
    """Report window activity on the X server clock, independent of presentation completion."""
    rows = [r for r in data.get("damage", []) if begin <= r[0] <= end]
    result = {"source": "XDamage RawRectangles", "changes": sum(r[2] for r in rows),
              "rectangles": sum(r[3] for r in rows), "full_window": sum(r[4] for r in rows),
              "distinct_timestamps": len(rows)}
    if len(rows) < 2:
        result["error"] = data.get("damage_error") or "窗口内容更新样本不足"
        return result
    gaps = [(b[1] - a[1]) % (1 << 32) for a, b in pairwise(rows)]  # X11 timestamps wrap after ~49.7 days.
    if max(gaps) >= 1 << 31:
        result["error"] = "X11 窗口更新时间回拨"
        return result
    result.update(hz=len(gaps) * 1000 / sum(gaps), interval_ms=stats(gaps))
    return result


def _changes(samples):
    """One first observation per counter value. An unreadable marker never creates a frame."""
    last = None
    for receipt, value, _ in samples:
        if value is not None and value != last:
            yield receipt, value
            last = value


def _pixels(data, begin, end):
    """Use observed counter changes per elapsed sampling time, including any long repetitions."""
    rows = [row for row in data["pixels"] if begin <= row[0] <= end]
    changes = list(_changes(rows))
    valid = sum(r[1] is not None for r in rows)
    result = {"source": "XComposite RenderCount", "samples": len(rows), "invalid": len(rows) - valid,
              "repeats": valid - len(changes), "changes": max(0, len(changes) - 1),
              "read_ms": stats(r[2] * 1e-6 for r in rows),
              "sample_interval_ms": stats((b[0] - a[0]) * 1e-6 for a, b in pairwise(rows))}
    if len(rows) > 1:
        span = (rows[-1][0] - rows[0][0]) * 1e-9
        result["sample_hz"] = (len(rows) - 1) / span
    if valid < 2:
        result["error"] = data.get("pixel_error") or "没有足够的有效计数条读数"
        return result
    # A skipped ID might be an unsampled frame. Never count gaps as measured image changes.
    steps = [(b[1] - a[1]) & 0xFFFF for a, b in pairwise(changes)]
    result.update(first=changes[0], last=changes[-1], hz=len(steps) / span,
                  counter_gaps=sum(step - 1 for step in steps if step < 0x8000),
                  backwards=sum(step >= 0x8000 for step in steps),
                  change_interval_ms=stats((b[0] - a[0]) * 1e-6 for a, b in pairwise(changes)))
    return result


def pair_pixels(data, begin, end, trace, session_id, received=None):
    """Pair by the low 16 bits only in one viewer attempt. Ambiguous wrap candidates remain unmatched."""
    index = {}
    for row in trace:
        if row["session_id"] != session_id or row["source"] != "sitl":
            raise ValueError("视口跟踪与本轮隔离会话不符")
        value = int(row["rendered_frames"]) & 0xFFFF
        index[value] = row if value not in index else None
    sent, viewport, tap = [], [], []
    updates = []
    missing = ambiguous = reversed_clock = 0
    for end_ns, value in _changes(r for r in data["pixels"] if begin <= r[0] <= end):
        if value not in index:
            missing += 1
        elif index[value] is None:
            ambiguous += 1
        else:
            row = index[value]
            rendered_ns, sent_ns = int(row["viewport_mono_ns"]), int(row["sent_mono_ns"])
            if not 0 < sent_ns <= rendered_ns <= end_ns:
                reversed_clock += 1
                continue
            viewport.append((end_ns - rendered_ns) * 1e-6)
            sent.append((end_ns - sent_ns) * 1e-6)
            if received is not None and row["valid"] == "1" and row["stale"] == "0":
                # Compare clocks on the workstation. The simulated delivery clock is
                # unsuitable here and can even run ahead of the physical FDM tap.
                source = int(row["source_frame"])
                if source in received and 0 < received[source] <= sent_ns:
                    tap.append((end_ns - received[source]) * 1e-6)
                    if not updates or updates[-1][1] != source:
                        updates.append((end_ns, source))
    change_hz = None
    if len(updates) >= 2 and updates[-1][0] > updates[0][0]:
        change_hz = (len(updates) - 1) * 1e9 / (updates[-1][0] - updates[0][0])
    return {"matched": len(sent), "missing": missing, "ambiguous": ambiguous, "clock_order_errors": reversed_clock,
            "viewport_to_pixel_ms": stats(viewport), "sent_to_pixel_ms": stats(sent),
            "tap_to_pixel_ms": stats(tap), "visible_truth_samples": len(updates), "visible_truth_hz": change_hz}


def summarize(data, begin, end):
    """Keep dropped submissions, repeat MSCs and refresh gaps distinct from the UST cadence."""
    result = {key: value for key, value in data.items() if key not in ("events", "damage", "pixels")}
    if "damage" in data:
        result["window_updates"] = _updates(data, begin, end)
    if "pixels" in data:
        result["window_pixels"] = _pixels(data, begin, end)
    rows = [row for row in data["events"] if begin <= row[0] <= end]
    shown = [r for r in rows if r[3] != _SKIP]
    result.update(presented=len(shown), skipped=len(rows) - len(shown))
    if len(shown) < 2:
        result.setdefault("error", data.get("present_error") or "缺少非 Skip 的 Pixmap CompleteNotify，无法测量 X11 呈现率")
        return result
    intervals = [(b[1] - a[1]) / 1000 for a, b in pairwise(shown)]
    steps = [b[2] - a[2] for a, b in pairwise(shown)]
    span = (shown[-1][1] - shown[0][1]) / 1e6  # X11 UST is in microseconds.
    if span <= 0 or min(intervals) < 0 or min(steps) < 0:
        result["error"] = "X11 呈现时钟缺失或回拨"
        return result
    result.update(ust_us=[shown[0][1], shown[-1][1]], msc=[shown[0][2], shown[-1][2]],
                  fps=(len(shown) - 1) / span, interval_ms=stats(intervals),
                  distinct_msc_fps=sum(step > 0 for step in steps) / span,
                  repeated_msc=steps.count(0), max_msc_step=max(steps),
                  refresh_gaps=sum(max(0, step - 1) for step in steps))
    return result
