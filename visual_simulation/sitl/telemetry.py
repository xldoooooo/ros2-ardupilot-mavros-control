"""Observe the private SITL link, verify FCU configuration and record simulator evidence."""

from __future__ import annotations

import math
import queue
import threading
import time
from collections import deque

from ..mavlink_io import load
from .isolation import check_namespace
from .parameters import HOME, REQUIRED, fcu_parameters

# MAVLink GPS_GLOBAL_ORIGIN uses degrees × 1e7 and millimetres above MSL.
_ORIGIN = [round(HOME[0] * 1e7), round(HOME[1] * 1e7), round(HOME[2] * 1000)]


class Telemetry:
    """Keep the evidence stream independent of MAVROS control and the Odin input."""

    def __init__(self, rec):
        check_namespace()
        self.rec = rec
        self.parameters = {}
        params = fcu_parameters(rec.manifest["experiment"])
        self.required = {**REQUIRED, **{k: params[k] for k in ("VISO_POS_M_NSE", "VISO_YAW_M_NSE")}}
        self.origin = None
        self.heartbeat = False
        self.prearm = False
        self.sim_messages = 0
        self.invalid_states = 0
        self.motors = bool(rec.manifest["scene"].get("world", {}).get("crop"))
        # FDM arrives in batches. Retain earlier samples for earlier FDM receipts.
        self.esc, self.pwm = deque(maxlen=64), deque(maxlen=64)
        self.next_poll = 0.0
        self.error = None
        self.stop = threading.Event()
        self.requests = queue.SimpleQueue()
        self.link = load().Connection(5760)
        self.reader = threading.Thread(target=self._monitor, daemon=True)
        self.reader.start()

    def _monitor(self):
        """One consumer owns all writes. The native callback timestamps samples before Python runs."""
        try:
            while not self.stop.is_set():
                for arrival, kind, data in self.link.receive():
                    self._handle(arrival, kind, data)
                if self.heartbeat and time.monotonic() >= self.next_poll:
                    self._poll()
                while not self.requests.empty():
                    left, duration = self.requests.get_nowait()
                    self.link.set_shove(-left, round(duration * 1000))
                    self.rec.event("shove", "SITL 机体左向加速度", acceleration_m_s2=left, duration_s=duration)
        except Exception as exc:  # noqa: BLE001 - re-raised by the main mission loop.
            self.error = exc

    def close(self):
        self.stop.set()
        self.reader.join()
        self.link.close()
        stats = self.link.stats()
        if stats["bad_frames"]:
            self.rec.event("telemetry", "遥测已丢弃无效帧，请核对记录", **stats)
        self.rec.update(telemetry=dict(transport="libmavconn", sim_messages=self.sim_messages,
                                       invalid_states=self.invalid_states, **stats))

    def motor_sample(self, receipt):
        """Prefer a recent four-channel ESC sample. Ignore unimplemented SITL zero RPM."""
        data = {}
        for name, history in (("outputs", self.pwm), ("rpm", self.esc)):
            for arrival, values in reversed(tuple(history)):
                if arrival <= receipt:
                    if receipt - arrival < 250_000_000:
                        data[name] = values
                        data[name + "_arrival_ns"] = arrival
                    break
        return data

    def _handle(self, arrival, kind, data):
        """Apply one validated message in wire order, retaining its actual arrival time."""
        if kind == "HEARTBEAT" and not self.heartbeat:
            self.link.subscribe(self.motors)
            self.heartbeat = True
        elif self.motors and kind == "SERVO_OUTPUT_RAW":
            self.pwm.append((arrival, data))
        elif self.motors and kind == "ESC_TELEMETRY_1_TO_4":
            # This SITL build can publish all-zero placeholders even in flight.
            if self.esc or any(data):
                self.esc.append((arrival, data))
        elif kind == "SYS_STATUS":
            self.prearm = data
        elif kind == "SIM_STATE":
            # No source time. SIM_STATE is evidence only and never drives Odin.
            if not all(math.isfinite(v) for k, v in data.items() if k != "mavpackettype"):
                self.invalid_states += 1
                if self.invalid_states == 1:
                    self.rec.event("telemetry", "已跳过含非有限值的 SIM_STATE 样本")
                return
            self.sim_messages += 1
            self.rec.append("sim_state", self.rec.seconds(arrival), arrival_ns=arrival, sample_ns=None, **data)
        elif kind == "STATUSTEXT":
            self.rec.event("fcu", data, t=self.rec.seconds(arrival))
        elif kind == "PARAM_VALUE":
            name, value = data
            if not math.isfinite(value):
                if name in self.required:
                    raise RuntimeError(f"{name} 读回非有限值 {value}")
                self.rec.event("telemetry", "已跳过非有限参数值", parameter=name)
                return
            self.parameters[name] = value
            if name in ("SIM_SHOVE_Y", "SIM_SHOVE_TIME"):
                self.rec.event("force_readback", "模拟器确认受力参数", parameter=name, value=value)
        elif kind == "GPS_GLOBAL_ORIGIN":
            self.origin = data

    def _poll(self):
        """Retry only missing readbacks, once per second after the first verified heartbeat."""
        self.next_poll = time.monotonic() + 1.0
        for name in self.required.keys() - self.parameters.keys():
            self.link.read_parameter(name)
        if self.origin is None:
            self.link.set_origin(time.time_ns() // 1000, *_ORIGIN)

    def ready(self):
        """Reject mismatched origin or EKF parameters before the simulated mission starts."""
        if self.error:
            raise self.error
        if not (self.heartbeat and self.origin and self.sim_messages):
            return False
        if not self.parameters.keys() >= self.required.keys():
            return False
        if self.origin != _ORIGIN:
            raise RuntimeError(f"EKF 原点与仿真 Home 不符 {self.origin}")
        for key, expected in self.required.items():
            if not math.isclose(self.parameters[key], expected, rel_tol=1e-6):
                raise RuntimeError(f"{key} 期望 {expected}，读回 {self.parameters[key]}")
        return True

    def shove(self, left, duration):
        """Apply a physical FRD-frame SITL acceleration, independent of Odin."""
        self.requests.put((left, duration))
