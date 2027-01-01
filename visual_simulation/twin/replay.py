"""Offline, read-only observation of one DataFlash flight, recording or station snapshot stream.
The playback cursor starts at the first pose. Original clock values remain on each sample.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from bisect import bisect_right
from itertools import pairwise
from pathlib import Path

from ground_station_core.models import FlightMode
from ground_station_core.qt_ui.preview_scene import PREVIEW_TIMEOUT, task_projection
from ground_station_core.qt_ui.twin_telemetry import (
    INVALID,
    blend_pose,
    command_segment,
    continuous,
    current_sample,
    interpolate,
    same_stream,
)
from ground_station_core.vehicle_telemetry import _REMOTE_MODE_MAP

from ..recording import TIME, Recording, sha256
from ..replay import recording_inputs


def _token(value: str) -> str:
    """Keep portable acquisition IDs, never forward a filename or an endpoint."""
    if re.fullmatch(r"[A-Za-z0-9_-]{1,128}", value):
        return value
    return hashlib.sha256(value.encode()).hexdigest()[:16]


def _vector(values, size=3):
    return (isinstance(values, (list, tuple)) and len(values) == size
            and all(type(v) in (int, float) and math.isfinite(v) for v in values))


def _stamp(value):
    """Never substitute an offline log's wall clock for a missing reception stamp."""
    return str(value) if type(value) is int and value >= 0 else ""


def _valid(row):
    return row.get("valid", True) is True and _vector(row.get("pose"), 6)


def _connected(a, b):
    """Separate EKF lanes and clock segments, even if a seek skips the gap itself."""
    if not _valid(a) or not _valid(b) or a.get("lane") != b.get("lane") or a.get("clock") != b.get("clock"):
        return False
    intervals = [b["t"] - a["t"]]
    for key, scale in (("source_s", 1.), ("stamp_ns", 1e9)):
        if a.get(key) is not None and b.get(key) is not None:
            if not _vector((a[key], b[key]), 2):
                return False
            intervals.append((b[key] - a[key]) / scale)
    return continuous(a["pose"], b["pose"], *intervals)


def _validate_projection(data):
    """Check the same closed set of display values as a live projection before playback."""
    history = data["samples"]
    if (data["frame_id"] not in ("odom", "map", "unknown")
            or not re.fullmatch(r"(?:[a-f0-9]{16})?", data["map_id"])
            or any(not re.fullmatch(r"(?:[a-f0-9]{16})?", data.get(key, "")) for key in ("origin_id", "command_id"))
            or not isinstance(data.get("calibrating", False), bool)
            or data["mode"] not in FlightMode.__members__
            or not re.fullmatch(r"[a-zA-Z0-9 _-]{0,24}", data["autopilot"])
            or not re.fullmatch(r"[0-9]{0,20}", data["stamp_ns"])
            or not re.fullmatch(r"[0-9]{0,20}", data["break_mono_ns"])
            or data["reason"] != "" and data["reason"] not in INVALID.values()
            or not _vector([data["received"], data["pose_age_s"], data["velocity_age_s"]])
            or not isinstance(data["armed"], bool) or not _vector(data["progress"], 2)
            or any(type(v) is not int or v < 0 for v in data["progress"])
            or data["reference"] != [] and not _vector(data["reference"])
            or not isinstance(history, list) or len(history) > 4
            or not data["reason"] and (not history or data["frame_id"] == "unknown")):
        raise ValueError
    if data["task_to_local"] != [] or (data["frame_id"] == "map" and not data["reason"]):
        task_projection(data["task_to_local"])
    for sample in history:
        if (not _vector(sample["pose"], 6) or not math.isfinite(sample["received"])
                or not re.fullmatch(r"[0-9]{0,20}", sample["stamp_ns"])
                or sample["velocity"] != [] and not _vector(sample["velocity"])):
            raise ValueError
    if history and (history[-1]["received"] != data["received"] or history[-1]["stamp_ns"] != data["stamp_ns"]):
        raise ValueError
    if not all(same_stream(a, b) for a, b in pairwise(history)):
        raise ValueError


def _snapshots(path):
    """Read only the station's projected values. Never hydrate telemetry or a control client."""
    with path.open(encoding="utf-8") as stream:
        previous = -math.inf
        for number, line in enumerate(stream, 1):
            try:
                row = json.loads(line)
                t, now = row["t"], row["now"]
                if not (_vector([t, now], 2) and t >= previous and now >= 0):
                    raise ValueError
                previous = t
                row["session_id"] = _token(row["session_id"])
                for key, width in (("route", 3), ("tags", 4), ("path", 3), ("obstacles", 5), ("cloud", 3)):
                    layer = row.get(key, [])
                    if not isinstance(layer, list) or any(not _vector(p, width) for p in layer):
                        raise ValueError
                _validate_projection(row["telemetry"])
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f"第 {number} 行不是有效的地面站数字孪生快照") from exc
            yield row


def _same_session(a, b):
    """Seeks skipping a disconnection or a clock restart must still clear the track."""
    left, right = a["telemetry"], b["telemetry"]
    if (a["session_id"] != b["session_id"] or a["now"] > b["now"]
            or left["reason"] or right["reason"]
            or left["frame_id"] != right["frame_id"] or left["map_id"] != right["map_id"]
            or left.get("origin_id") != right.get("origin_id")
            or round(left["received"] * 1e9) < int(right["break_mono_ns"] or 0)):
        return False
    before, after = left["samples"][-1], right["samples"][-1]
    return before == after or same_stream(before, after)


class Replay:
    """Read recorded state at an arbitrary cursor, independently of the live station."""

    def __init__(self, path: Path, flight_index=0):
        path = Path(path).expanduser()
        self.scene = self.rig = self.record = None
        self.identity = {}
        self.binding = {}
        self.kind = "estimate"
        self.flight_count = 1
        self._modes = []
        self._routes = []
        self._snapshots = False
        if path.name == "timeline.jsonl" and (path.parent / "manifest.json").is_file():
            path = path.parent
        if path.suffix.lower() == ".bin":
            self._load_flight(path, flight_index)
        elif path.suffix.lower() == ".jsonl":
            self._snapshots = True
            self._rows = list(_snapshots(path))
            self.session_id = self._rows[0]["session_id"] if self._rows else ""
            for i, row in enumerate(self._rows):
                keys = ("layout_hash", "model", "rig_hash", "camera_ids", "scene_key", "model_choice", "video_hint")
                binding = {k: row.pop(k) for k in keys if k in row}
                if i and self.binding != binding:
                    raise ValueError("同一份快照内的场地或机型装配发生变化，不能混用")
                self.binding = binding
        else:
            self._load_record(path)
        if not self._rows:
            raise ValueError("记录没有可用的位姿或快照")
        self._origin = self._rows[0]["t"]
        self.duration = self._rows[-1]["t"] - self._origin
        connected = _same_session if self._snapshots else _connected
        self._breaks = [i for i, (a, b) in enumerate(pairwise(self._rows), 1) if not connected(a, b)]

    def _load_flight(self, path, index):
        """Preserve original ARM numbering and principal EKF samples in FCU log time."""
        from ..flight import read_flights

        flights = read_flights(path)
        self.flight_count = len(flights)
        if type(index) is not int or not 0 <= index < len(flights):
            raise ValueError(f"BIN 仅含 {len(flights)} 个 ARM 航次")
        flight = flights[index]
        if not flight.ekf:
            raise ValueError(f"ARM {index + 1} 没有可用的主 EKF 位姿，请选择其他航次")
        self.session_id = f"{sha256(path)[:16]}-arm-{index + 1}"
        self._rows = flight.ekf
        for row in self._rows:
            row.update(t=(row["source_us"] - flight.start_us) / 1e6, stamp_ns=row["source_us"] * 1000)
        self._modes = [((t - flight.start_us) / 1e6, value) for t, name, value in flight.events if name == "mode"]

    def _load_record(self, path):
        """Use frozen scene, rig and route revisions from the same verified recording."""
        from ..workbench.routes import replay_routes

        record = self.record = Recording(path)
        self.identity, self.rig = recording_inputs(record.path, record.manifest)
        self.scene = record.manifest["scene"]
        self.session_id = _token(self.identity.get("session_id") or record.manifest.get("station_id")
                                 or self.identity.get("run_id") or sha256(record.path / "manifest.json")[:16])
        self._rows = record.streams[record.pose_stream]
        if any(not math.isfinite(row["t"]) for row in self._rows):
            raise ValueError("记录位姿的时间无效")
        if record.pose_stream == "truth":
            self.kind = "truth"
            self._routes = replay_routes(record, self.scene)

    def station_samples(self):
        """Take the latest measured status once per source stamp, without UI interpolation.
        Return rows relative to the first source stamp, zero-based cut indices and session/frame/map.
        """
        if not self._snapshots:
            raise ValueError("需要地面站 JSONL 快照")
        rows, cuts = [], set()
        breaks = set(self._breaks)
        identity = origin = None
        pending = False
        for index, packet in enumerate(self._rows):
            data = packet["telemetry"]
            stamp = int(data["stamp_ns"] or 0)
            pending |= index in breaks
            if not stamp or not current_sample(data, packet["now"]) or data.get("calibrating"):
                pending = True
                continue
            key = packet["session_id"], data["frame_id"], data["map_id"]
            if not rows:
                identity, origin = key, stamp
            elif identity != key or stamp < rows[-1]["stamp_ns"]:
                raise ValueError("快照跨会话、定位系、地图或源时钟回拨，请使用单一连续定位段")
            elif stamp == rows[-1]["stamp_ns"]:
                continue
            if rows and pending:
                cuts.add(len(rows))
            pending = False
            measured = data["samples"][-1]
            rows.append(dict(measured, t=(stamp - origin) / 1e9, stamp_ns=stamp, reference=data["reference"],
                             origin_id=data.get("origin_id", "")))
        if not rows:
            raise ValueError("快照没有有效源戳，不能以地面接收时间代替")
        return rows, cuts, identity

    def at(self, t: float) -> dict:
        """Keep original source stamps. Never substitute playback time for measured arrival."""
        if not math.isfinite(t):
            raise ValueError("回放时刻无效")
        cursor = self._rows[-1]["t"] if t >= self.duration else self._origin + max(0., t)
        index = bisect_right(self._rows, cursor, key=TIME) - 1
        row = self._rows[index]
        position = bisect_right(self._breaks, index)
        if self._snapshots:
            state = interpolate(row["telemetry"], row["now"] + (cursor - row["t"]))
            session = row["session_id"]
            for key in ("route", "tags", "path", "obstacles", "cloud"):
                state[key] = row.get(key, [])
            return dict(state, session_id=session, segment=f"{session}-{state['segment']}-{position}",
                        record_s=cursor)
        estimate = self.kind == "estimate"
        clock = row.get("clock") if row.get("clock") in ("SITL", "sample") else "simulation"
        result = {
            "pose": None, "velocity": [], "reference": [], "progress": [0, 0], "mode": "REPLAY", "age_s": -1.,
            "stamp_ns": _stamp(row.get("stamp_ns")), "received_mono_ns": _stamp(row.get("monotonic_ns")),
            "clock": "fcu_log" if estimate else clock,
            "frame_id": "fcu_local" if estimate else "scene_enu", "map_id": "", "kind": self.kind,
            "session_id": self.session_id, "segment": f"{self.session_id}-{position}", "record_s": cursor,
            "reason": "", "route": [],
        }
        if not _valid(row) or cursor - row["t"] > PREVIEW_TIMEOUT:
            return dict(result, reason="记录位姿缺失或间隔过长")
        pose = list(row["pose"])
        velocity = list(row["velocity"]) if _vector(row.get("velocity")) else []
        if (index + 1 < len(self._rows) and cursor > row["t"]
                and (position == len(self._breaks) or self._breaks[position] != index + 1)):
            after = self._rows[index + 1]
            fraction = (cursor - row["t"]) / (after["t"] - row["t"])
            pose = blend_pose(pose, after["pose"], fraction)
            end_velocity = after["velocity"] if _vector(after.get("velocity")) else []
            velocity = [a + (b - a) * fraction for a, b in zip(velocity, end_velocity)]
            result.update(pose_stamps_ns=[result["stamp_ns"], _stamp(after.get("stamp_ns"))], fraction=fraction)
        result.update(pose=pose, velocity=velocity)
        if estimate:
            for key in ("lane", "source_us"):
                if type(row.get(key)) is int:
                    result[key] = row[key]
            mode_index = bisect_right(self._modes, cursor, key=lambda item: item[0]) - 1
            if mode_index >= 0:
                result["mode"] = f"MODE {self._modes[mode_index][1]}"
        else:
            self._simulation_state(result, row, cursor)
        return result

    def _simulation_state(self, result, row, cursor):
        """Reference, progress and plans are separate from measured vehicle position."""
        if type(row.get("source_s")) in (int, float) and math.isfinite(row["source_s"]):
            result["source_s"] = row["source_s"]
        if type(row.get("seq")) is int:
            result["source_frame"] = row["seq"]
        if status := self.record.at("status", cursor):
            mode = _REMOTE_MODE_MAP.get(status.get("control_mode"))
            result["mode"] = mode.name if mode else "REPLAY"
            identity = tuple(status.get(k) for k in
                             ("active_command_source_id", "active_command_lease_generation", "active_command_sequence"))
            result["command_id"] = command_segment(result["mode"], identity)
            if type(status.get("armed")) is bool:
                result["armed"] = status["armed"]
            progress = [status.get("waypoint_index", 0), status.get("waypoint_count", 0)]
            if all(type(v) is int and v >= 0 for v in progress):
                result["progress"] = progress
        ref = self.record.at("reference", cursor)
        if ref and _vector(ref.get("pose"), 6):
            result["reference"] = ref["pose"][:3]
        scene = self.scene
        for route in self._routes:
            if route.time > cursor:
                break
            scene = route.scene
        result["route"] = [[p["x"], p["y"], p["z"]] for p in scene.get("waypoints", ())]
