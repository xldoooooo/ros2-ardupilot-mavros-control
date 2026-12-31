"""Replay local ArduPilot DataFlash flights through the virtual camera.

Use logged EKF poses on the FCU log clock. Never infer vehicle truth, camera
exposure times or original Odin raw measurements from an estimator record.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
from itertools import groupby
from math import hypot, isfinite, radians

from .camera import Renderer, camera_transform
from .coordinates import wrap
from .flight_log import open_log
from .flight_rows import replay_rows
from .frames import store_frame
from .sensors import Exposures

# ArduCopter EV ids. A land detector transition does not imply an ARM edge.
NOT_LANDED, LAND_COMPLETE = 28, 18


@dataclass
class Flight:
    """One ARM interval, kept separate even when several share the same file."""

    start_us: int
    end_us: int | None = None
    ekf: list = field(default_factory=list)
    extnav: list = field(default_factory=list)
    events: list = field(default_factory=list)

    def summary(self):
        """Describe logged coverage without assuming a given route or altitude."""
        end = self.end_us if self.end_us is not None else self.ekf[-1]["source_us"]
        return {
            "start_us": self.start_us,
            "end_us": self.end_us,
            "duration_s": (end - self.start_us) / 1e6,
            "samples": len(self.ekf),
            "lanes": sorted({r["lane"] for r in self.ekf}),
            "max_speed_xy_m_s": max(hypot(*r["velocity"][:2]) for r in self.ekf),
            "bounds_m": [[min(axis), max(axis)] for axis in zip(*(r["pose"][:3] for r in self.ekf))],
        }


@dataclass
class Airborne(Flight):
    """An EV interval, with a link to the actual ARM interval only when observed."""

    arm_number: int | None = None


class _Intervals:
    """Keep historical ARM numbers independent from the observed airborne segments."""

    def __init__(self):
        self.flights = []
        self.segments = []
        self.armed = self.air = None

    def edge(self, row):
        """A disarm can precede EV 18. Never infer the landing time from disarm."""
        t = int(row.TimeUS)
        if row.get_type() == "ARM":
            if row.ArmState and self.armed is None:
                self.air = None  # Leave an earlier unclosed segment incomplete.
                self.armed = Flight(t)
                self.flights.append(self.armed)
            elif not row.ArmState and self.armed is not None:
                self.armed.end_us = t
                self.armed = None
        elif row.Id == NOT_LANDED:
            self.air = Airborne(t, arm_number=len(self.flights) if self.armed else None)
            self.segments.append(self.air)
        elif row.Id == LAND_COMPLETE and self.air is not None:
            self.air.end_us = t
            self.air = None


def intervals(path):
    """List both kinds of boundary using only ARM and EV columns, even without valid poses."""
    edges = _Intervals()
    with open_log(path, allow_truncated_tail=True) as log:
        for row in replay_rows(log, edges_only=True):
            edges.edge(row)
    linked = {s.arm_number for s in edges.segments}
    choices = []
    for kind, tracks in (("ARM", edges.flights), ("EV", edges.segments)):
        for number, track in enumerate(tracks, 1):
            label = f"{kind} {number}"
            if track.end_us is None:
                label += " · 未闭合"
            else:
                label += f" · {(track.end_us - track.start_us) / 1e6:.2f} s"
            if kind == "EV":
                label += f" · ARM {track.arm_number}" if track.arm_number else " · 缺少 ARM 起点"
            elif number not in linked:
                label += " · 未记录离地"
            choice = {"kind": kind, "number": number, "start_us": track.start_us,
                      "end_us": track.end_us, "label": label}
            if kind == "EV":
                choice["arm_number"] = track.arm_number
            choices.append(choice)
    return choices


def _pose(east, north, down, roll, pitch, yaw):
    """NED/FRD in degrees to the same ENU/FLU convention as the SITL feed."""
    return [east, north, -down, radians(roll), -radians(pitch), wrap(radians(90 - yaw))]


def _with_primary(rows):
    """An XKF4 can follow XKF1 at the same sample time during a lane switch."""
    primary = None
    for stamp, group in groupby(rows, key=lambda row: int(row.TimeUS)):
        samples = list(group)
        for row in samples:
            if row.get_type() == "XKF4":
                primary = int(row.PI)
        for row in samples:
            yield stamp, row, primary


def split_flights(rows, *, airborne=False):
    """Select the primary EKF in ARM intervals or the separate EV observation view."""
    edges = _Intervals()
    current = mode = None
    for t, row, primary in _with_primary(rows):
        kind = row.get_type()
        if kind in ("ARM", "EV"):
            edges.edge(row)
            selected = edges.air if airborne else edges.armed
            if selected is not None and selected is not current and mode is not None:
                selected.events.append((t, "mode", mode))
            current = selected
        elif kind == "MODE":
            if mode != row.ModeNum and current is not None:
                current.events.append((t, "mode", row.ModeNum))
            mode = row.ModeNum
        elif current is not None and t >= current.start_us:
            if kind == "XKF1" and row.C == primary:
                pose = _pose(row.PE, row.PN, row.PD, row.Roll, row.Pitch, row.Yaw)
                velocity = [row.VE, row.VN, -row.VD]
                if not all(map(isfinite, pose + velocity)):
                    continue
                if current.ekf:
                    prev = current.ekf[-1]
                    if t <= prev["source_us"]:
                        raise ValueError("同一航次的主 EKF 时间没有递增，请核对日志时钟或重启边界")
                    if primary != prev["lane"]:
                        current.events.append((t, "lane", primary))
                current.ekf.append({"source_us": t, "pose": pose, "velocity": velocity, "lane": primary})
            elif kind == "VISP":
                pose = _pose(row.PY, row.PX, row.PZ, row.R, row.P, row.Y)
                if all(map(isfinite, pose)):
                    current.extnav.append({"source_us": t, "pose": pose, "valid": not getattr(row, "Ign", False),
                                           "remote_us": getattr(row, "RTimeUS", None),
                                           "reset": getattr(row, "Rst", None)})
    if airborne:
        if not edges.segments:
            raise ValueError("BIN 没有 EV 28 离地记录，无法分离空中片段")
        return edges.segments
    if not edges.flights:
        raise ValueError("BIN 没有 ARM 开始记录，无法分离航次")
    return edges.flights


def read_flights(path, *, airborne=False):
    """Load complete frames from a finished local log, preserving file order."""
    with open_log(path, allow_truncated_tail=True) as log:
        rows = replay_rows(log, airborne=airborne)
    return split_flights(rows, airborne=airborne)


def run(rec, flight):
    """Render only at logged pose times. Export a full-rate, unclipped and unscaled track."""
    m = rec.manifest
    video = m["experiment"]["video"]
    renderer = Renderer(m["scene"], m["image_camera"])
    exposures = Exposures(video, m["seed"])
    rec.event("flight", "实飞 EKF 轨迹开始 · 虚拟下视画面", t=0.)
    if isinstance(flight, Airborne):
        rec.event("EV", "飞控标记离地", t=0., source_us=flight.start_us, event_id=NOT_LANDED)
    for stamp, kind, value in flight.events:
        detail = f"主 EKF 切至 {value}" if kind == "lane" else f"飞行模式 {value}"
        rec.event(kind, detail, t=(stamp - flight.start_us) / 1e6, source_us=stamp)
    for stream, rows in (("extnav", flight.extnav), ("ekf", flight.ekf)):
        for row in rows:
            stamp = row["source_us"] * 1000
            t = (row["source_us"] - flight.start_us) / 1e6
            # Availability means the log entry exists, not a measured ROS arrival.
            rec.append(stream, t, **row, clock="fcu_log", stamp_ns=stamp, arrival_ns=stamp)
    with (rec.path / "track.csv").open("x", newline="", encoding="utf-8") as fd:
        writer = csv.writer(fd)
        writer.writerow(("time_us", "t_s", "lane", "x_m", "y_m", "z_m", "roll_rad", "pitch_rad",
                         "yaw_rad", "vx_m_s", "vy_m_s", "vz_m_s"))
        for row in flight.ekf:
            t = (row["source_us"] - flight.start_us) / 1e6
            pose = row["pose"]
            writer.writerow((row["source_us"], t, row["lane"], *pose, *row["velocity"]))
            exposure = exposures.due(t)
            if exposure is None:
                continue
            # An EKF altitude can go below the selected plane near landing. Do not lift the track.
            _, centre = camera_transform(pose, renderer.camera["T_fcu_camera"])
            if exposure["lost"] or centre[2] <= m["scene"]["ground_z"]:
                reason = "model" if exposure["lost"] else "camera_below_ground"
                rec.append("drops", t, **exposure, reason=reason)
                continue
            stamp = row["source_us"] * 1000
            frame, _ = store_frame(rec, renderer, pose, exposure, t, stamp, mjpeg=True)
            frame["clock"] = "fcu_log"
            rec.append("frames", **frame, pose_source="XKF1", source_us=row["source_us"],
                       latency_s=frame["delay_s"], arrival_ns=stamp + round(frame["delay_s"] * 1e9),
                       speed=None)
    duration = flight.summary()["duration_s"]
    if isinstance(flight, Airborne):
        end = "空中片段未闭合，缺少 EV 18 落地记录"
        if flight.end_us is not None:
            rec.event("EV", "飞控标记落地", t=duration, source_us=flight.end_us, event_id=LAND_COMPLETE)
            end = "空中片段结束"
    else:
        end = "实飞记录结束" if flight.end_us is not None else "日志结束，缺少 ARM 结束记录"
    rec.event("flight", end, t=duration)
