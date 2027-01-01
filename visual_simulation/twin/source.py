"""Translate one frozen station source to self-contained UE display packets.
The timeline is append-only. A slow or late viewer must integrate every physical
drive sample but may skip any number of display frames.
"""

import json
import math
import time
from pathlib import Path

from ground_station_core.qt_ui.preview_scene import PREVIEW_TIMEOUT
from ground_station_core.qt_ui.twin_telemetry import (
    continuous,
    current_sample,
    interpolate,
)

from ..factory.rig import Motion, Rig
from ..geometry import boxes_at
from ..recording import TimelineTail
from ..replay import recording_inputs
from ..scene import load_scene
from ..ue.bridge import display_packet
from .assets import PROTOCOL, Assets, snapshot_settings
from .registration import Registration
from .replay import Replay

# Bounded visual history and point layers leave room for camera matrices in the 64 KiB header.
TRACK_POINTS = 320
MAX_LAYERS = {"trace": TRACK_POINTS, "reference": 144, "path": 160, "obstacles": 64, "cloud": 384,
              "tags": 128, "targets": 128}
# Source and arrival stamps stay as decimal strings through Qt, JSON and UE.
PROVENANCE = ("clock", "kind", "frame_id", "map_id", "origin_id", "stamp_ns", "received_mono_ns", "pose_stamps_ns",
              "fraction", "task_to_local", "pose_age_s", "velocity_age_s", "armed", "autopilot", "segment",
              "lane", "source_us", "record_s")


def _capture_pressure(row):
    """Observe a multi-frame backlog without reacting to configured loss or delivery delay."""
    if row["stream"] == "drops":
        return row["reason"] in ("render", "overload", "archive_overload")
    fps = row["fps"]
    return (row.get("queued", 0) >= 2 or row.get("render_wait_s", 0) * fps >= 1.5
            or (row["latency_s"] - row.get("delay_s", 0)) * fps >= 2.5)


def _points(values, limit):
    """Keep endpoints and millimetre precision for graphics only."""
    if len(values) > limit:
        values = [values[round(i * (len(values) - 1) / (limit - 1))] for i in range(limit)]
    return [[round(x, 3) for x in row] for row in values]


def _append(points, point, limit):
    if point and (not points or math.dist(points[-1], point) >= .015):
        if len(points) >= limit:
            del points[1::2]
        points.append(point[:])


class Trails:
    """Cut traces on loss, skipped invalidations, relocalization or a backwards seek."""

    def __init__(self):
        self.previous = None
        self.command = None
        self.trace, self.reference = [], []

    def update(self, state, cursor, *, live_truth=False):
        """Only the source clock can cut a live FDM trace. Display frames can be skipped."""
        pose = state["pose"]
        received = int(state.get("received_mono_ns") or 0)
        stamp = int(state.get("stamp_ns") or 0)
        segment = state["segment"]
        reset = self.previous is None or pose is None
        if not reset:
            last, wall, source, key, t = self.previous
            reset = (key != segment or cursor < t or received < wall or stamp < source or
                     wall < int(state.get("break_mono_ns") or 0))
            if received != wall:
                reset |= not continuous(last, pose, (received - wall) * 1e-9)
            if stamp != source:
                reset |= not continuous(last, pose, (stamp - source) * 1e-9)
        if reset:
            if not live_truth:
                self.trace.clear()
            self.reference.clear()
        self.previous = None
        if pose is not None:
            self.previous = pose, received, stamp, segment, cursor
            if not live_truth:
                _append(self.trace, pose[:3], TRACK_POINTS)
            command = state.get("command_id"), state.get("mode")
            if self.command != command or not state["reference"]:
                self.reference.clear()
            self.command = command
            _append(self.reference, state["reference"], MAX_LAYERS["reference"])
        return reset


class Source:
    """The worker owns this immutable binding until its station pipe reaches EOF."""

    def __init__(self, request):
        self.mode, self.session = request["source"], request["session_id"]
        self.replay = self.tail = self.truth = self.motion = None
        self.shared_gpu = False
        self.relieve_until = -math.inf
        self.joints = {}
        self.cursor = self.start = self._previous = self._index = 0
        self._rewind = None
        self._segment = 0
        self.paused = False
        self.trails = Trails()
        self.planning = None
        manifest = recorded = rig = scene = None
        model = request["model"]
        if self.mode == "sitl":
            path = Path(request["directory"])
            manifest = json.loads((path / "manifest.json").read_text())
            if (manifest.get("mode") != "sitl" or manifest.get("station_id") != self.session
                    or manifest.get("status") != "running" or path.name != self.session):
                raise ValueError("隔离记录与活动会话不一致")
            recorded, rig = recording_inputs(path, manifest)
            scene = manifest["scene"]
            self.shared_gpu = not request.get("remote") and manifest["experiment"]["video"]["backend"] == "ue"
            streams = ("truth", "drive", "rig")
            self.tail = TimelineTail(path, streams + ("frames", "drops") if self.shared_gpu else streams)
        elif self.mode == "replay":
            replay = self.replay = Replay(Path(request["file"]), request["flight"])
            scene, recorded, rig = replay.scene, replay.identity or None, replay.rig
            if replay.record:
                manifest = replay.record.manifest
                if replay.kind == "truth":
                    model = ""
                if replay.record.streams.get("scans"):
                    from ..workbench.planning import PlanningReplay

                    self.planning = PlanningReplay()
        elif self.mode not in ("edit", "hardware"):
            raise ValueError("观察来源无效")
        if isinstance(model, dict):
            rig, model = model, ""
        sensors = manifest["experiment"].get("sensors", "all") if manifest else "all"
        # A from-log record's virtual lens is not an identification of the logged vehicle.
        if (manifest and manifest["mode"] != "flight" and not rig
                and (manifest.get("camera") or {}).get("name") == "refresh"):
            model = "02"
        if scene is None:
            selected = request["scene"]
            if self.replay and self.replay.binding:
                selected, model, sensors = snapshot_settings(self.replay.binding, selected, model)
            scene = load_scene(selected)
        self.assets = Assets(scene, rig=rig, sensors=sensors, recorded=recorded, model=model)
        if self.replay and self.replay.binding:
            self.assets.check_binding(self.replay.binding)
        self.binding = self.assets.snapshot_binding() if self.mode == "hardware" else {}
        if self.mode == "hardware":
            self.binding.update(model_choice=request.get("model_choice", model), video_hint=request.get("video_hint", ""))
        origin = self.replay.binding if self.replay else self.binding
        self.choice, self.hint = origin.get("model_choice", ""), origin.get("video_hint", "")
        if self.replay and self.replay.kind == "estimate" and not origin:
            self.choice = model
        if any(value not in ("", "01", "02", "03", "04") for value in (self.choice, self.hint)):
            raise ValueError("机型来源无效")
        if self.choice or self.hint:
            claimed = "" if self.choice and self.hint and self.choice != self.hint else self.choice or self.hint
            if self.assets.aircraft != claimed:
                raise ValueError("快照中机型来源冲突，不能使用指定装配")
        self.registration = Registration(self.assets)
        if self.assets.asset and manifest:
            world = self.assets.world
            self.motion = Motion(world, Rig(self.assets.asset, world["origin"]))
        self.label = ""
        self.age = -1.
        self.valid = False

    def joined(self, now):
        """Do not advance playback through the HZ launcher's asset selection and loading."""
        if self.replay:
            self._previous = now

    def catch_up(self):
        """Bound each pass so even a late join can stop promptly without skipping drive history."""
        if self.tail:
            until = time.monotonic() + .02
            for row in self.tail.read():
                if row["stream"] == "truth":
                    if self.truth and not continuous(self.truth["pose"], row["pose"], row["source_s"] - self.truth["source_s"]):
                        self._segment += 1
                        self.trails.trace.clear()
                    # Late subscribers need the flown path, including turns while UE was closed.
                    _append(self.trails.trace, row["pose"][:3], TRACK_POINTS)
                    self.truth = row
                elif row["stream"] == "drive" and self.motion:
                    self.motion.advance(row)
                elif row["stream"] == "rig":
                    self.joints = row.get("gimbals", {})
                elif row["stream"] in ("frames", "drops") and _capture_pressure(row):
                    # Hold the lower cap for one second after delivery. Old events during
                    # a late join must not limit the current view.
                    self.relieve_until = max(self.relieve_until, row["t"] + row.get("latency_s", 0) + 1.)
                if time.monotonic() >= until:
                    return False
        return True

    def _live(self, request, now):
        metadata = request["telemetry"]
        if self.mode == "hardware":
            self.cursor = now - self.start
            return interpolate(metadata, now)
        row = self.truth
        age = now - row["monotonic_ns"] / 1e9 if row else -1.
        live = request["ready"] and 0 <= age <= PREVIEW_TIMEOUT and 0 <= now - request["now"] <= PREVIEW_TIMEOUT
        state = {"pose": None, "velocity": [], "reference": [], "age_s": age, "stamp_ns": "", "received_mono_ns": "",
                     "frame_id": "scene_enu", "map_id": "", "clock": "SITL", "kind": "truth", "segment": str(self._segment),
                     "reason": "仿真状态停更" if row else "等待仿真真值", "progress": [0, 0], "mode": "UNKNOWN"}
        if row:
            self.cursor = row["t"]
            state.update(source_s=row["source_s"], source_frame=row["seq"], stamp_ns=str(row["stamp_ns"]),
                         received_mono_ns=str(row["monotonic_ns"]))
            if live:
                state.update(pose=row["pose"], velocity=row["velocity"], reason="")
                if current_sample(metadata, now):
                    state.update(armed=metadata["armed"], autopilot=metadata["autopilot"],
                                 command_id=metadata["command_id"], mode=metadata["mode"], progress=metadata["progress"])
                    if metadata["frame_id"] == "odom":
                        state["reference"] = metadata["reference"]
                else:
                    state["route"] = []
        return state

    def _play(self, request, now):
        replay = self.replay
        if request["rewind"] != self._rewind:
            self._rewind = request["rewind"]
            self.cursor = 0.
            self.trails = Trails()
        elif not self.paused:
            self.cursor = min(replay.duration, self.cursor + now - self._previous)
        self.paused = request["paused"] or self.cursor >= replay.duration
        self._previous = now
        state = replay.at(self.cursor)
        if replay.record:
            t = state["record_s"]
            if self.motion:
                self.motion.seek(replay.record.streams.get("drive", []), t)
            row = replay.record.at("rig", t, max_age=None)
            self.joints = row.get("gimbals", {}) if row else {}
            if self.planning and set(request["layers"]).intersection(("cloud", "obstacles", "path")):
                self.planning.seek(replay.record, t)
                if (pole := self.planning.cylinder) is not None:
                    state["obstacles"] = [[*pole["center"], pole["size"][0] / 2, pole["size"][2]]]
                for key, values in (("cloud", self.planning.xyz), ("path", self.planning.execution)):
                    if values is not None:
                        stride = max(1, math.ceil(len(values) / MAX_LAYERS[key]))
                        state[key] = values[::stride].tolist()
        return state

    def _state(self, request, now):
        if not self.start:
            self.start = now
        if self.mode == "edit":
            return {"kind": "preview", "pose": None, "reference": [], "velocity": [], "progress": [0, 0], "mode": "PREVIEW",
                    "age_s": -1., "reason": "未连接 · 机位示意", "segment": "preview"}
        if self.replay:
            return self._play(request, now)
        return self._live(request, now)

    def _status(self, state):
        labels = []
        if self.replay:
            labels.append("回放完成" if self.cursor >= self.replay.duration else "暂停回放" if self.paused else "回放")
        if state["kind"] == "estimate":
            labels.append("估计")
            if self.choice and self.hint and self.choice != self.hint:
                labels.append(f"机型冲突 手选{self.choice} 视频{self.hint}")
            elif self.choice:
                labels.append("手选机型")
            elif self.hint:
                labels.append("视频提示")
            if state.get("calibrating"):
                labels.append("校准中")
            labels.extend((self.registration.status(), "转速、云台、植株未知"))
            if state.get("tags"):
                labels.append("Tag 高度示意")
        elif state["kind"] == "truth":
            labels.append("仿真真值")
            if state["mode"] == "UNKNOWN":
                labels.append("控制状态停更")
            if self.cursor < self.relieve_until:
                labels.append("科研排队 · 观察降帧")
            if not self.motion or not self.motion.clock:
                labels.append("转速未知")
            if not self.joints and len(self.assets.fov) > 1:
                labels.append("云台示意")
        if reason := state["reason"]:
            labels.insert(0, reason)
        if self.assets.schematic:
            labels.append("机体示意")
        if self.assets.sketch:
            labels.append("简化场景")
        return " · ".join(labels)

    def packet(self, request, now):
        """Unknown poses use a hidden neutral transform, never the last valid aircraft."""
        state = self._state(request, now)
        if self.mode == "hardware":
            state["tags"] = request.get("tags", [])
        if state.get("calibrating"):
            state["tags"] = []
        cut = self.trails.update(state, self.cursor, live_truth=self.tail is not None)
        self.registration.update(state, self.session, request.get("registration"), cut)
        self.valid = state["pose"] is not None and not state["reason"]
        self.age, self.label = state["age_s"], self._status(state)
        model = self.assets
        pose = state["pose"] if self.valid else [0., 0., model.ground + .1, 0., 0., 0.]
        if self.registration.active:
            pose = self.registration.active.pose(pose)
        row = {"t": self.cursor, "pose": pose}
        if "source_s" in state:
            row["source_s"] = state["source_s"]
        observer = dict(model.identity, source=self.mode, session_id=state.get("session_id", self.session),
                        paused=self.paused, playback_speed=1.)
        if "source_frame" in state:
            observer["source_frame"] = state["source_frame"]
        if self.joints:
            observer["gimbals"] = self.joints
        view = request["view"]
        if view not in ("follow", "free", "top", "nose") and view not in model.fov:
            view = "follow"
        layers = request["layers"]
        data = {k: state[k] for k in PROVENANCE if k in state}
        data.update(v=PROTOCOL, valid=self.valid, airframe=model.model, aircraft_id=model.aircraft,
                    mode=state["mode"], status=self.label, capture_busy=self.cursor < self.relieve_until,
                    view_request=request.get("view_request", 0), sketch=bool(model.sketch),
                    age_s=self.age, velocity=state["velocity"], progress=state["progress"], view=view,
                    ground_z=model.ground, boxes=model.boxes, cameras=model.optical(pose, self.joints), layers=layers)
        if self.valid or self.mode == "edit":
            route = state.get("route", request.get("route", model.route))
            if "route" in layers:
                data["route"] = _points(route, 256)
            if "obstacles" in layers and model.dynamic and state["kind"] != "estimate":
                data["moving"] = [[*o["center"], *o["size"]] for o in boxes_at(model.dynamic, self.cursor)]
            overlays = {"trace": self.trails.trace, "reference": self.trails.reference}
            if state["kind"] != "estimate":
                overlays.update(tags=model.tags, targets=model.targets)
            for key, limit in MAX_LAYERS.items():
                if key in layers:
                    data[key] = _points(overlays.get(key, state.get(key, request.get(key, []))), limit)
            self.registration.apply(data)
            if state["kind"] == "estimate" and data.get("tags"):
                # The production tag reference is XY only. Keep world Z in the
                # source log, draw these markers on the selected scene floor.
                for tag in data["tags"]:
                    tag[2] = model.ground
        self._index += 1
        data["sent_mono_ns"] = str(time.monotonic_ns())
        # Never evict route points, camera transforms, identities or physical obstacles.
        for optional in ("cloud", "path", "trace", "reference", "targets", "tags", None):
            try:
                return display_packet(model.site, self._index, row, self.motion, observer, data)
            except ValueError as exc:
                if optional is None or "64 KiB" not in str(exc):
                    raise
                data.pop(optional, None)
