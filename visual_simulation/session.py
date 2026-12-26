"""Simulation-only V5 backend. This process owns no ROS context or hardware transport."""

from __future__ import annotations

import json
import socket
import subprocess
import sys
import threading
from collections import deque
from pathlib import Path
from uuid import uuid4

from ground_station_core.event_log import LogLevel
from ground_station_core.models import (
    CalibrationConfig,
    CommandResult,
    FlightMode,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ground_station_core.process_manager import CleanupReport

from .camera import load_camera, scene_camera
from .experiment import load_experiment, navigation_lenses
from .recording import ROOT, write_json
from .scene import load_scene
from .sitl.isolation import DOMAIN, spawn
from .sitl.station_link import check_profile, route_rows, strategies


def decode_snapshot(data):
    """Restore the immutable types expected by the production UI."""
    data = dict(data)
    for key, kind in (
        ("active_mode", FlightMode),
        ("flight_strategy", WaypointFlightStrategy),
        ("active_reference_generator", WaypointReferenceGenerator),
        ("locked_reference_generator", WaypointReferenceGenerator),
        ("active_tracking_controller", WaypointTrackingController),
        ("locked_tracking_controller", WaypointTrackingController),
    ):
        data[key] = kind(data[key])
    for key in ("task_position", "task_velocity", "task_to_local"):
        if data[key] is not None:
            data[key] = tuple(data[key])
    if config := data.get("calibration_config"):
        data["calibration_config"] = CalibrationConfig(**dict(config, tag_ids=frozenset(config["tag_ids"])))
    return VehicleSnapshot(**data)


class Session:
    """The only command sender. The monitor window has no reference to this object."""

    simulation_only = True
    domain_id = DOMAIN
    source_id = "visual-isolated-sitl"

    def __init__(self, root, scene="fuyang", experiment="fuyang", seed=42):
        self.root = Path(root).resolve()
        self.scene = load_scene(scene)
        self.options = load_experiment(experiment)
        # In V5 this provisions the protocol only. A move always requires the
        # operator's explicit checkbox for this particular waypoint submission.
        if experiment in ("fuyang", "multi"):
            self.options["tag_search"] = True
        self.seed = seed
        self.strategies = strategies(self.options, self.scene)
        self.path = self.channel = self.worker = self.viewer = None
        self.thread = None
        self.lock = threading.RLock()
        self._snapshot = VehicleSnapshot()
        self._results = deque(maxlen=2048)
        self.sequence = self.number = 0
        self.ready = self.busy = self.stopping = False
        self.error = ""
        self.tags = {}
        self.truth = None
        self.elapsed = 0.0

    def snapshot(self):
        return self._snapshot

    def results_after(self, sequence):
        with self.lock:
            return [r for r in self._results if r.sequence > sequence]

    def initialize_simulation(self, status, done):
        """Create one fresh, named namespace. A second click cannot start another."""
        with self.lock:
            if self.busy or self.worker is not None or (self.thread and self.thread.is_alive()):
                return False
            self.busy = True
            self.stopping = False
            self.error = ""
            self.id = uuid4().hex
            self.path = self.root / self.id
            self.draft = None
            self.tags = {}
            self.revision = self.number = 0
            self.truth = None
            self.elapsed = 0.0
            self._results.clear()
            self._snapshot = VehicleSnapshot()
            self.thread = threading.Thread(target=self._run, args=(status, done), daemon=True)
            self.thread.start()
        return True

    def _run(self, status, done):
        """Receive display data outside the Qt thread, retaining every command outcome."""
        notified = False
        try:
            status(LogLevel.INFO, f"隔离 SITL · 等待 EKF/传感器/飞前自检 · {self.path}")
            if self.options["camera_rig"]:
                physical, assumed = navigation_lenses(self.options)
            else:
                lens = load_camera("refresh")
                physical = scene_camera(self.scene, lens)
                assumed = load_camera(self.options["calibration"] or lens)
            spec = {
                "path": str(self.path),
                "scene": self.scene,
                "camera": physical,
                "calibration": assumed,
                "mode": "sitl",
                "experiment": self.options,
                "seed": self.seed,
                "station_id": self.id,
            }
            self.channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            with peer, self.lock:
                if self.stopping:
                    return
                self.worker = spawn(spec, control=peer)
            while packet := self.channel.recv(262144):
                frame = json.loads(packet)
                if frame["session"] != self.id:
                    raise ValueError("仿真工作进程会话不一致")
                snapshot = decode_snapshot(frame["snapshot"])
                with self.lock:
                    self._snapshot = snapshot
                    self.truth = frame["truth"]
                    self.elapsed = frame["time"]
                    for row in frame["results"]:
                        self.sequence += 1
                        self._results.append(CommandResult(**dict(row, sequence=self.sequence)))
                if not notified and not self.stopping:
                    self.ready = notified = True
                    self.busy = False
                    choices = " / ".join(item.label for item in self.strategies.values())
                    done(True, f"隔离仿真就绪 · {choices} · 上位机关闭 · {self.path}")
        except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
            self.error = f"仿真连接失败 · {exc}"
        finally:
            with self.lock:
                self.ready = False
                if self.channel:
                    self.channel.close()
            if self.worker:
                self.worker.stdin.close()
                self.worker.wait()
                # The peer closes before the worker writes the terminal manifest.
                if not self.stopping and not self.error:
                    try:
                        manifest = json.loads((self.path / "manifest.json").read_text())
                        self.error = manifest.get("error") or "仿真进程意外断开"
                    except (OSError, ValueError) as exc:
                        self.error = f"仿真断开，终态记录不可用 · {exc}"
            self._close_viewer()
            with self.lock:
                self._snapshot = VehicleSnapshot()
                self.truth = None
                self.channel = None
                self.worker = None
                self.busy = False
            if self.error and not self.stopping:
                done(False, self.error)

    def _send(self, op, **data):
        with self.lock:
            if op != "stop" and (not self.ready or self.stopping):
                raise ValueError("隔离会话未就绪")
            self.number += 1
            packet = dict(session=self.id, number=self.number, op=op, **data)
            try:
                self.channel.send(json.dumps(packet, allow_nan=False).encode(), socket.MSG_DONTWAIT)
            except OSError as exc:
                raise ValueError(f"隔离会话请求未送达 · {exc}") from exc
            return self.number

    def request_takeoff(self, height, *profile):
        check_profile(profile, self.strategies, self.snapshot())
        return self._send("takeoff", height=height, profile=profile)

    def request_waypoints(self, points, *args, tag_search=False):
        check_profile(args[:3], self.strategies, self.snapshot(), armed=True)
        if self.options["native_planner"] and any(point.is_calibration for point in points):
            raise ValueError("原生规划会话不支持校准航点")
        if tag_search and not self.options["tag_search"]:
            raise ValueError("本轮未启用自动寻码能力")
        return self._send(
            "waypoints",
            points=points,
            profile=args[:3],
            tags=self.tags,
            photo_nos=args[3] if len(args) > 3 else (),
            search=tag_search,
        )

    def request_land(self):
        return self._send("land")

    def request_hover(self):
        return self._send("hover")

    def adjust_velocity(self, *velocity):
        return self._send("motion", velocity=velocity)

    def observe(self, points, selected, profile, tags, *, search=False):
        """Publish a replaceable full draft. Preview data never enters the command queue."""
        draft = {
            "points": route_rows(points),
            "selected": selected,
            "profile": profile,
            "search": search,
            "tags": dict(tags),
            "frame": "odom",
        }
        if self.draft != draft:
            self.revision += 1
            write_json(self.path / "draft.json", dict(draft, session=self.id, revision=self.revision))
            self.draft = draft
        with self.lock:
            snapshot, truth, elapsed = self._snapshot, self.truth, self.elapsed
        write_json(
            self.path / "view.json",
            {
                "session": self.id,
                "revision": self.revision,
                "flight_strategy": snapshot.flight_strategy,
                "search_phase": snapshot.tag_search_phase,
                "truth": truth,
                "time": elapsed,
                "armed": snapshot.armed,
                "detail": snapshot.calibration_detail or snapshot.status_message,
            },
        )

    def open_workbench(self):
        with self.lock:
            if not self.ready or self.stopping or (self.viewer and self.viewer.poll() is None):
                return
            self.viewer = subprocess.Popen(
                [sys.executable, "-m", "visual_simulation", "watch", str(self.path)],
                cwd=ROOT,
                stdin=subprocess.DEVNULL,
            )

    def _close_viewer(self):
        """An observer attached to a previous world must not block a fresh session."""
        with self.lock:
            viewer, self.viewer = self.viewer, None
        if viewer and viewer.poll() is None:
            viewer.terminate()
            try:
                viewer.wait(timeout=3)
            except subprocess.TimeoutExpired:
                viewer.kill()
                viewer.wait()

    def cleanup(self):
        """Only stop our namespace. Never run the host-wide legacy process cleanup."""
        errors = []
        with self.lock:
            first_request = not self.stopping
            self.stopping = True
            worker, thread = self.worker, self.thread
            if worker and first_request:
                try:
                    if self.ready:
                        self._send("stop")
                        # Make cancellation visible to a pending slow preflight
                        # before it dispatches any older queued request.
                        self.channel.shutdown(socket.SHUT_WR)
                    else:
                        worker.stdin.close()
                except (OSError, ValueError) as exc:
                    worker.stdin.close()
                    errors.append(str(exc))
        if thread:
            thread.join(75)
            if thread.is_alive() and worker:
                worker.kill()
                thread.join(5)
                errors.append("隔离仿真清理超时，已终止所属命名空间")
        return CleanupReport(managed_stopped=int(worker is not None), errors=tuple(errors))

    def stop(self):
        if self.worker or self.busy:
            self.cleanup()
