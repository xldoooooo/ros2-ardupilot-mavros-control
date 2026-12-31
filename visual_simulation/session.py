"""Simulation-only ground_station backend. This process owns no ROS context or hardware transport."""

from __future__ import annotations

import math
import select
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from contextlib import suppress
from dataclasses import replace
from pathlib import Path
from uuid import uuid4

from ground_station_core.command_results import CommandResults
from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.models import (
    CalibrationConfig,
    FlightMode,
    MotionGuardMode,
    MotionGuardState,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ground_station_core.process_manager import CleanupReport
from ground_station_core.upstream.models import SimulationCapture
from ground_station_core.waypoint_io import Waypoint
from ground_station_core.waypoint_preflight import inspection_error
from ground_station_core.waypoint_submission import validate_calibration

from .capacity import capture_line, check_storage, session_storage
from .experiment import calibration_mode, experiment_fields
from .preflight import describe, prepare
from .recording import ROOT, write_json
from .sitl import station_packets
from .sitl.isolation import DOMAIN, spawn, worker_result
from .sitl.station_link import (
    SCENE_COMMANDS,
    CaptureRoute,
    check_profile,
    route_rows,
    strategies,
)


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
    for key, kind in (("locked_motion_guard", MotionGuardMode), ("motion_guard_state", MotionGuardState)):
        # Keep unknown telemetry values visible to the UI instead of silently selecting a mode.
        if data.get(key) in tuple(kind):
            data[key] = kind(data[key])
    for key in ("task_position", "task_velocity", "task_to_local"):
        if data[key] is not None:
            data[key] = tuple(data[key])
    if config := data.get("calibration_config"):
        data["calibration_config"] = CalibrationConfig(**dict(config, tag_ids=frozenset(config["tag_ids"])))
    return VehicleSnapshot(**data)


class Session:
    """The only command sender. The monitor window has no reference to this object."""

    domain_id = DOMAIN
    discovery_range = "LOCALHOST"
    source_id = "visual-isolated-sitl"

    def __init__(self, root, scene="fuyang", experiment="fuyang", seed=42):
        self.root = Path(root).resolve()
        # In ground_station this provisions the protocol only. A move always requires the
        # operator's explicit checkbox for this particular waypoint submission.
        if experiment in ("fuyang", "multi"):
            experiment = dict(experiment_fields(experiment), tag_search=True)
        self.spec = prepare("sitl", scene, "refresh", experiment, seed, manual=True)
        self.scene, self.options = self.spec["scene"], self.spec["experiment"]
        self.calibration_mode = calibration_mode(self.options)
        self.strategies = strategies(self.options)
        self._budget = None
        self.path = self.channel = self.worker = self.viewer = None
        self._launched = False
        self.thread = None
        self.lock = threading.RLock()
        self._snapshot = VehicleSnapshot()
        self.event_log = EventLog()
        self._results = CommandResults(self.event_log)
        self._results.keep_until_read()
        self._pending = {}
        self._capture_routes = {}
        self._captures = deque()
        self._last_capture_task = 0
        self._preview = deque(maxlen=4)  # Same bounded pose history as VehicleTelemetry.
        self._received_at = None
        self.client_instance = self.connection_generation = 0
        self.number = self._first_request = 0
        self.busy = self.stopping = False
        self.error = self.terminal = self.archive_status = self.capture = ""
        self.landed = None
        self.truth = self.scan = None
        self.elapsed = 0.0

    def initial_points(self):
        """Translate the frozen scene once for the station editor."""
        return tuple(
            Waypoint(
                point["x"], point["y"], point["z"], math.radians(point.get("yaw_deg", 0)),
                point.get("inspection", False), point.get("tag_id") is not None,
                point.get("tag_id") or 0, point.get("continue_window", False),
            )
            for point in self.scene["waypoints"]
        )

    @property
    def ready(self):
        """Do not grant new inputs on a stale cached snapshot or during settlement."""
        with self.lock:
            return self._fresh() and not self.stopping

    def _fresh(self):
        if self._received_at is None or not self._snapshot.onboard_available:
            return False
        age = self._snapshot.status_age_seconds + time.monotonic() - self._received_at
        return age <= station_packets.STATUS_TIMEOUT_S

    def snapshot(self):
        """Account for the time spent on this side of the local channel."""
        with self.lock:
            if self._received_at is None:
                return VehicleSnapshot()
            age = self._snapshot.status_age_seconds + time.monotonic() - self._received_at
            if not self._fresh():
                return replace(self._snapshot, status_age_seconds=age, onboard_available=False, connected=False,
                               control_authority=False, lease_active=False, local_position_valid=False,
                               navigation_ready=False, avoidance_ready=False, calibration_config=None,
                               status_message="隔离仿真状态停更，等待重新连接")
            return replace(self._snapshot, status_age_seconds=age,
                           control_authority=self._snapshot.control_authority and not self.stopping)

    @property
    def lease_generation(self):
        return self.command_context()[3]

    def command_context(self):
        """Capture identity and telemetry from the same received frame."""
        with self.lock:
            snapshot = self.snapshot()
            grant = snapshot.lease_generation if snapshot.control_authority and not self.stopping else 0
            return snapshot, self.client_instance, self.connection_generation, grant

    def preview_samples(self, after):
        """Expose locally timed, immutable samples without creating a host ROS subscription."""
        with self.lock:
            if not self.ready:
                return ()
            return tuple(sample for sample in self._preview if sample[0] > after)

    def scan_frame(self):
        """Keep sensor time advancing between display updates, including a stalled reader."""
        with self.lock:
            if not self.ready:
                return None, self.elapsed
            return self.scan, self.elapsed + (time.monotonic() - self._received_at)

    def take_captures(self) -> tuple[SimulationCapture, ...]:
        """Drain verified triggers once, independently of command and display cursors."""
        with self.lock:
            events = tuple(self._captures)
            self._captures.clear()
            return events

    def summary(self, missing=None):
        """Present the exact inputs that will be handed to the isolated worker."""
        if not missing:
            check_storage(self.spec, self.root, manual=True)
        return describe(self.spec, manual=True, output=self.root, missing=missing)

    def results_after(self, sequence):
        with self.lock:
            return [r for r in self._results.results_after(sequence) if r.ticket >= self._first_request]

    def wait_for_result(self, ticket, timeout, require_final=True):
        """Allow the existing station task to recover a pending ticket across a cursor gap."""
        if ticket >= self._first_request:
            return self._results.wait_for_result(ticket, timeout, require_final)
        return None

    def initialize_simulation(self, status, done):
        """Create one fresh, named namespace. A second click cannot start another."""
        with self.lock:
            if self.busy or self.worker is not None or (self.thread and self.thread.is_alive()):
                return False
            self.busy = True
            self.stopping = False
            self._launched = False
            self.error = self.terminal = self.archive_status = self.capture = ""
            self.landed = None
            self.id = uuid4().hex
            self.path = self.root / self.id
            self.draft = None
            self.revision = 0
            # The station can reopen this same client. Neither cursor may run backwards.
            self._first_request = self.number + 1
            self.truth = self.scan = None
            self.elapsed = 0.0
            self._pending.clear()
            self._capture_routes.clear()
            self._captures.clear()
            self._last_capture_task = 0
            self._preview.clear()
            self._received_at = None
            self.client_instance = self.connection_generation = 0
            self._snapshot = VehicleSnapshot()
            self.thread = threading.Thread(target=self._run, args=(status, done), daemon=True)
            self.thread.start()
        return True

    def _run(self, status, done):
        """Reserve before opening the station socket, through worker shutdown."""
        try:
            with session_storage(self.spec, self.path) as budget:
                self._budget = budget
                try:
                    self._receive(status, done)
                finally:
                    self._budget = None
        except (OSError, ValueError, RuntimeError) as exc:
            with self.lock:
                self.error = str(exc)
                self.busy = False
            done(False, self.error)

    def _accept_capture(self, frame):
        """Verify the worker mapping against this client's frozen submission before delivery."""
        row = frame["capture_task"] if "capture_task" in frame else frame["capture"]
        ticket, raw = row["ticket"], row["mission_sequence"]
        if type(ticket) is not int or type(raw) is not int or ticket not in self._capture_routes:
            return
        grant, route = self._capture_routes[ticket]
        if (row["source_id"] != self.source_id or type(row["lease_generation"]) is not int
                or row["lease_generation"] != grant):
            return
        if "capture_task" in frame:
            if not route.mission_sequence and raw > self._last_capture_task:
                self._last_capture_task = route.mission_sequence = raw
            return
        if (row["session_id"] != self.id or type(frame["point_no"]) is not int
                or row["waypoint_index"] not in route.remaining
                or frame["point_no"] != route.remaining[row["waypoint_index"]][1]):
            return
        if route.claim(row, self.source_id, grant):
            self._captures.append(SimulationCapture(**row))
            if not route.remaining:
                del self._capture_routes[ticket]

    def _accept(self, frame):
        """Ingest a receipt or atomically replace the current display and command context."""
        if frame["session"] != self.id:
            raise ValueError("仿真工作进程会话不一致")
        if "capture_task" in frame or "capture" in frame:
            self._accept_capture(frame)
            return
        if "result" in frame:
            row = dict(frame["result"])
            row.pop("sequence", None)  # This side owns an independent contiguous cursor.
            ticket = row["ticket"]
            expected = self._pending.get(ticket)
            if not expected or expected[0] != row["command"]:
                return
            remote = row.get("source_id") or row.get("lease_generation") or (
                row["success"] and row["final"] and row["command"] not in SCENE_COMMANDS
            )
            if remote and (row.get("source_id") != self.source_id or row.get("lease_generation") != expected[1]):
                return
            self._results.record(**row)
            if row["final"]:
                del self._pending[ticket]
                if not row["success"]:
                    self._capture_routes.pop(ticket, None)
            return
        snapshot = decode_snapshot(frame["snapshot"])
        instance, generation, grant = frame["client_instance"], frame["connection_generation"], frame["lease_generation"]
        if (any(type(v) is not int or v < 0 for v in (instance, generation, grant))
                or not instance or not generation or grant != (snapshot.lease_generation if snapshot.control_authority else 0)
                or (grant and (snapshot.lease_client_instance != instance or snapshot.lease_owner != self.source_id))):
            raise ValueError("隔离会话遥测与控制授权不一致")
        if (instance, generation) != (self.client_instance, self.connection_generation) or not self._fresh():
            self._preview.clear()
        self.client_instance, self.connection_generation = instance, generation
        self._snapshot = snapshot
        self._received_at = time.monotonic()
        stamp = frame["stamp_ns"]
        if not self._preview or not stamp or self._preview[-1][1] != stamp:
            self._preview.append((self._received_at, stamp, snapshot))
        self.truth = frame["truth"]
        self.scan = frame.get("scan")
        self.elapsed = frame["time"]
        self.capture = capture_line(frame.get("capture_status"))

    def _settle_unknown(self, status):
        """Do not turn missing evidence into a flight failure or a successful task."""
        if not self._pending:
            return
        pending = self._pending
        self._pending = {}
        reason = "隔离通道已关闭，未收到可靠终态，结果未知"
        for ticket, (op, _) in pending.items():
            self._results.record(ticket, op, False, reason, final=False)
        status(LogLevel.WARN, f"{reason} · {len(pending)} 条请求")

    def _read_terminal(self, code):
        """Read the reaped worker's record without inferring landing from archive completion."""
        result, code = worker_result(self.path, code)
        if result is None:
            raise ValueError("缺少本轮 manifest.json")
        # Early startup errors may precede the station header. A clean stop may not.
        finished = result.get("status") in ("complete", "cancelled")
        if (finished or "station_id" in result) and result.get("station_id") != self.id:
            raise ValueError("仿真工作进程终态记录与本轮会话不符")
        self.terminal = result.get("status", "")
        landed = result.get("landed")
        self.landed = landed if isinstance(landed, bool) else None
        timeline = result.get("timeline_writer") or {}
        # The final writer flush can fail after Stack.archive() reported completion.
        writer_error = timeline.get("error")
        self.archive_status = "failed" if writer_error else result.get("archive_status", "")
        self.capture = capture_line(result.get("rig_capture"), final=True, timeline=timeline)

        problems = []
        if (finished or self.archive_status) and self.archive_status != "complete":
            archive = "归档失败" if self.archive_status == "failed" else "归档未完成"
            problems.append(("已确认落地停桨，" if self.landed is True else "") + archive)
            if writer_error:
                problems.append(str(writer_error))
        if (self._snapshot.flight_active or self.terminal == "complete") and self.landed is not True:
            problems.append("仿真停止时未确认落地和解除武装")
        cancelled = self.terminal == "cancelled" and code in (0, 130)
        orderly = self.stopping and (cancelled or (self.terminal == "complete" and code == 0))
        if not orderly or problems:
            reason = result.get("error")
            if reason and reason != writer_error:
                problems.append(str(reason))
            elif not orderly and not reason and not writer_error:
                problems.append(f"仿真进程意外断开 · 退出码 {code}")
            self.error = " · ".join(filter(None, (self.error, *problems)))

    def _register_worker(self, worker):
        """Take ownership before the spec write, even when STOP is already pending."""
        with self.lock:
            self.worker = worker
            self._launched = True

    def _receive(self, status, done):
        """Receive display data outside the Qt thread, retaining every command outcome."""
        notified = False
        capacity_stop = False
        try:
            status(LogLevel.INFO, f"ground_station 手动 · 隔离 SITL 预检 · 等待 EKF 和传感器 · {self.path}")
            spec = dict(self.spec, path=str(self.path), station_id=self.id)
            with self.lock:
                if self.stopping:
                    return
                self.channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            with peer:
                if spawn(spec, control=peer, register=self._register_worker) is None:
                    return
            while True:
                if not self.stopping:
                    try:
                        self._budget.check()
                    except ValueError as exc:
                        # Use the ordinary STOP half-close and continue to drain reliable events.
                        capacity_stop = True
                        self.error = str(exc)
                        status(LogLevel.ERROR, self.error)
                        self.cleanup()
                # Also observe the storage monitor during long, silent startup waits.
                if not select.select([self.channel], [], [], 0.5)[0]:
                    continue
                frame = station_packets.receive(self.channel)
                if frame is None:
                    break
                with self.lock:
                    self._accept(frame)
                    if not notified and self.ready:
                        notified = True
                        self.busy = False
                        choices = " / ".join(item.label for item in self.strategies.values())
                        done(True, f"隔离仿真就绪 · {choices} · {self.path}")
        except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
            self.error = self.error or f"仿真连接失败 · {exc}"
        finally:
            with self.lock:
                self._received_at = None
                self._preview.clear()
                self._settle_unknown(status)
                self._capture_routes.clear()
                if self.channel:
                    self.channel.close()
                    self.channel = None
            if self.worker:
                status(LogLevel.INFO, "ground_station 手动 · 控制通道已关闭，正在结算本轮仿真记录")
                # A buffered close can repeat a failed write to an early-exiting worker.
                with suppress(BrokenPipeError):
                    self.worker.stdin.close()
                code = self.worker.wait()
                try:
                    self._read_terminal(code)
                except (OSError, ValueError, TypeError, AttributeError) as exc:
                    self.error = " · ".join(filter(None, (self.error, f"仿真断开，终态记录不可用 · {exc}")))
            self._close_viewer()
            with self.lock:
                self._snapshot = VehicleSnapshot()
                self.client_instance = self.connection_generation = 0
                self.truth = self.scan = None
                self.worker = None
                self.busy = False
            if self.error and (not self.stopping or capacity_stop):
                done(False, self.error)

    def _packet(self, op, number, *, confirmed_generation=None, confirmed_lease_generation=None,
                confirmed_navigation=None, **data):
        """Validate and encode under the session lock. A dry run never allocates a ticket."""
        grant = None
        if op != "stop":
            if not self.ready or not self.channel:
                raise ValueError("隔离会话未就绪")
            if op == "takeoff" and self._budget is not None:
                self._budget.check(next_round=True)
            snapshot, instance, generation, grant = self.command_context()
            if (confirmed_generation is None) != (confirmed_lease_generation is None):
                raise ValueError("缺少确认时的连接或持权代次")
            if (not instance or not generation or not grant
                    or (confirmed_generation is not None and confirmed_generation != generation)
                    or (confirmed_lease_generation is not None and confirmed_lease_generation != grant)):
                raise ValueError("隔离连接或持权代次已改变，请重新确认")
            data.update(client_instance=instance, connection_generation=generation, lease_generation=grant)
            if op in ("takeoff", "waypoints"):
                navigation = snapshot.navigation_frame, snapshot.navigation_map
                if confirmed_navigation is not None and confirmed_navigation != navigation:
                    raise ValueError("导航坐标系或地图已改变，请重新确认")
                data["navigation"] = navigation
        request = dict(session=self.id, number=number, op=op, **data)
        return station_packets.encode(self.channel, request), grant

    def _send(self, op, **data):
        """Bind the exact grant and request number before the first byte is sent."""
        with self.lock:
            number = self.number + 1
            packet, grant = self._packet(op, number, **data)
            try:
                self.channel.send(packet, socket.MSG_DONTWAIT)
            except OSError as exc:
                raise ValueError(f"隔离会话请求未送达 · {exc}") from exc
            self.number = number
            if op != "stop":
                self._pending[number] = op, grant
            return number

    def request_takeoff(self, altitude, strategy=0, reference_generator=0, tracking_controller=0,
                        *, motion_guard=MotionGuardMode.MONITOR, **confirmed):
        """Submit a profile to be checked again after the worker's flight gate."""
        profile = (strategy, reference_generator, tracking_controller, motion_guard)
        with self.lock:
            check_profile(profile, self.strategies, self.snapshot())
            return self._send("takeoff", height=altitude, profile=profile, **confirmed)

    def _waypoint_data(self, waypoints, profile, photo_nos, *, local_coordinates, route_tags, tag_search,
                       point_indexes, command_id, staged_command_id, profile_version):
        """Build the same flight-only payload for preflight and the actual request."""
        points = tuple(waypoints)
        if self.options["native_planner"] and any(point.is_calibration for point in points):
            raise ValueError("原生规划会话不支持校准航点")
        validate_calibration(points, self.calibration_mode, tag_search)
        if tag_search and not self.options["tag_search"]:
            raise ValueError("本轮未启用自动寻码能力")
        indexes = tuple(point_indexes)
        photos = tuple(str(value) for value in photo_nos)
        route = CaptureRoute(points, photos, indexes)
        if any(value is not None and not isinstance(value, str)
               for value in (command_id, staged_command_id, profile_version)):
            raise ValueError("巡检命令编号和适配版本必须为文本")
        return route, {
            "points": points, "profile": profile, "tags": route_tags or {},
            "photo_nos": photos, "search": tag_search, "local_coordinates": local_coordinates,
            "point_indexes": indexes, "command_id": command_id, "staged_command_id": staged_command_id,
            "profile_version": profile_version,
        }

    def validate_inspection(self, plan):
        """Reject a known unsendable 03 before takeoff. The worker checks the final grant again."""
        profile = plan.strategy, plan.reference_generator, plan.tracking_controller, plan.motion_guard
        with self.lock:
            snapshot = self.snapshot()
            check_profile(profile, self.strategies, snapshot)
            tags = dict(plan.route_tags)
            if self.calibration_mode == "multi" and any(point.is_calibration for point in plan.waypoints):
                # A supplied table replaces the cached IDs, but still needs a live service and its window size.
                if (not snapshot.onboard_available or not snapshot.connected or snapshot.endpoint_conflict
                        or snapshot.interface_version != INTERFACE_VERSION):
                    raise ValueError("隔离机载状态未就绪或接口不兼容，无法核对校准航点")
                problem = snapshot.calibration_service_error or snapshot.calibration_service_warning
                if problem or snapshot.calibration_config is None:
                    raise ValueError(problem or "尚未收到仿真校准服务状态，无法核对标记表")
                if problem := inspection_error(plan, snapshot, simulation=True, tags=tags, calibration_mode="multi"):
                    raise ValueError(problem)
            _, data = self._waypoint_data(
                plan.waypoints, profile, plan.photo_nos, local_coordinates=False, route_tags=tags,
                tag_search=plan.tag_search, point_indexes=plan.point_indexes, command_id=plan.command_id,
                staged_command_id=plan.staged_command_id, profile_version=plan.profile_version,
            )
            # The next two requests are takeoff and the frozen waypoints.
            self._packet("waypoints", self.number + 2, **data)

    def request_waypoints(self, waypoints, strategy=0, reference_generator=0, tracking_controller=0,
                          photo_nos=(), *, motion_guard=MotionGuardMode.MONITOR,
                          local_coordinates=False, route_tags=None, tag_search=False,
                          point_indexes=(), command_id="", staged_command_id="", profile_version="",
                          confirmed_navigation=None, confirmed_generation=None, confirmed_lease_generation=None):
        """Freeze this submission as a single datagram, independent of later editor changes."""
        profile = (strategy, reference_generator, tracking_controller, motion_guard)
        with self.lock:
            check_profile(profile, self.strategies, self.snapshot(), armed=True)
            route, data = self._waypoint_data(
                waypoints, profile, photo_nos, local_coordinates=local_coordinates, route_tags=route_tags,
                tag_search=tag_search, point_indexes=point_indexes, command_id=command_id,
                staged_command_id=staged_command_id, profile_version=profile_version,
            )
            ticket = self._send(
                "waypoints", **data, confirmed_navigation=confirmed_navigation,
                confirmed_generation=confirmed_generation, confirmed_lease_generation=confirmed_lease_generation,
            )
            if route.remaining:
                self._capture_routes[ticket] = self._pending[ticket][1], route
            return ticket

    def request_obstacle(self, enabled, *, center_xy=None, **confirmed):
        """Change only this session's demo. A new scan, not the receipt, confirms the geometry."""
        if not self.options["native_planner"] or not self.scene.get("world", {}).get("cylinder_demo"):
            raise ValueError("仅圆柱演示可增删障碍")
        return self._send("obstacle", enabled=enabled, center_xy=center_xy, **confirmed)

    def request_land(self, **confirmed):
        return self._send("land", **confirmed)

    def request_hover(self, **confirmed):
        return self._send("hover", **confirmed)

    def adjust_velocity(self, vx, vy, vz, yaw_rate, **confirmed):
        return self._send("motion", velocity=(vx, vy, vz, yaw_rate), **confirmed)

    def send_stick(self, axes, *, start, sampled_at, **confirmed):
        """Both processes share the same monotonic clock. Never restamp a queued gesture."""
        return self._send("stick", axes=axes, start=start, sampled_at=sampled_at, **confirmed)

    def request_clear_abnormal(self, **confirmed):
        return self._send("clear_abnormal", **confirmed)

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
            snapshot, truth, elapsed, capture = self._snapshot, self.truth, self.elapsed, self.capture
            scan, received = self.scan, self._received_at
        write_json(
            self.path / "view.json",
            {
                "session": self.id,
                "revision": self.revision,
                "flight_strategy": snapshot.flight_strategy,
                "search_phase": snapshot.tag_search_phase,
                "truth": truth,
                "scan": scan,
                "received_at": received,
                "avoidance_state": snapshot.avoidance_state,
                "time": elapsed,
                "armed": snapshot.armed,
                "detail": snapshot.calibration_detail or snapshot.status_message,
                "capture": capture,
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
        """Stop this namespace and drain its final command receipts before waiting for the archive."""
        errors = []
        with self.lock:
            first_request = not self.stopping
            self.stopping = True
            thread = self.thread
            if self.channel and first_request:
                try:
                    self._send("stop")
                except ValueError as exc:
                    self.event_log.warn("simulation", f"{exc}，通过半关闭通知取消")
                try:
                    # Even with a full send buffer, the worker sees SHUT_WR before
                    # it can dispatch older queued commands. Keep draining receipts.
                    self.channel.shutdown(socket.SHUT_WR)
                except OSError as exc:
                    errors.append(f"隔离会话关闭失败 · {exc}")
        if thread and thread is not threading.current_thread():
            thread.join(75)
            if thread.is_alive():
                # Once the peer has closed, landing, UE shutdown and archiving
                # each have their own lifetime. Never cut an archive off mid-write.
                with self.lock:
                    if self.channel is not None and self.worker is not None:
                        self.worker.kill()
                        errors.append("隔离仿真未响应停止请求，已终止所属命名空间")
                thread.join()
        # Explicit STOP suppresses done(False). Its caller still needs the final record outcome.
        if self.error:
            errors.append(self.error)
        return CleanupReport(managed_stopped=int(self._launched), errors=tuple(errors))

    def stop(self):
        if self.worker or self.busy:
            self.cleanup()
