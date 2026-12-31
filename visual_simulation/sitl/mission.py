"""Isolated waypoint SITL run. Do not use with a physical flight controller."""

from __future__ import annotations

import itertools
import json
import math
import os
import socket
import sys
import threading
import time
import traceback
from contextlib import contextmanager, suppress

from ground_station_core.models import FlightMode, MotionGuardMode, VehicleSnapshot

from ..recording import Recorder, write_json
from . import STATION_DRIVER
from .isolation import (
    DOMAIN,
    StopRequested,
    check_namespace,
    check_stop,
    verify_sockets,
    workspace,
)
from .parameters import write_configs
from .stack import Stack
from .telemetry import Telemetry


def _valid_status(snapshot: VehicleSnapshot) -> bool:
    """Use the controller's freshness checks. A stale status clears armed but retains on_ground."""
    return (snapshot.onboard_available and snapshot.connected
            and not snapshot.endpoint_conflict and not snapshot.reboot_in_progress)


def _grounded(snapshot: VehicleSnapshot) -> bool:
    return _valid_status(snapshot) and snapshot.on_ground and not snapshot.flight_active


class Mission:
    """Sequence existing high-level control requests. No new flight strategy."""

    def __init__(self, rec, stack, node):
        from ground_station_core.event_log import EventLog
        from ground_station_core.ros_controller import GroundStationRosController

        self.log = EventLog(max_events=20000)
        self.ctrl = GroundStationRosController(source_id="visual-isolated-sitl", event_log=self.log)
        self.rec, self.stack, self.node = rec, stack, node
        self.options = rec.manifest["experiment"]
        self.telemetry = None
        self.gated = self.cleaning = self.faulted = self.shoved = False
        self.hold_start = None
        self.media = None
        self.inspections = []
        self.disconnected = False
        self._settled: bool | None = None
        self.flight_requested = False  # Includes requests still waiting for their first status.
        # A station replaces the pipe check with its ordered STOP/EOF and takeover pump.
        self.poll_control = check_stop
        self.sorties = 0
        self.next_capture_report = 0.0  # Simulation seconds, independent of the camera workers.

    def wait(self, predicate, timeout, label):
        """Collect evidence continuously while the original control chain progresses."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self.cleaning:
                self.poll_control()
            self.stack.check()
            # A failed camera aborts the task, but cannot suppress the cleanup
            # landing or observation of the onboard LAND response.
            if not self.cleaning and (error := self.node.feed.error or self.rec.timeline_error):
                raise RuntimeError(error)
            if self.telemetry and self.telemetry.error:
                raise self.telemetry.error
            if not self.cleaning:
                self._perturb()
                # A failed or closed rig must never be consulted to confirm protective landing.
                rig = self.node.feed.rig
                if rig and (row := rig.latest_status) and row["t"] >= self.next_capture_report:
                    from ..capacity import capture_line

                    print(f"{row['t']:7.2f} s   {capture_line(row)}", flush=True)
                    self.next_capture_report = row["t"] + 5
            value = predicate()
            if value:
                if not self.cleaning:
                    self.poll_control()
                return value
            time.sleep(0.01)
        snapshot = self.ctrl.snapshot()
        raise TimeoutError(
            f"{label} 超时，{snapshot.status_message} {snapshot.failsafe_reason}，"
            f"模式 {snapshot.autopilot_mode}，连接 {snapshot.connected}，"
            f"定位 {snapshot.local_position_valid}，服务日志见 {self.rec.path / 'logs'}"
        )

    def finish(self, ticket, timeout=60):
        result = self.wait(
            lambda: self.ctrl.wait_for_result(ticket, timeout=0.001), timeout, f"命令 {ticket}"
        )
        self.rec.event("mission", result.message, command=result.command, ticket=ticket, success=result.success)
        print(f"{self.rec.seconds():7.2f} s   {result.command}   {result.message}", flush=True)
        if self.media:
            self.media.result(result)
        if not result.success:
            raise RuntimeError(result.message)
        return result

    def _perturb(self):
        """Schedule real SITL forces separately from deliberate sensor/protocol failures."""
        node = self.node
        shove = self.options["shove"]
        now = time.monotonic()
        start = node.first_application or self.hold_start
        if shove and start and not self.shoved and now >= start + shove[2]:
            self.shoved = True
            self.telemetry.shove(shove[0], shove[1])
        if self.faulted:
            return
        fault = self.options["fault"]
        if fault in ("search_cancel", "search_odin"):
            if getattr(node.status, "tag_search_phase", "") in ("forward", "backward"):
                self.faulted = True
                self.rec.event(fault, "搜索期间请求悬停" if fault == "search_cancel" else "搜索期间中断 Odin")
                if fault == "search_cancel":
                    self.ctrl.request_hover()
                else:
                    node.feed.block_until = now + 2.4
            return
        if node.trigger is None:
            return
        if fault == "late_result":
            if not node.release:
                return
        elif fault == "session_after":
            if not node.first_application:
                return
        elif now - node.trigger < 1.6:
            return
        self.faulted = True
        if fault in ("cancel", "late_result"):
            self.rec.event("cancel_requested", "显式悬停取消任务", **node.job_context())
            self.ctrl.request_hover()
        elif fault == "restart":
            self.rec.event("restart", "重新启动独立校准进程", **node.job_context())
            self.stack.stop("tag")
            self.stack.start_tag()
        elif fault in ("session", "session_after"):
            self.rec.event("outage", "中断 Odin 2.4 秒以触发 session 更新", **node.job_context())
            node.feed.block_until = now + 2.4

    def _read_parameters(self, node_name, names):
        """Read the running private node, including options older binaries may silently ignore."""
        from rcl_interfaces.srv import GetParameters

        client = self.node.create_client(GetParameters, f"/{node_name}/get_parameters")
        try:
            self.wait(client.service_is_ready, 10, f"{node_name} 参数服务")
            future = client.call_async(GetParameters.Request(names=names))
            self.wait(future.done, 10, f"{node_name} 参数读回")
            return future.result().values
        finally:
            self.node.destroy_client(client)

    def _gate(self):
        """Require the simulated FCU, external-only EKF and isolated graph before motion."""
        from rcl_interfaces.msg import ParameterType

        from ground_station_core.config import INTERFACE_VERSION

        self.poll_control()
        self.stack.check()
        names = [
            "simulation_calibration",
            "waypoint_tolerance",
            "waypoint_hold_seconds",
            "waypoint_arrival_speed_tolerance",
            "pose_timeout_seconds",
        ]
        if self.options["cruise_m_s"] is not None:
            names.append("straight_max_velocity_xy")
        if self.options["tag_search"]:
            names.extend(("tag_search_speed_mps", "tag_search_acceleration_mps2", "tag_search_limit_m",
                          "tag_search_margin_m", "tag_search_observe_seconds", "tag_search_timeout_seconds",
                          "tag_search_forward_clearance_m", "tag_search_stop_speed_mps", "tag_search_stop_error_m"))
            if self.options["search_step_m"]:
                names.extend(("tag_search_step_m", "tag_search_dwell_seconds"))
        values = self._read_parameters("onboard_control_node", names)
        timed = self.options.get("timed_calibration", False)
        if (
            len(values) != len(names)
            or values[0].type != ParameterType.PARAMETER_BOOL
            or values[0].bool_value != timed
        ):
            raise RuntimeError(f"机载参数 simulation_calibration 回读不符，期望 {timed}")
        timers = self._read_parameters("extnav_to_vision_pose", ["steady_output_timers"])
        if len(timers) != 1 or timers[0].type != ParameterType.PARAMETER_BOOL or not timers[0].bool_value:
            raise RuntimeError("隔离定位桥未启用单调时钟，请运行 bash visual_simulation/build_sitl.sh 重建")
        onboard = {k: v.double_value for k, v in zip(names[1:], values[1:])}
        if (self.options["cruise_m_s"] is not None
                and onboard["straight_max_velocity_xy"] != self.options["cruise_m_s"]):
            raise RuntimeError("直线速度限制回读不符")
        if self.options["tag_search"]:
            if (getattr(self.node.status, "tag_search_protocol", 0) != 1
                    or getattr(self.node.tag, "tag_search_protocol", 0) != 1):
                raise RuntimeError("机载或校准端未确认自动寻码协议")
            if any(v.type != ParameterType.PARAMETER_DOUBLE for v in values[1:]):
                raise RuntimeError("寻码参数未生效，分段实验须启用 TAG_SEARCH_EXPERIMENT 构建")
            if onboard["tag_search_forward_clearance_m"] != self.options["search_forward_clearance_m"]:
                raise RuntimeError("仿真前方净空配置与机载回读不符")
            if self.options["search_step_m"] and (
                onboard["tag_search_step_m"] != self.options["search_step_m"]
                or onboard["tag_search_dwell_seconds"] != self.options["search_dwell_s"]
            ):
                raise RuntimeError("分段步长或停留时间与机载回读不符")
        if not self.telemetry.ready() or not self.telemetry.prearm or not self.node.feed.last:
            raise RuntimeError("缺少独立 FDM 或飞控参数读回")
        snap = self.ctrl.snapshot()
        if snap.interface_version != INTERFACE_VERSION:
            raise RuntimeError(
                f"隔离机载接口读回 {snap.interface_version or '未知'}，需要 {INTERFACE_VERSION}，"
                "请运行 bash visual_simulation/build_sitl.sh"
            )
        checks = (
            (snap.local_position_valid, "本地定位无效"),
            (snap.control_authority, "尚未确认控制权"),
            (_valid_status(snap), "机载状态失效或通信端点冲突"),
            (snap.thrust_mode_verified, "推力模式未确认"),
            (not snap.setpoint_conflict, "控制指令发布端冲突"),
        )
        if missing := [reason for valid, reason in checks if not valid]:
            raise RuntimeError("隔离飞行预检拒绝 · " + "、".join(missing))
        if snap.flight_active:
            raise RuntimeError("已有飞行或启动任务，禁止重复起飞")
        if self.node.feed.error or not self.node.ekf_rows or not self.node.bridge_rows:
            raise RuntimeError("缺少独立传感器、定位桥或 EKF 样本")
        ext = self.node.extnav
        origin = [ext.lever_arm_x_m, ext.lever_arm_y_m, ext.lever_arm_z_m]
        angles = [ext.installation_roll_rad, ext.installation_pitch_rad, ext.installation_yaw_rad]
        if math.dist(origin, self.options["offset"]) > 1e-6 or any(angles):
            raise RuntimeError("模拟 Odin 原点或安装角与闭环输入约定不一致")
        if self.options["correction"] != "off" and (
            "tag" not in self.stack.processes or self.node.count_services("/correction_service/start") != 1
            or not self.node.tag or not self.node.tag.service_available or self.node.tag.active
            or self.node.tag.application_state == self.node.tag.APPLICATION_UNKNOWN
        ):
            raise RuntimeError("校准服务忙、不可用或应用结果未知")
        if not ext.odin_session_id or not ext.odin_available or not ext.final_sample_available:
            raise RuntimeError("飞前 Odin 会话或最终样本不可用")
        if self.gated and ext.odin_session_id != self.rec.manifest["preflight"]["session"]:
            raise RuntimeError("飞前 Odin 会话已变化，请重建仿真")
        if not self.sorties and (ext.correction_valid or ext.revision or ext.final_sample_correction_valid
                                 or (self.node.tag and self.node.tag.window_count)):
            raise RuntimeError("飞前 Odin 会话、滑窗或修正状态与空初始条件不符")
        self.poll_control()
        gates = verify_sockets(self.stack.processes, self.ctrl, self.node)
        if self.options["native_planner"]:
            # Reject competing sources even if the planner reports a fresh cloud.
            count = self.node.count_publishers("/simulation/scan")
            if count != 1:
                raise RuntimeError(f"原生规划要求唯一的仿真扫描源，当前有 {count} 个")
            gates["scan_publishers"] = count
        self.poll_control()
        gates.update(
            interface_version=snap.interface_version,
            offset=origin,
            installation_rad=angles,
            parameters=dict(self.telemetry.parameters),
            origin=self.telemetry.origin,
            simulation_calibration=values[0].bool_value,
            steady_output_timers=timers[0].bool_value,
            prearm=True,
            onboard=onboard,
            sources=self.stack.commands,
            session=self.node.extnav.odin_session_id,
            revision=self.node.extnav.revision,
            valid=self.node.extnav.correction_valid,
            window_size=self.node.tag.window_count if self.node.tag else None,
        )
        if self.media:
            gates.update(inspection_endpoint=self.media.endpoint)
            if "plan_preflight" in self.rec.manifest:
                configured = sorted(self.node.tag.configured_tag_ids)
                required = {p.calibration_tag_id for p in self.media.route.waypoints if p.is_calibration}
                if missing := required.difference(configured):
                    raise RuntimeError(f"本轮校准服务缺少巡检航点所需 Tag {sorted(missing)}")
                gates.update(configured_tag_ids=configured, required_tag_ids=sorted(required),
                             plan_hash=self.rec.manifest["scene"]["inspection_plan"]["plan_hash"])
            if self.media.plan:
                if self.sorties and (self.node.tag.window_count or not _grounded(snap)
                                     or self.node.tag.automatic_owner
                                     or ext.revision != self.inspections[-1]["revision"]):
                    raise RuntimeError("前轮巡检尚未可靠复位，禁止起飞")
                self.rec.update(preflights=[*self.rec.manifest.get("preflights", []), gates])
        self.rec.update(preflight=gates)
        self.rec.event("preflight", "仅回环、231、仿真端点、独立真值、外部定位参数与控制权已核实")
        print("隔离就绪 · 仅回环 · ROS 231 · 模拟飞控与控制权已核实", flush=True)
        self.gated = True

    def start(self):
        """Start the single isolated graph and return at rest with no pending task."""
        mode = self.options["correction"]
        self.ctrl.start(domain_id=DOMAIN, discovery_range="LOCALHOST")
        from .odometry import Publisher

        feed = self.node.feed
        feed.odom = Publisher(self.stack, burst=bool(feed.rig and feed.ue))
        if feed.rig:
            # The isolated tap starts accumulating real ticks as soon as SITL runs.
            feed.prepare_shared()
        feed.start(self.stack.start_simulator())
        self.wait(lambda: feed.last, 12, "独立 FDM")
        self.telemetry = Telemetry(self.rec)
        feed.motor_sample = self.telemetry.motor_sample
        self.wait(lambda: self.telemetry.heartbeat, 15, "SITL 心跳")
        self.stack.start_ros()
        self.ctrl.enable_control()
        try:
            self.wait(self.telemetry.ready, 25, "仿真参数读回")
        except TimeoutError:
            print(
                "未回读",
                self.telemetry.required.keys() - self.telemetry.parameters.keys(),
                self.telemetry.parameters,
                self.telemetry.origin,
                self.telemetry.sim_messages,
            )
            raise
        self.wait(
            lambda: self.ctrl.snapshot().control_authority and self.ctrl.snapshot().thrust_mode_verified,
            65,
            "推力模式和控制权",
        )
        try:
            self.finish(self.ctrl.request_set_rates(), 25)
        except RuntimeError as exc:
            snapshot = self.ctrl.snapshot()
            if "频率配置" not in str(exc) or not _valid_status(snapshot) or snapshot.flight_active:
                raise
            # MAVROS can time out while the FCU is initializing under concurrent load.
            # Retry only the idempotent rate setup, never a flight request.
            verify_sockets(self.stack.processes, self.ctrl, self.node)
            self.rec.event("rate_retry", str(exc))
            print(f"警告 · {exc}，已核实端点，重新配置一次频率", flush=True)
            self.finish(self.ctrl.request_set_rates(), 25)
        self.wait(
            lambda: (
                self.ctrl.snapshot().local_position_valid
                and self.node.extnav
                and self.node.extnav.odin_available
                and self.node.extnav.final_sample_available
                and (mode == "off" or self.node.tag and self.node.tag.service_available)
            ),
            55,
            "EKF / extnav",
        )
        if (
            self.node.extnav.correction_valid
            or self.node.extnav.revision
            or (self.node.tag and self.node.tag.window_count)
        ):
            raise RuntimeError("新实验必须以空窗口和无修正的 Odin session 开始")
        self.wait(lambda: self.telemetry.prearm, 60, "ArduCopter 飞前自检")
        if self.options["fault"] == "preflight_service":
            self.rec.event("service_outage", "飞前停止本轮隔离校准服务")
            self.stack.stop("tag")
        if self.options["tag_search"]:
            self.wait(lambda: getattr(self.node.status, "tag_search_protocol", 0) == 1,
                      10, "机载与校准服务双端自动寻码能力")
        if self.options["native_planner"]:
            self.wait(lambda: self.ctrl.snapshot().avoidance_ready, 30, "原生规划和点云就绪")
        self._gate()

    def execute(self):
        """Lock the selected strategy, generator and tracker from takeoff through landing."""
        from ground_station_core.models import (
            WaypointFlightStrategy,
            WaypointReferenceGenerator,
            WaypointTrackingController,
        )
        from ground_station_core.waypoint_io import Waypoint

        mode = self.options["correction"]
        timed = self.options.get("timed_calibration", False)
        points = []
        calibrated = False
        for row in self.node.points:
            selected = row.get("tag_id") is not None and (
                timed or mode == "multi" or (mode == "single" and not calibrated)
            )
            points.append(
                Waypoint(
                    float(row["x"]),
                    float(row["y"]),
                    float(row["z"]),
                    math.radians(row.get("yaw_deg", 0)),
                    is_inspection=row.get("inspection", False),
                    is_calibration=selected,
                    calibration_tag_id=row["tag_id"] if selected else 0,
                    continue_window=selected and bool(row.get("continue_window")),
                )
            )
            calibrated |= selected
        if not points or (mode != "off" and not calibrated):
            raise ValueError("SITL 需要航点，启用校准还需至少一个指定 tag_id 的航点")
        if self.options["baseline_hold_s"] and (timed or mode != "off"):
            raise ValueError("首点分段悬停仅用于无校准对照，校准任务须保留完整滑窗")
        strategy = self.options["strategy"]
        profile = (
            WaypointFlightStrategy.LINE_FOLLOW if strategy.startswith("line")
            else WaypointFlightStrategy[strategy.upper()],
            WaypointReferenceGenerator[self.options["generator"].upper()],
            WaypointTrackingController[self.options["tracker"].upper()],
        )
        if self.options["native_planner"] and "lidar" not in self.rec.manifest["scene"].get("world", {}):
            raise ValueError("原生规划需要 world.lidar 扫描配置")
        if self.options["inspection"]:
            from ..inspection_media import Inspection

            self.media = Inspection(self.rec, self.node)
            points = self.media.route.waypoints
            self.node.feed.gimbal = self.media.sample
        self.start()
        if self.media and self.media.plan:
            self._inspect_repeatedly(profile)
        else:
            self._fly(points, profile)

    def _complete_delivery(self, landed, error):
        """Record each business outcome separately from the outcome of the flight."""
        from ..inspection_media.rounds import save_round

        summary = self.media.finish(landed=landed, error=error or self.node.feed.error or self.rec.timeline_error)
        if self.media.plan:
            save_round(self.rec, self.inspections, summary)
        else:
            self.rec.update(inspection=summary)
        return summary

    def _inspect_repeatedly(self, profile):
        """Keep the controller, flight stack, Odin and WebSocket server alive between tasks."""
        from ..inspection_media.rounds import REJECTED, prepare_relaunch

        for scenario in self.media.plan:
            if self.sorties:
                prepare_relaunch(self)
                self.media.begin()
                self._gate()
            self._fly(self.media.route.waypoints, profile)
            landed = self._landed()
            summary = self._complete_delivery(landed, None)
            if not landed:
                raise RuntimeError("上轮未确认落地停桨和任务结束，禁止复飞")
            if scenario in REJECTED:
                expected = sum(p.is_inspection for p in self.media.route.waypoints)
                if (summary["terminal"] != "0D" or not summary["rejected_transfer_only"]
                        or summary["photos"] != expected - int(scenario == "failed_photo")):
                    raise RuntimeError(f"未确认预期的媒体接收失败 {scenario}")
            elif summary["terminal"] != "08" or summary["error"]:
                raise RuntimeError(summary["error"] or "巡检交付失败")
            self.sorties += 1

    def _fly(self, points, profile):
        """Execute one flight from takeoff to confirmed disarm without replacing the controller."""
        strategy = self.options["strategy"]
        guard = MotionGuardMode[self.options.get("motion_guard", "monitor").upper()]
        if strategy != "straight":
            error = self.ctrl.snapshot().strategy_error(profile[0])
            if error:
                raise RuntimeError(error)
        height = points[0].z
        ticket = self.ctrl.request_takeoff(height, *profile, motion_guard=guard)
        self.flight_requested = True
        self.finish(ticket)

        def hovering():
            snapshot = self.ctrl.snapshot()
            return (_valid_status(snapshot) and snapshot.armed and snapshot.local_position_valid
                    and abs(snapshot.z - height) < 0.08 and math.hypot(snapshot.vx, snapshot.vy) < 0.07)

        self.wait(hovering, 35, "起飞悬停")
        locked = self.ctrl.snapshot()
        if not locked.waypoint_configuration_locked or locked.locked_motion_guard != guard:
            raise RuntimeError("起飞锁定的运动保护与实验配置不符")
        if self.options["baseline_hold_s"]:
            self.finish(self.ctrl.request_waypoints(tuple(points[:1]), *profile, motion_guard=guard))
            self.hold_start = time.monotonic()
            self.rec.event("baseline_hold", "首个绝对航点保持，不申请校准")
            self.wait(
                lambda: time.monotonic() - self.hold_start >= self.options["baseline_hold_s"],
                self.options["baseline_hold_s"] + 2,
                "基线悬停",
            )
            self.rec.event("baseline_resume", "完成基线悬停")
            self.node.leg_offset = 1
            points = points[1:]
        if points:
            distance = sum(math.dist(a[:3], b[:3]) for a, b in itertools.pairwise(points))
            timeout = 75 + 8 * distance + 15 * len(points) + 125 * sum(p.is_calibration for p in points)
            search = {"tag_search": True} if self.options["tag_search"] else {}
            if self.media:
                search["photo_nos"] = self.media.route.photo_nos
            ticket = self.ctrl.request_waypoints(tuple(points), *profile, motion_guard=guard, **search)
            if self.media:
                self.media.bind(ticket)
            if plan := self.rec.manifest["scene"].get("inspection_plan"):
                search["plan_hash"] = plan["plan_hash"]
            self.rec.event("submitted", "已提交执行副本", ticket=ticket, profile=(*profile, guard),
                           points=[p._asdict() for p in points], **search)
            self.finish(ticket, timeout)
        # Retain end-of-mission evidence while the original final-point hold is active.
        settled = time.monotonic()
        self.wait(lambda: time.monotonic() - settled > 1.0, 3, "终点保持")
        self.finish(self.ctrl.request_land(), 65)
        self.wait(self._landed, 10, "SITL 降落确认")

    def _landed(self):
        """Require fresh ground, disarm and idle evidence in the same controller observation."""
        return _grounded(self.ctrl.snapshot())

    def _protect_landing(self):
        """Bound observation, any one cleanup request and post-release confirmation together."""
        started = time.monotonic()
        deadline = started + 65  # Leave room for ROS shutdown within the station's 75 s grace.

        def ready():
            if not self.ctrl.preview_samples(started):
                return None
            snapshot = self.ctrl.snapshot()
            if _grounded(snapshot):
                return snapshot
            # Give the onboard fault response its existing head start before issuing LAND.
            if (self.gated and time.monotonic() >= started + 3 and _valid_status(snapshot) and snapshot.armed
                    and snapshot.control_authority and snapshot.active_mode is not FlightMode.LAND
                    and snapshot.autopilot_mode != "LAND"):
                return snapshot
            return None

        if not self.disconnected:
            snapshot = self.wait(ready, deadline - time.monotonic(), "保护降落确认")
            if snapshot.armed:
                try:
                    self.finish(self.ctrl.request_land(), min(50, deadline - time.monotonic()))
                except (RuntimeError, OSError, ValueError) as exc:
                    # A rejected cleanup command can coincide with an onboard LAND.
                    self.rec.event("cleanup", str(exc))
            self.ctrl.release_control()

        # An idle frame can precede processing of a pending TAKEOFF. Fence the old
        # grant and observe the actual onboard state again before stopping ROS.
        released = time.monotonic()

        def settled():
            if not self.ctrl.preview_samples(released):
                return False
            snapshot = self.ctrl.snapshot()
            return _grounded(snapshot) and not snapshot.lease_active

        label = "失联保护降落" if self.disconnected else "保护降落确认"
        self.wait(settled, deadline - released, label)

    def settle_flight(self):
        """Freeze flight evidence once, keeping ROS and the receipt channel available during STOP."""
        if self._settled is not None:
            return self._settled
        self.cleaning = True
        snapshot = self.ctrl.snapshot()
        if self.gated and snapshot.flight_active:
            self.flight_requested = True
        if self.disconnected:
            self.ctrl.release_control()
            self.rec.event("lease_lost", "地面端断开，已停止续租，不代发控制命令")
        landed = self.gated and _grounded(snapshot)
        if self.flight_requested:
            try:
                self._protect_landing()
            except (RuntimeError, OSError, ValueError) as exc:
                landed = False
                self.rec.event("cleanup", f"未确认落地停桨和任务结束 · {exc}")
            else:
                landed = True
                self.rec.event("landed", "机载保护已落地" if self.disconnected else "SITL 已确认落地")
        self._settled = landed
        return landed

    def close(self):
        """Stop ROS only after the landing evidence and late command outcomes are settled."""
        landed = self.settle_flight()
        self.ctrl.stop()
        write_json(
            self.rec.path / "controller.json",
            [{"source": e.source, "message": e.message} for e in self.log.snapshot()],
        )
        if self.telemetry:
            self.telemetry.close()
        return landed


def layout_preflight(scene, options):
    """Check the same frozen layout and effective camera selection for Qt and SITL."""
    if not ("layout_hash" in scene or "layout" in scene.get("world", {}) or "inspection_plan" in scene):
        return None
    from ..inspection_plan import SIDE_CAMERAS, preflight

    rig = options.get("camera_rig")
    if options["inspection"]:
        from ..camera_rig import cameras
        from ..inspection_media.handoff import check_sync

        selected = cameras(rig, options["sensors"]) if rig else {}
        for name in ("down", *SIDE_CAMERAS):
            camera = selected.get(name)
            if not camera or not camera["required"] or not camera["outputs"]["record"]:
                raise ValueError(f"双侧巡检必须启用并录像 {name}")
            if name in SIDE_CAMERAS and (camera["role"] != "inspection" or not camera["outputs"]["snapshot"]):
                raise ValueError(f"双侧巡检必须由 {name} 抓拍")
        check_sync(selected)
    # A manual session may fly with the original refresh camera only. Its
    # nominal coverage plan is still checked, without claiming either side was recorded.
    result = preflight(scene, rig if options["inspection"] else None)
    if not options["inspection"]:
        result["planning_rig_hash"] = result.pop("rig_hash")
    plan = scene["inspection_plan"]
    if options["tag_search"] and options["search_forward_clearance_m"] > plan["search_forward_clearance_m"]:
        raise ValueError("前向搜索声明超出布局已核实的净空，请重新核定")
    return result


def _check_layout(rec):
    """Freeze the coverage denominator before creating the 02 peer."""
    scene = rec.manifest["scene"]
    if result := layout_preflight(scene, rec.manifest["experiment"]):
        rec.update(plan_preflight=result)
        write_json(rec.path / "inspection_plan.json", scene["inspection_plan"])


def run(spec):
    """Use a separate ROS context for monitoring. Only this worker owns the namespace."""
    check_namespace()
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    from .observer import Observer
    from .versions import loaded_stack

    ap = spec.pop("ardupilot")
    station_fd = spec.pop("station_fd", None)
    session = spec.pop("station_id", None)
    from ..experiment import load_experiment

    # Validate again at the process boundary, including defaults of optional sensors.
    spec["experiment"] = load_experiment(spec["experiment"])
    imaging = spec["experiment"]["video"]["backend"] != "none"
    if imaging:
        import cv2

        cv2.setNumThreads(1)
    elif spec.get("camera") is not None or spec.get("calibration") is not None:
        raise ValueError("无图 SITL 不接受镜头或标定输入")
    if spec["experiment"]["camera_rig"]:
        # UE packing repeatedly returns from native code while the tap and JPEG workers run.
        # Limit interpreter contention inside this worker only. Keep the FDM and camera clocks.
        interval = 1 / 2400 if spec["experiment"]["video"]["backend"] == "ue" else 1 / 1200
        sys.setswitchinterval(min(sys.getswitchinterval(), interval))
    rec = Recorder(**spec)
    if rec.manifest["experiment"]["fault"] in ("late_result", "delay_raw"):
        os.environ["VISUAL_SIM_RELEASE_DELAY"] = (
            "0.5" if rec.manifest["experiment"]["fault"] == "late_result" else "0.04"
        )

    def monitor():
        try:
            executor.spin()
        except Exception:  # noqa: BLE001 - forward executor failures to the mission thread.
            obs.feed.error = traceback.format_exc()

    stack = obs = executor = spin = mission = None
    status, error = "complete", None

    @contextmanager
    def cleanup_step():
        """A failed media or camera shutdown must not skip FCU and log cleanup."""
        nonlocal status, error
        try:
            yield
        except Exception as exc:  # noqa: BLE001 - preserve the primary cause and continue cleanup.
            with suppress(BrokenPipeError):
                traceback.print_exc()
            status, error = "failed", error if status == "failed" and error else str(exc)
            rec.event("cleanup", str(exc))

    channel = socket.socket(fileno=station_fd) if station_fd is not None else None
    try:
        print(f"本机隔离 SITL · {rec.path}", flush=True)
        if station_fd is not None:
            # Record the owner before any preflight step can abort the station.
            rec.update(station_id=session, driver=STATION_DRIVER, reproduce=None)
        rec.update(loaded_stack=loaded_stack(workspace()))
        _check_layout(rec)
        write_configs(rec)
        stack = Stack(rec, ap)
        os.environ.update(ROS_HOME=str(rec.path / "ros"), ROS_LOG_DIR=str(stack.logs))
        rclpy.init(args=[], domain_id=DOMAIN, signal_handler_options=rclpy.SignalHandlerOptions.NO)
        if "startup_calls" in rec.manifest["experiment"]["metrics"]:
            from .diagnostics import startup_calls

            startup_calls(rec)
        obs = Observer(rec)
        executor = SingleThreadedExecutor()
        executor.add_node(obs)
        spin = threading.Thread(target=monitor, daemon=True)
        spin.start()
        mission = Mission(rec, stack, obs)
        if station_fd is None:
            mission.execute()
        else:
            from .station_link import serve

            try:
                status, error = serve(mission, channel, session)
            except ConnectionError as exc:
                mission.disconnected = True
                status, error = "failed", f"地面站控制通道意外断开 · {exc}"
                rec.event("disconnected", error)
    except StopRequested:
        error, status = "收到停止请求", "cancelled"
        rec.event("cancelled", error)
    except Exception as exc:  # noqa: BLE001 - the isolated worker must persist its terminal state.
        status, error = "failed", str(exc)
        rec.event("failed", error)
        log = (stack.logs if stack else rec.path / "logs") / "exception.log"
        with cleanup_step():
            log.parent.mkdir(exist_ok=True)
            log.write_text(traceback.format_exc(), encoding="utf-8")
        with suppress(BrokenPipeError):
            print(f"实验中止 · {error}  详情见 {rec.path / 'logs' / log.name}", file=sys.stderr)
    finally:
        if channel is not None:
            # unshare --fork holds a duplicate until worker exit. Half-close all
            # copies so the station can drain receipts before a slow archive.
            with suppress(OSError):
                channel.shutdown(socket.SHUT_WR)
            with cleanup_step():
                channel.close()
        if mission:
            # The workbench may have closed both output pipes before the worker settles.
            with suppress(BrokenPipeError):
                print("正在收尾 · 等待落地停桨、采集结算与日志归档", flush=True)
            landed = False
            with cleanup_step():
                landed = mission.close()
            if mission.flight_requested and not landed and status != "failed":
                status, error = "failed", "SITL 未确认落地停桨和任务结束"
            if station_fd is not None:
                with cleanup_step():
                    rec.update(flight_status=status, landed=landed, disconnected=mission.disconnected)
            if mission.media:
                with cleanup_step():
                    rec.update(flight_status=status)
                if not mission.media.closed:
                    if landed and obs.feed.rig and not mission.media.active:
                        with cleanup_step():
                            obs.feed.rig.finish_recording()
                    with cleanup_step():
                        summary = mission._complete_delivery(landed, error)
                        if (summary["terminal"] != "08" or summary["error"]) and status != "cancelled":
                            status, error = "failed", error or summary["error"] or "巡检交付失败"
                with cleanup_step():
                    mission.media.close()
        # The odometry child must acknowledge the tail after the final FDM packet.
        if stack:
            for name in reversed(list(stack.processes)):
                if name != "odin":
                    with cleanup_step():
                        stack.stop(name)
        if obs and (obs.feed.threads or obs.feed.rig):
            with cleanup_step():
                obs.feed.close()
        if obs and obs.feed.rig and obs.feed.error:
            status, error = "failed", error or obs.feed.error
        if obs and obs.feed.odom:
            with cleanup_step():
                obs.feed.odom.channel.close()
        if stack:
            with cleanup_step():
                stack.close()
        if executor:
            with cleanup_step():
                executor.shutdown()
        if spin:
            with cleanup_step():
                spin.join()
        if obs:
            with cleanup_step():
                obs.destroy_node()
        if rclpy.ok():
            with cleanup_step():
                rclpy.shutdown()
        archived = False
        if stack:
            with cleanup_step():
                stack.archive()
                archived = True
        # Replaying a whole flight's line decisions can exceed the live queue in milliseconds.
        rec.end_live()
        if imaging and obs:
            with cleanup_step():
                from ..line.collect import append_line, trace_file

                if (rec.manifest["experiment"]["strategy"].startswith("line")
                        or (station_fd is not None and trace_file(rec.path / "logs/line-input.jsonl"))):
                    append_line(rec, obs.feed.frames)
        final = {}
        if station_fd is not None:
            final["archive_status"] = "complete" if archived and not rec.timeline_error else "failed"
        rec.close(status, error=error, **final)
    return {"complete": 0, "failed": 1, "cancelled": 130}[status]


if __name__ == "__main__":
    check_namespace()
    raise SystemExit(run(json.loads(sys.stdin.readline())))
