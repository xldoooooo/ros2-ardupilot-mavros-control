"""Isolated waypoint SITL run. Do not use with a physical flight controller."""

from __future__ import annotations

import itertools
import json
import math
import os
import select
import sys
import threading
import time
import traceback

from ..recording import Recorder, write_json
from .isolation import DOMAIN, check_namespace, verify_sockets, workspace
from .parameters import write_configs
from .stack import Stack, Telemetry


class StopRequested(Exception):
    """The parent requested shutdown or its input pipe disappeared."""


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

    def wait(self, predicate, timeout, label):
        """Collect evidence continuously while the original control chain progresses."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self.cleaning and select.select([sys.stdin], [], [], 0)[0]:
                raise StopRequested
            self.stack.check()
            if self.node.feed.error:
                raise RuntimeError(self.node.feed.error)
            if self.telemetry and self.telemetry.error:
                raise self.telemetry.error
            if not self.cleaning:
                self._perturb()
            value = predicate()
            if value:
                return value
            time.sleep(0.01)
        snapshot = self.ctrl.snapshot()
        raise TimeoutError(
            f"{label} 超时，{snapshot.status_message} {snapshot.failsafe_reason}，"
            f"模式 {snapshot.autopilot_mode}，连接 {snapshot.connected}，"
            f"定位 {snapshot.local_position_valid}，服务日志见 {self.stack.logs}"
        )

    def finish(self, ticket, timeout=60):
        result = self.wait(
            lambda: self.ctrl.wait_for_result(ticket, timeout=0.001), timeout, f"命令 {ticket}"
        )
        self.rec.event("mission", result.message, command=result.command, success=result.success)
        print(f"{self.rec.seconds():7.2f} s   {result.command}   {result.message}", flush=True)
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

    def _gate(self):
        """Require the simulated FCU, external-only EKF and isolated graph before motion."""
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters

        self.stack.check()
        client = self.node.create_client(GetParameters, "/onboard_control_node/get_parameters")
        names = [
            "simulation_calibration",
            "waypoint_tolerance",
            "waypoint_hold_seconds",
            "waypoint_arrival_speed_tolerance",
            "pose_timeout_seconds",
        ]
        if self.options["tag_search"]:
            names.extend(("tag_search_speed_mps", "tag_search_acceleration_mps2", "tag_search_limit_m",
                          "tag_search_margin_m", "tag_search_observe_seconds", "tag_search_timeout_seconds",
                          "tag_search_forward_clearance_m", "tag_search_stop_speed_mps", "tag_search_stop_error_m"))
            if self.options["search_step_m"]:
                names.extend(("tag_search_step_m", "tag_search_dwell_seconds"))
        self.wait(client.service_is_ready, 10, "机载参数服务")
        future = client.call_async(GetParameters.Request(names=names))
        self.wait(future.done, 10, "机载参数读回")
        values = future.result().values
        if (
            len(values) != len(names)
            or values[0].type != ParameterType.PARAMETER_BOOL
            or values[0].bool_value
        ):
            raise RuntimeError("未确认关闭机载演示校准")
        onboard = {k: v.double_value for k, v in zip(names[1:], values[1:])}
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
        self.node.destroy_client(client)
        if not self.telemetry.ready() or not self.telemetry.prearm or not self.node.feed.last:
            raise RuntimeError("缺少独立 FDM 或飞控参数读回")
        snap = self.ctrl.snapshot()
        if not (
            snap.local_position_valid
            and snap.control_authority
            and snap.connected
            and snap.thrust_mode_verified
            and not snap.endpoint_conflict
            and not snap.setpoint_conflict
        ):
            raise RuntimeError("本地控制、定位或唯一端点未就绪")
        if self.node.feed.error or not self.node.ekf_rows or not self.node.bridge_rows:
            raise RuntimeError("缺少独立传感器、定位桥或 EKF 样本")
        ext = self.node.extnav
        origin = [ext.lever_arm_x_m, ext.lever_arm_y_m, ext.lever_arm_z_m]
        angles = [ext.installation_roll_rad, ext.installation_pitch_rad, ext.installation_yaw_rad]
        if math.dist(origin, self.options["offset"]) > 1e-6 or any(angles):
            raise RuntimeError("模拟 Odin 原点或安装角与闭环输入约定不一致")
        if (
            not ext.odin_session_id
            or ext.correction_valid
            or ext.revision
            or ext.final_sample_correction_valid
        ):
            raise RuntimeError("飞前 Odin 会话或修正状态与空初始条件不符")
        gates = verify_sockets(self.stack.processes, self.ctrl, self.node)
        gates.update(
            offset=origin,
            installation_rad=angles,
            parameters=dict(self.telemetry.parameters),
            origin=self.telemetry.origin,
            simulation_calibration=values[0].bool_value,
            prearm=True,
            onboard=onboard,
            sources=self.stack.commands,
            session=self.node.extnav.odin_session_id,
            revision=self.node.extnav.revision,
            valid=self.node.extnav.correction_valid,
            window_size=self.node.tag.window_count if self.node.tag else None,
        )
        self.rec.update(preflight=gates)
        self.rec.event("preflight", "仅回环、231、仿真端点、独立真值、外部定位参数与控制权已核实")
        self.gated = True

    def execute(self):
        """Lock the selected strategy, generator and tracker from takeoff through landing."""
        from ground_station_core.models import (
            WaypointFlightStrategy,
            WaypointReferenceGenerator,
            WaypointTrackingController,
        )
        from ground_station_core.waypoint_io import Waypoint

        mode = self.options["correction"]
        points = []
        calibrated = False
        for row in self.node.points:
            selected = row.get("tag_id") is not None and (
                mode == "multi" or (mode == "single" and not calibrated)
            )
            points.append(
                Waypoint(
                    float(row["x"]),
                    float(row["y"]),
                    float(row["z"]),
                    math.radians(row.get("yaw_deg", 0)),
                    is_calibration=selected,
                    calibration_tag_id=row["tag_id"] if selected else 0,
                    continue_window=selected and bool(row.get("continue_window")),
                )
            )
            calibrated |= selected
        if not points or (mode != "off" and not calibrated):
            raise ValueError("SITL 需要航点，启用校准还需至少一个指定 tag_id 的航点")
        if self.options["baseline_hold_s"] and mode != "off":
            raise ValueError("首点分段悬停仅用于无校准对照，校准任务须保留完整滑窗")
        strategy = self.options["strategy"]
        profile = (
            WaypointFlightStrategy.LINE_FOLLOW if strategy.startswith("line")
            else WaypointFlightStrategy[strategy.upper()],
            WaypointReferenceGenerator[self.options["generator"].upper()],
            WaypointTrackingController[self.options["tracker"].upper()],
        )
        self.ctrl.start(domain_id=DOMAIN, discovery_range="LOCALHOST")
        self.node.feed.start(self.stack.start_simulator())
        self.wait(lambda: self.node.feed.last, 12, "独立 FDM")
        self.telemetry = Telemetry(self.rec)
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
        if self.options["tag_search"]:
            self.wait(lambda: getattr(self.node.status, "tag_search_protocol", 0) == 1,
                      10, "机载与校准服务双端自动寻码能力")
        self._gate()
        if strategy != "straight":
            error = self.ctrl.snapshot().strategy_error(profile[0])
            if error:
                raise RuntimeError(error)
        height = points[0].z
        self.finish(self.ctrl.request_takeoff(height, *profile))
        self.wait(
            lambda: (
                abs(self.ctrl.snapshot().z - height) < 0.08
                and math.hypot(self.ctrl.snapshot().vx, self.ctrl.snapshot().vy) < 0.07
            ),
            35,
            "起飞悬停",
        )
        if self.options["baseline_hold_s"]:
            self.finish(self.ctrl.request_waypoints(tuple(points[:1]), *profile))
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
            self.finish(self.ctrl.request_waypoints(tuple(points), *profile, **search), timeout)
        # Retain end-of-mission evidence while the original final-point hold is active.
        settled = time.monotonic()
        self.wait(lambda: time.monotonic() - settled > 1.0, 3, "终点保持")
        self.finish(self.ctrl.request_land(), 65)
        self.wait(lambda: not self.ctrl.snapshot().armed, 10, "SITL 降落确认")

    def close(self):
        self.cleaning = True
        if self.gated and self.ctrl.snapshot().armed:
            try:
                # Observe any actual LAND response to the fault before requesting cleanup.
                deadline = time.monotonic() + 3
                self.wait(
                    lambda: time.monotonic() >= deadline or not self.ctrl.snapshot().armed,
                    5,
                    "退出前保护观察",
                )
                if self.ctrl.snapshot().armed:
                    if self.ctrl.snapshot().autopilot_mode != "LAND":
                        self.finish(self.ctrl.request_land(), 50)
                    self.wait(lambda: not self.ctrl.snapshot().armed, 50, "保护降落确认")
                self.rec.event("landed", "SITL 已确认落地")
            except (RuntimeError, OSError, ValueError) as exc:
                self.rec.event("cleanup", str(exc))
        self.ctrl.stop()
        write_json(
            self.rec.path / "controller.json",
            [{"source": e.source, "message": e.message} for e in self.log.snapshot()],
        )
        if self.telemetry:
            self.telemetry.close()


def run(spec):
    """Use a separate ROS context for monitoring. Only this worker owns the namespace."""
    check_namespace()
    sys.path.insert(0, str(workspace()))
    import cv2
    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    from .observer import Observer

    ap = spec.pop("ardupilot")
    rec = Recorder(**spec)
    os.environ.update(ROS_HOME=str(rec.path / "ros"), ROS_LOG_DIR=str(rec.path / "logs"))
    if rec.manifest["experiment"]["fault"] in ("late_result", "delay_raw"):
        os.environ["VISUAL_SIM_RELEASE_DELAY"] = (
            "0.5" if rec.manifest["experiment"]["fault"] == "late_result" else "0.04"
        )
    cv2.setNumThreads(1)

    def monitor():
        try:
            executor.spin()
        except Exception:  # noqa: BLE001 - forward executor failures to the mission thread.
            obs.feed.error = traceback.format_exc()

    stack = obs = executor = spin = mission = None
    status, error = "complete", None
    print(f"本机隔离 SITL · {rec.path}", flush=True)
    try:
        write_configs(rec)
        stack = Stack(rec, ap)
        rclpy.init(args=[], domain_id=DOMAIN, signal_handler_options=rclpy.SignalHandlerOptions.NO)
        obs = Observer(rec)
        executor = SingleThreadedExecutor()
        executor.add_node(obs)
        spin = threading.Thread(target=monitor, daemon=True)
        spin.start()
        mission = Mission(rec, stack, obs)
        mission.execute()
    except StopRequested:
        error, status = "收到停止请求", "cancelled"
        rec.event("cancelled", error)
    except Exception as exc:  # noqa: BLE001 - the isolated worker must persist its terminal state.
        status, error = "failed", str(exc)
        rec.event("failed", error)
        log = rec.path / "logs" / "exception.log"
        log.parent.mkdir(exist_ok=True)
        log.write_text(traceback.format_exc(), encoding="utf-8")
        print(f"实验中止 · {error}  详情见 {log}", file=sys.stderr)
    finally:
        try:
            if mission:
                mission.close()
            if stack:
                stack.close()
            if obs and obs.feed.threads:
                obs.feed.close()
            if executor:
                executor.shutdown()
            if spin:
                spin.join()
            if obs:
                obs.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            if rec.manifest["experiment"]["strategy"].startswith("line") and obs:
                from ..line.collect import append_line
                append_line(rec, obs.feed.frames)
        except Exception as exc:  # noqa: BLE001 - preserve both the primary and cleanup errors.
            traceback.print_exc()
            status, error = "failed", error or str(exc)
            rec.event("cleanup", str(exc))
        rec.close(status, error=error)
    return {"complete": 0, "failed": 1, "cancelled": 130}[status]


if __name__ == "__main__":
    check_namespace()
    raise SystemExit(run(json.loads(sys.stdin.readline())))
