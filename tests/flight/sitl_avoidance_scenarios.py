"""显式运行隔离 SITL 的八个避障用例，按会话归档复核传感器、任务和实际运动。"""

import argparse
import json
import math
import sys
import threading
import time
from dataclasses import asdict
from itertools import pairwise
from pathlib import Path

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from ground_station_core.models import FlightMode
from ground_station_core.models import WaypointFlightStrategy as Strategy
from ground_station_core.models import WaypointReferenceGenerator as Generator
from ground_station_core.models import WaypointTrackingController as Tracking
from ground_station_core.waypoint_io import Waypoint
from visual_simulation.metrics import evaluate
from visual_simulation.preflight import resources
from visual_simulation.recording import ROOT, Recording
from visual_simulation.session import Session
from visual_simulation.ue.StrawberrySim.Source.storage_guard import reserve

LOCAL = ROOT / "visual_simulation/local"
SCENARIOS = ("straight", "hover_clear", "hover_brake", "hover_recover", "avoid", "avoid_recover",
             "timeout", "fault_cancel")
RECOVER = {"hover_brake", "hover_recover", "avoid_recover"}
BLOCKED = RECOVER | {"timeout", "fault_cancel"}
AUTO = {"hover_recover", "avoid", "timeout", "fault_cancel"}
# 只读消息枚举值，宿主不导入 ROS 接口或创建节点。
WAITING, EXECUTING, BRAKING, LAND = 1, 2, 3, 4
PLAN, CHECK_LINE = 1, 2
REACH_END, NO_PATH = 2, 3
MODE_HOVER, MODE_WAYPOINT = 3, 4


def require(condition, reason):
    """优化模式下也要执行所有安全门控和验收判定。"""
    if not condition:
        raise RuntimeError(reason)


def speed(s):
    return math.hypot(s.vx, s.vy)


class Flight:
    """一轮只持有一个隔离 Session 和一份冻结的授权，不在重连后继续发旧任务。"""

    def __init__(self, session, report):
        self.session, self.report = session, report
        self.name = report["scenario"]
        self.cursor = 0
        self.results = {}
        self.captures = []

    def start(self):
        """核实工作进程自身的端点检查，禁止退回宿主或现场连接。"""
        session = self.session
        require(type(session) is Session and session.domain_id == 231 and session.discovery_range == "LOCALHOST",
                "需要隔离 SITL 231 / LOCALHOST")
        missing = resources(session.spec, manual=True)
        require(not missing, " · ".join(missing))
        ready = threading.Event()

        def done(ok, message):
            if not ok:
                print(message, file=sys.stderr)
            ready.set()

        require(session.initialize_simulation(lambda _, msg: print(msg, file=sys.stderr), done), "会话未启动")
        self.report["record"] = str(session.path)
        started = ready.wait(150)
        require(started and session.ready, session.error or "等待隔离会话超时")
        manifest = json.loads((session.path / "manifest.json").read_text())
        gate = manifest["preflight"]
        require(manifest["station_id"] == session.id and manifest["mode"] == "sitl"
                and gate["domain"] == 231 and gate["discovery"] == "LOCALHOST" and gate["devices"] == ["lo"]
                and not gate["upstream"] and not gate["media"] and gate["prearm"], "未确认本次隔离预检")
        if session.options["native_planner"]:
            require(gate.get("scan_publishers") == 1, "未核实唯一仿真扫描源")
        s, self.instance, self.generation, self.grant = session.command_context()
        require(self.instance and self.generation and self.grant and not s.flight_active, "初始授权或待机状态不符")
        self.confirmed = {"confirmed_generation": self.generation, "confirmed_lease_generation": self.grant}
        self.route = dict(self.confirmed, confirmed_navigation=(s.navigation_frame, s.navigation_map))

    def wait(self, predicate, timeout, label):
        """显示帧只用于在线触发，命令终态和抓拍从独立可靠队列读取。"""
        deadline = time.monotonic() + timeout
        while True:
            s, instance, generation, grant = self.session.command_context()
            require(s.onboard_available and s.connected and not s.endpoint_conflict
                    and (instance, generation, grant) == (self.instance, self.generation, self.grant),
                    self.session.error or "连接、端点或控制授权已变化")
            for result in self.session.results_after(self.cursor):
                self.cursor = result.sequence
                if result.final:
                    self.results[result.ticket] = result
            self.captures.extend(self.session.take_captures())
            if predicate(s):
                return s
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{label} · {s.active_mode.name} · {s.status_message} · {s.avoidance_detail}")
            time.sleep(.02)

    def final(self, ticket, timeout, success=True):
        self.wait(lambda _: ticket in self.results, timeout, f"等待票 {ticket} 终态")
        result = self.results[ticket]
        self.report["commands"].append({"ticket": ticket, "command": result.command, "success": result.success,
                                        "message": result.message})
        require(result.success == success, f"{result.command} 票 {ticket} 终态不符 · {result.message}")
        return result

    def scan(self, visible, *, revision=None):
        """检查实际生效的新鲜扫描，不能仅凭入队成功或规划器在线心跳继续。"""
        def current(_):
            nonlocal row
            row = self.session.scan
            return (row and row["count"] and -.05 <= (time.time_ns() - row["stamp_ns"]) * 1e-9 <= .5
                    and bool(row["cylinder"]) == visible
                    and (revision is None or (row["revision"] == revision and not row["automatic"])))

        row = None
        self.wait(current, 10, f"等待圆柱扫描 visible={visible} revision={revision}")
        return row

    def change(self, enabled, center=None):
        revision = self.session.scan["revision"] + 1
        ticket = self.session.request_obstacle(enabled, center_xy=center, **self.confirmed)
        self.final(ticket, 5)
        row = self.scan(enabled, revision=revision)
        if enabled:
            require(tuple(row["cylinder"]["center"][:2]) == center, "圆柱中心与请求不符")
        return row

    def active(self, s):
        """只接受机载正在执行本次单航点的状态。"""
        return (s.active_command_identity == (self.session.source_id, self.grant, self.ticket)
                and s.active_mode == FlightMode.WAYPOINT and s.waypoint_count == s.waypoint_index == 1)

    def blocked(self, start, goal):
        """在移动中插障或等待静态阻挡，撤障、人工接管与超时保护互斥。"""
        if self.name == "hover_brake":
            moving = self.wait(lambda s: self.active(s) and s.avoidance_state == EXECUTING and speed(s) > .8,
                               15, "未进入移动插障区间")
            self.report["obstacle_insert_speed_m_s"] = speed(moving)
            require(moving.x + 1.2 < goal.x, "移动插障已经越过目标")
            self.change(True, (moving.x + 1.2, moving.y))

        def waiting(s):
            return self.active(s) and s.avoidance_state in (WAITING, BRAKING)

        blocked = self.wait(waiting, 10, "未进入原航点制动等待")
        if self.name == "hover_brake":
            start = blocked
            t = time.monotonic()
            self.wait(lambda s: waiting(s) and speed(s) < .15, 3, "遇障后实际速度未降到 0.15 m/s 以下")
            self.report["braking_seconds"] = time.monotonic() - t

        def held(s):
            require(waiting(s) and not self.captures, "阻挡期间丢失原航点、提前恢复或抓拍")
            return time.monotonic() >= end

        end = time.monotonic() + 2
        s = self.wait(held, 3, "阻挡观察")
        drift = math.hypot(s.x - start.x, s.y - start.y)
        self.report.update(blocked_drift_m=drift, blocked_capture_count=len(self.captures))
        require(drift < (.8 if self.name == "hover_brake" else .25), f"阻挡漂移 {drift:.3f} m")
        if self.name in RECOVER:
            removed = self.change(False)
            self.wait(lambda s: self.active(s) and s.avoidance_state == EXECUTING, 6, "撤障后未恢复原航点")
            self.report["recovery_seconds"] = self.session.elapsed - removed["t"]
        elif self.name == "fault_cancel":
            self.final(self.session.request_hover(**self.confirmed), 10)
            self.final(self.ticket, 5, success=False)
            self.change(False)
            self.wait(lambda s: s.active_mode == FlightMode.HOVER and not s.waypoint_count and not s.avoidance_state,
                      5, "悬停后仍有航点或避障活动")
            end = time.monotonic() + 2
            self.wait(lambda _: time.monotonic() >= end, 3, "撤障后取消观察")
        else:
            result = self.final(self.ticket, 22, success=False)
            require("避障等待超时" in result.message, f"失败原因不符 · {result.message}")
            self.report["expected_failure"] = result.message

    def run(self, strategy):
        """保留原专项 1.5 m 起飞、正前方 3 m 单巡检点和同票恢复条件。"""
        self.start()
        session = self.session
        profile = strategy, Generator.TRAPEZOIDAL_PROFILE, Tracking.TRAJECTORY_PD_DOB
        if strategy.requires_avoidance:
            self.scan(False)
            if self.name not in AUTO:
                self.change(False)
        self.final(session.request_takeoff(1.5, *profile, **self.route), 60)
        self.wait(lambda s: s.armed and abs(s.z - 1.5) < .08 and speed(s) < .07, 30, "起飞未稳定")
        if self.name in AUTO:
            require(self.scan(True)["automatic"], "圆柱未由稳定扫描自动触发")
        else:
            end = time.monotonic() + 2
            self.wait(lambda _: time.monotonic() >= end, 3, "初始环境观测")
        start = session.snapshot()
        goal = Waypoint(start.x + 3., start.y, 1.5, 0., is_inspection=True)
        if self.name == "avoid_recover":
            self.change(True, (goal.x, goal.y))
        if strategy.requires_avoidance:
            visible = self.name not in ("hover_clear", "hover_brake")
            first = self.scan(visible)
            self.wait(lambda s: s.avoidance_ready and session.scan and session.scan["t"] >= first["t"] + 1.2,
                      10, "未收到连续的新场景扫描")
            self.scan(visible)
        self.ticket = session.request_waypoints((goal,), *profile, **self.route)
        self.report.update(ticket=self.ticket, start_xy=[start.x, start.y], goal_xy=[goal.x, goal.y])
        if self.name in BLOCKED:
            self.blocked(start, goal)
        if self.name not in ("fault_cancel", "timeout"):
            self.final(self.ticket, 80)
            self.wait(lambda _: self.captures, 3, "未收到机载抓拍")
        if self.name != "timeout":
            self.final(session.request_land(**self.confirmed), 40)
        self.wait(lambda s: s.on_ground and not s.flight_active, 40 if self.name == "timeout" else 5, "未确认落地停桨")


def xyz(record, row):
    points = np.load(record.path / row["path"], allow_pickle=False)
    require(points.shape == (row["count"], 3) and row["count"] and np.isfinite(points).all(),
            f"点集无效 · {row['path']}")
    return points


def check_automatic(streams, pole):
    """回溯首个插障扫描之前的真实采样，排除悬停前误触发和跨断流累计。"""
    stamps = [r["stamp_ns"] for r in streams["scans"] if r["t"] <= pole["t"]]
    positions = {r["stamp_ns"]: r["pose"][:3] for r in streams["truth"]}
    for current, previous in pairwise(reversed(stamps)):
        dt = (current - previous) * 1e-9
        require(0 < dt <= .5 and positions[current][2] - pole["anchor"][2] > .2
                and math.dist(positions[current], positions[previous]) < .1 * dt,
                "自动插障前实际扫描断流、未升空或速度未稳定")
        if stamps[-1] - current >= 2_000_000_000:
            return
    raise RuntimeError("自动插障前连续稳定扫描不足 2 秒")


def check_scans(record, report):
    """按实际采集时间检查 Odin 交付、圆柱近表面和撤障后重新可见的后墙。"""
    streams = record.streams
    scans = streams["scans"]
    raw = {r["stamp_ns"] for r in streams["raw"] if r["valid"]}
    require(scans and all(r["stamp_ns"] in raw and r["count"] for r in scans), "扫描缺少已交付的对应 Odin 样本")
    changes = [e for e in streams["events"] if e["stage"] == "geometry"]
    require([(e["t"], e["revision"], e["cylinder"]) for e in changes] ==
            [(r["t"], r["revision"], r["cylinder"]) for i, r in enumerate(scans)
             if not i or scans[i - 1]["revision"] != r["revision"]], "几何事件与实际扫描不一致")
    report["scan_count"] = len(scans)
    name = report["scenario"]
    occupied = [e for e in changes if e["cylinder"]]
    if name == "hover_clear":
        require(not occupied, "无障碍对照出现圆柱")
        xyz(record, scans[-1])
        return
    require(len(occupied) == 1 and occupied[0]["automatic"] == (name in AUTO), "圆柱触发来源或次数错误")
    pole = occupied[0]
    x, y, _ = pole["cylinder"]["center"]
    if name in AUTO:
        ax, ay, _ = pole["anchor"]
        require((x, y) == (ax + 1.5, ay), "自动圆柱未按初始位置锚定")
        check_automatic(streams, pole)
    if name == "avoid_recover":
        require([x, y] == report["goal_xy"], "占用点不在本次目标")
    report.update(cylinder_xy=[x, y], inserted_s=pole["t"])
    row = next(r for r in scans if r["t"] == pole["t"])
    points = xyz(record, row)
    radius = pole["cylinder"]["size"][0] / 2
    # 本专项禁用定位扰动和测距噪声，可直接比较单精度 XYZ 与解析圆柱。
    require(radius == .18 and np.isclose(np.hypot(points[:, 0] - x, points[:, 1] - y), radius).any(),
            "首个圆柱扫描缺少半径 0.18 m 的近表面")
    removed = next((r for r in scans if r["t"] > row["t"] and not r["cylinder"]), None)
    for scan in (row, removed) if removed else (row,):
        ox, oy = scan["estimate"][:2]
        wall = scan["anchor"][0] + 6
        cloud = xyz(record, scan)
        wall_y = cloud[np.isclose(cloud[:, 0], wall), 1]
        shadow = np.abs(oy + (wall_y - oy) * (x - ox) / (wall - ox) - y) < radius / 2
        require(bool(shadow.any()) != bool(scan["cylinder"]), "后墙遮挡或撤障显露不符")
        if not scan["cylinder"]:
            report["removed_s"] = scan["t"]
    require(("removed_s" in report) == (name in RECOVER or name == "fault_cancel"), "撤障时序不符")


def check_planner(record, report, active):
    """区分心跳、原生候选轨迹、机载实际采用的路径和实际飞行净空。"""
    name = report["scenario"]
    streams = record.streams
    if name == "straight":
        require(not record.manifest.get("planner") and not streams["plans"]
                and all(s["avoidance_state"] == 0 for s in active), "直线对照依赖了规划器")
        return
    check_scans(record, report)
    avoid = name in ("avoid", "avoid_recover")
    mode = PLAN if avoid else CHECK_LINE
    plans = [p for p in streams["plans"] if p["request"] and p["sequence"] and p["ready"]]
    require(plans and all(p["mode"] == mode and p["waypoint_index"] == 1 and p["frame"] == "map"
                          and p["session"] and p["bridge_session"] and p["controller_session"] for p in plans),
            "缺少真实的当前航点规划结果")
    require(len({(p["session"], p["bridge_session"], p["controller_session"], p["task_revision"],
                  p["coordinate_revision"]) for p in plans}) == 1, "规划器、坐标或任务身份发生变化")
    report["plan_count"] = len(plans)
    if name in BLOCKED:
        require(any(p["status"] == NO_PATH and report["inserted_s"] <= p["t"] < report.get("removed_s", math.inf)
                    for p in plans), "无当前障碍对应的原生 NO_PATH 结果")
    paths = streams["executed_paths"]
    used = [row for row in paths if row["count"]]
    report.update(nonempty_path_count=len(used), empty_path_count=len(paths) - len(used))
    require(bool(used) == avoid, "机载非空路径与策略不符")
    if name not in ("timeout", "fault_cancel"):
        after = report.get("removed_s", 0)
        require(any(p["status"] == REACH_END and p["t"] >= after and (not avoid or p["segments"])
                    for p in plans), "缺少到达终点的有效规划结果")
        executed = [s for s in active if s["avoidance_state"] == EXECUTING and s["t"] >= after]
        require(executed, "未执行本次航点")
        if name in RECOVER:
            report["recovery_seconds"] = executed[0]["t"] - after
            require(report["recovery_seconds"] <= 6, "撤障 6 秒内未恢复原航点")
        if avoid:
            require(paths[-1]["count"] == 0 and used[-1]["t"] >= after, "执行路径未生效或任务结束未撤销")
            require(any(s["generator"] == Generator.PLANNER_TRAJECTORY for s in executed), "机载未执行规划器参考")
            xyz(record, used[-1])
    gap = evaluate(record)["clearance"]
    report["envelope_clearance_m"] = gap["clearance_m"]
    require(not gap["collision"], f"真实飞行包络接触 {gap['box']}，净距 {gap['clearance_m']:.3f} m")
    if name == "avoid":
        route = [r["pose"] for r in streams["truth"] if executed[0]["t"] <= r["t"] <= executed[-1]["t"]]
        clearance = min(math.dist(p[:2], report["cylinder_xy"]) - .18 for p in route)
        lateral = max(abs(p[1] - report["start_xy"][1]) for p in route)
        report.update(actual_min_cylinder_clearance_m=clearance, actual_max_lateral_offset_m=lateral)
        require(clearance > .35 and lateral > .4, f"实际绕行净距 {clearance:.3f} m，横向偏移 {lateral:.3f} m")


def audit(flight):
    """只在工作进程收尾后核对归档，禁止将清理降落、错票或重复抓拍算作通过。"""
    session, report, name = flight.session, flight.report, flight.name
    record = Recording(session.path)
    m, streams = record.manifest, record.streams
    require(m["station_id"] == session.id and m["status"] == m["archive_status"] == "complete"
            and m["landed"] and not m["disconnected"] and not m["timeline_writer"].get("error"), "会话归档不完整")
    events, statuses = streams["events"], streams["status"]
    require(not any(e["stage"] in ("unresolved", "stale_receipt", "rejected") for e in events), "存在未结或错代回执")
    request, = [e for e in events if e["stage"] == "request" and e["number"] == flight.ticket]
    identity = session.source_id, flight.grant, request["ticket"]
    final, = [e for e in events if e.get("command") == "waypoints" and e.get("final")
              and (e["source_id"], e["lease_generation"], e["sequence"]) == identity]
    expected = {"timeout": 2, "fault_cancel": 3}.get(name, 1)
    require(final["status"] == expected, f"原航点终态错误 · {final['detail']}")
    active = [s for s in statuses if s["control_mode"] == MODE_WAYPOINT and (s["active_command_source_id"],
              s["active_command_lease_generation"], s["active_command_sequence"]) == identity]
    require(active and all(s["waypoint_count"] == s["waypoint_index"] == 1 for s in active), "未确认同票单航点")
    report.update(raw_status_count=len(statuses), mission_sequence=request["ticket"],
                  max_reference_horizontal_speed=max(math.hypot(*r["velocity"][:2]) for r in streams["reference"]),
                  max_actual_horizontal_speed=max(math.hypot(*r["velocity"][:2]) for r in streams["control"]))
    check_planner(record, report, active)
    if name == "hover_brake":
        brake = [s for s in active if s["avoidance_state"] == BRAKING and s["t"] >= report["inserted_s"]]
        require(brake, "未出现机载制动状态")
        peak = max(math.hypot(*r["acceleration"][:2]) for r in streams["reference"]
                   if brake[0]["t"] <= r["t"] < report["removed_s"])
        report["braking_reference_acceleration_m_s2"] = peak
        require(math.isclose(peak, 2., abs_tol=1e-6), f"制动参考加速度 {peak:.4f} m/s²")
    elif name == "timeout":
        waited = [s for s in active if s["avoidance_state"] in (WAITING, BRAKING)]
        require(waited and "避障等待超时" in final["detail"] and "LAND" in final["detail"], "非避障锁存超时")
        deadline = waited[0]["t"] + waited[0]["avoidance_wait_remaining_seconds"]
        require(abs(final["t"] - deadline) < .5, "超时偏离原始等待截止时刻")
        require(any(s["avoidance_state"] == LAND and s["autopilot"] == "LAND" for s in statuses)
                and not any(e["stage"] == "request" and e["detail"] == "land" for e in events),
                "未观察到独立避障 LAND 锁存与飞控降落")
        report["land_confirmed_disarmed"] = True
    elif name == "fault_cancel":
        land = next(e for e in events if e["stage"] == "request" and e["detail"] == "land")
        after = [s for s in statuses if report["removed_s"] <= s["t"] < land["t"] and s["armed"]]
        require(after and all(s["control_mode"] == MODE_HOVER and not s["waypoint_count"]
                              and not s["avoidance_state"] for s in after),
                "悬停接管后原任务恢复")
        report["cancelled_task_did_not_resume"] = True
    captures = [e for e in events if e["stage"] in ("gimbal_capture", "ignored_capture")]
    report["waypoint_capture_count"] = len(captures)
    require(len(captures) == len(flight.captures) == int(expected == 1), "缺少、重复或非预期抓拍")
    if captures:
        photo = captures[0]
        require(all(photo[key] == value for key, value in asdict(flight.captures[0]).items())
                and photo["stage"] == "gimbal_capture" and photo["session_id"] == session.id
                and photo["ticket"] == flight.ticket and photo["point_no"] == photo["waypoint_index"] == 1
                and (photo["source_id"], photo["lease_generation"], photo["mission_sequence"]) == identity
                and photo["kind"] == 1 and photo["photo_no"] == "" and photo["sequence"] > 0
                and photo["t"] >= max(active[0]["t"], report.get("removed_s", 0)), "抓拍身份或时序错误")


def run(name, root):
    """每例单独预留和结算，出现异常先停止本轮，再报告失败。"""
    report = {"scenario": name, "success": False, "commands": []}
    strategy = (Strategy.STRAIGHT if name == "straight" else Strategy.AVOID
                if name in ("avoid", "avoid_recover") else Strategy.HOVER_ON_OBSTACLE)
    options = {"strategy": strategy.name.lower(), "native_planner": strategy.requires_avoidance,
               "video": {"backend": "none"}}
    try:
        session = Session(root, scene="cylinder", experiment=options)
        flight = Flight(session, report)
        try:
            flight.run(strategy)
        finally:
            cleanup = session.cleanup()
            report.update(terminal=session.terminal, landed=session.landed, archive_status=session.archive_status,
                          cleanup_errors=cleanup.errors)
        require(cleanup.success, "清理或归档失败")
        audit(flight)
        report["success"] = True
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, IndexError, StopIteration) as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=(*SCENARIOS, "all"), required=True)
    parser.add_argument("--root", type=Path, default=LOCAL / "runs", help="隔离会话记录根目录")
    parser.add_argument("--output", type=Path, help="可选 JSON 汇总，默认只输出到标准输出")
    args = parser.parse_args()
    root = args.root.expanduser().resolve()
    output = args.output.expanduser().resolve() if args.output else None
    if not root.is_relative_to(LOCAL.resolve()) or (output and not output.is_relative_to(LOCAL.resolve())):
        parser.error("记录和汇总须位于 visual_simulation/local/ 内")
    if output and (output.suffix != ".json" or output.exists()):
        parser.error("--output 需要未占用的 .json 文件名")
    reports = []
    for name in SCENARIOS if args.scenario == "all" else [args.scenario]:
        report = run(name, root)
        reports.append(report)
        print(json.dumps(report, ensure_ascii=False, allow_nan=False), flush=True)
        if not report["success"]:
            break
    if output:
        data = json.dumps(reports if args.scenario == "all" else report, ensure_ascii=False, indent=2) + "\n"
        with reserve([(output, len(data.encode()))]):
            output.parent.mkdir(parents=True, exist_ok=True)
            with output.open("x", encoding="utf-8") as stream:
                stream.write(data)
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
