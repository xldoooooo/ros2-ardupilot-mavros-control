"""ground_station with an isolated simulation backend and a detachable read-only workbench."""

import json
import math
import time
from pathlib import Path

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QApplication,
    QFileDialog,
)

from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.qt_ui.application import run_station
from ground_station_core.qt_ui.main_window import GroundStationWindow
from ground_station_core.qt_ui.preview_scene import (
    AVOIDANCE_EXECUTING,
    CLOUD_LIMIT,
    SceneFrame,
    SceneObstacle,
)
from ground_station_core.qt_ui.preview_tags import PreviewTags
from ground_station_core.qt_ui.theme import apply_theme
from ground_station_core.waypoint_io import Route, RouteTag

from .geometry import MAX_SCAN_GAP_NS
from .preflight import resources
from .scene import line_paths
from .session import Session
from .workbench.planning import PlanningReplay


class _LocalScene:
    """Preview only this private session's geometry and recorded sensor samples."""

    odin = None

    def __init__(self, session):
        self.session = session
        self.planning = PlanningReplay() if session.options["native_planner"] else None

    def refresh(self, snapshot, mode, domain_id, *, cloud=False, odin=False):
        """Expire old scans while the controller is busy. Display only the active execution."""
        session = self.session
        if mode != "simulation" or domain_id != session.domain_id or not session.ready:
            self.close()
            return SceneFrame()
        if self.planning is None:
            truth = session.truth
            return SceneFrame(cloud=(tuple(truth[1][:3]),)) if cloud and truth else SceneFrame()
        scan, clock = session.scan_frame()
        planning = self.planning
        try:
            planning.live(session.path, scan, clock, executing=snapshot.avoidance_state == AVOIDANCE_EXECUTING,
                          cloud=cloud)
        except (OSError, ValueError, KeyError, EOFError) as exc:
            self.close()
            return SceneFrame(reason=f"隔离扫描读取失败 · {exc}")
        if not scan:
            return SceneFrame(reason="等待隔离扫描")
        obstacles = ()
        if pole := planning.cylinder:
            obstacles = (SceneObstacle(tuple(pole["center"]), pole["size"][0] / 2, pole["size"][2]),)
        path = () if planning.execution is None else tuple(map(tuple, planning.execution.tolist()))
        points = ()
        if planning.xyz is not None:
            # Bound GUI work without modifying the full-resolution input used by the planner.
            step = max(1, math.ceil(len(planning.xyz) / CLOUD_LIMIT))
            points = tuple(map(tuple, planning.xyz[::step].tolist()))
        return SceneFrame(obstacles, path, points, "等待有效扫描" if cloud and not points else "")

    def close(self):
        if self.planning is not None:
            self.planning.clear()


def _read_tags(path):
    """Use the same schema with and without the ROS overlay on the desktop."""
    try:
        from correction_service.config import parse_tag_csv
    except ModuleNotFoundError:
        from correction_service.correction_service.config import parse_tag_csv
    return parse_tag_csv(path.read_text(encoding="utf-8-sig"))


class _Tags(PreviewTags):
    def __init__(self, session):
        super().__init__()
        self.session = session

    def refresh(self, snapshot, mode, domain_id):
        """Do not enter the parent class's hardware-client path, even on a stale UI tick."""
        if (not self.session.ready or mode != "simulation" or domain_id != self.session.domain_id
                or snapshot.navigation_frame != "odom"):
            self.invalidate()
            self.reason = "等待本轮隔离仿真就绪"
            return
        self._load_simulation()

    def _load_simulation(self):
        """Read only the session-local effective file, without consulting any host table."""
        if self.session.calibration_mode != "multi":
            self.invalidate()
            self.reason = "当前仿真未启用视觉校准，不使用 Tag 表"
            return
        try:
            path = self.session.path / "config/correction/tag_pose.csv"
            if self.source != str(path) or self.modified != path.stat().st_mtime_ns:
                self.table = _read_tags(path)
                self.modified = path.stat().st_mtime_ns
                self.source = str(path)
                self.reason = "仿真算法缓存 · 不代表物理位置"
        except (ImportError, OSError, ValueError) as exc:
            self.invalidate()
            self.reason = f"仿真标记缓存不可用 · {exc}"


class ResearchTools:
    """Session-scoped research actions. No control or observation survives a source change."""

    def __init__(self, window, session):
        self.window, self.session = window, session
        self.revision = 0
        self.bound_tags = self.bound_route = None
        self.backend = session.options["video"]["backend"]
        self.observer_error = ""
        self.cloud = window.preview.layer_actions["cloud"]
        self.preview = {"scene": _LocalScene(session), "tags": _Tags(session)}

    def attach(self, menu):
        """Only the active session may install its actions or observe route edits."""
        w = self.window
        self.menu = menu.addMenu("科研操作")
        self.viewer = self.menu.addAction("打开只读工作台", self.open_workbench)
        self.cloud_label = self.cloud.text()
        self.cloud.setText("仿真首回波点云" if self.session.options["native_planner"] else "仿真真值点")
        if self.session.options["native_planner"] and self.session.scene.get("world", {}).get("cylinder_demo"):
            self.pole_status = self.menu.addAction("等待圆柱场景扫描")
            self.pole_status.setEnabled(False)
            self._pole_request = None
            self._pole_actions = (
                self.menu.addAction("插入圆柱", lambda: self._obstacle(True)),
                self.menu.addAction("撤除圆柱并停用自动插入", lambda: self._obstacle(False)),
            )
        self.menu.addAction(self.cloud)
        self.capture = self.menu.addAction("")
        self.capture.setEnabled(False)
        self.capture.setVisible(bool(self.session.options.get("camera_rig")))
        if self.session.calibration_mode == "multi":
            self.menu.addSeparator()
            self.import_csv = self.menu.addAction("为当前航线指定 Tag CSV…", self.import_tags)
            self.clear_csv = self.menu.addAction("撤销指定，使用航线表或会话缓存", self.clear_tags)
        self.menu.addSeparator()
        for action, label in (
            ("hide_tags", "遮挡 Tag"), ("camera_stop", "暂停下视"),
            ("odin_freeze", "冻结 Odin"), ("odin_outage", "中断 Odin"),
        ):
            item = self.menu.addAction(label + " 2 秒", lambda checked=False, key=action: self.inject(key))
            if reason := self._unavailable(action):
                item.setEnabled(False)
                item.setText(f"{label} · {reason}")
        w.waypoints.waypoints_changed.connect(self._edited)
        if self.session.options["tag_search"]:
            clearance = self.session.options["search_forward_clearance_m"]
            w.waypoints.tag_search.setToolTip(f"仅本次提交生效，受机载限制。前方净空 {clearance:.2f} m。")
        else:
            w.waypoints.tag_search.setToolTip("本轮未启用自动寻码")
        self.refresh()

    def detach(self):
        """Remove the menu before the original preview's preferences become active."""
        self.window.waypoints.waypoints_changed.disconnect(self._edited)
        self.clear_tags()
        self.menu.close()
        self.menu.parentWidget().removeAction(self.menu.menuAction())
        self.menu.deleteLater()
        self.cloud.setText(self.cloud_label)

    def _active(self):
        w = self.window
        return (w._simulation.session is self.session and w._environment_active
                and not w._shutting_down and not w._cleanup_thread and self.session.ready)

    def _unavailable(self, action):
        if action in ("hide_tags", "camera_stop") and self.backend == "none":
            return "无图模式未启用下视"
        if action == "hide_tags" and self.backend == "ue":
            return "UE 直传不支持运行期遮挡"
        return ""

    def inject(self, action):
        """Report queuing separately from the isolated worker's acknowledgement."""
        if not self._active():
            return
        try:
            if reason := self._unavailable(action):
                raise ValueError(reason)
            self.session._send("inject", action=action, duration_s=2)
            self.window._simulation._warn(f"仿真扰动已排队 · {action} 2 秒")
        except ValueError as exc:
            self.window._simulation._warn(str(exc))

    def _obstacle(self, enabled):
        """Leave the displayed geometry unchanged until a new scan confirms the edit."""
        if not self._active() or not (scan := self._refresh_pole()):
            return
        try:
            ticket = self.session.request_obstacle(enabled)
            self._pole_request = ticket, scan["revision"]
            self._refresh_pole()
        except ValueError as exc:
            self.window._simulation._warn(str(exc))

    def _refresh_pole(self):
        """A receipt means queued. Only a newer manual scan proves the edit was applied."""
        scan, clock = self.session.scan_frame()
        fresh = bool(scan and scan["count"] and clock - scan["t"] <= MAX_SCAN_GAP_NS * 1e-9)
        if self._pole_request:
            ticket, revision = self._pole_request
            result = self.session.wait_for_result(ticket, 0)
            applied = fresh and not scan["automatic"] and scan["revision"] > revision
            if applied or (result is not None and not result.success):
                self._pole_request = None
        editable = fresh and self._pole_request is None
        for action in self._pole_actions:
            action.setEnabled(editable)
        if not editable:
            self.pole_status.setText("等待圆柱设置生效" if self._pole_request else "等待有效扫描")
            return None
        mode = "自动" if scan["automatic"] else "手动"
        pole = "有柱" if scan["cylinder"] else "无柱"
        self.pole_status.setText(f"{mode} · {pole} · 扫描修订 {scan['revision']}")
        return scan

    def import_tags(self):
        """Bind a CSV to this edit and the staged 02, including across the file dialog."""
        w = self.window
        if not self._active() or self.session.calibration_mode != "multi" or not w._availability.waypoint_edit:
            return
        revision, adapted = self.revision, w._upstream_route
        path, _ = QFileDialog.getOpenFileName(w, "绑定本轮航线的仿真算法表", "", "Tag CSV (*.csv)")
        if not path or not self._active():
            return
        if revision != self.revision or adapted is not w._upstream_route or not w._availability.waypoint_edit:
            w._simulation._warn("航线或执行状态已改变，未绑定 Tag 表")
            return
        try:
            self.bound_tags = {
                k: RouteTag(v.x, v.y, v.z, math.degrees(v.yaw_rad), v.size_m)
                for k, v in _read_tags(Path(path)).items()
            }
        except (ImportError, ValueError, OSError) as exc:
            self.clear_tags()
            w._simulation._warn(f"未绑定仿真 Tag 表 · {exc}")
            return
        self.bound_route = adapted
        self.menu.setTitle(f"科研操作 · 已指定 {len(self.bound_tags)} 码")
        self.clear_csv.setEnabled(True)
        w.activity_banner.set_message(f"仅对当前航线生效 · {path}", LogLevel.INFO)

    def clear_tags(self):
        self.bound_route = self.bound_tags = None
        self.menu.setTitle("科研操作")

    def _edited(self):
        """Even an immediate undo must not revive a simulation-only table."""
        self.revision += 1
        if self.bound_tags is not None:
            self.clear_tags()
            if not self.window._upstream_setting_route:
                self.window._simulation._warn("航点已改动，已撤销本轮指定的 Tag 表")

    def route(self, adapted=None):
        """02 displays raw points. Only its adapted inspection copy may use an explicit override."""
        route = self.window.waypoints.route
        if self.session.calibration_mode != "multi":
            return Route(route.waypoints, {})
        if self.bound_tags is not None and adapted is self.bound_route:
            return Route((adapted or route).waypoints, self.bound_tags)
        return route if adapted is None else Route(adapted.waypoints, {})

    def open_workbench(self):
        if not self._active():
            return
        try:
            self.session.open_workbench()
        except OSError as exc:
            self.window._simulation._warn(f"观察窗未启动，控制会话继续 · {exc}")

    def refresh(self):
        """Publish a replaceable snapshot. The observer never receives a command socket."""
        w, session = self.window, self.session
        panel = w.waypoints
        active = self._active()
        self.menu.setEnabled(active)
        editable = active and w._availability.waypoint_edit
        panel.tag_search.setEnabled(editable and session.options["tag_search"])
        if session.calibration_mode == "multi":
            self.import_csv.setEnabled(editable)
            self.clear_csv.setEnabled(editable and self.bound_tags is not None)
        if hasattr(self, "pole_status"):
            self._refresh_pole()
        if session.options.get("camera_rig"):
            self.capture.setText(session.capture or "等待采集状态")
        if not active:
            return
        row = panel.table.currentRow() if panel.table.selectedIndexes() else None
        profile = (panel.selected_strategy(), panel.selected_reference_generator(),
                   panel.selected_tracking_controller(), panel.selected_motion_guard())
        try:
            if w._task.inspecting:
                plan = w._upstream_sequence.plan
                session.observe(plan.waypoints, row, profile, dict(plan.route_tags), search=plan.tag_search)
            else:
                route = self.route()
                session.observe(route.waypoints, row, profile, route.tags, search=panel.tag_search.isChecked())
            self.observer_error = ""
        except (OSError, ValueError) as exc:
            if self.observer_error != str(exc):
                self.observer_error = str(exc)
                w._simulation._warn(f"观察快照写入失败 · {exc}")


def create_window(session, watch):
    """Use the normal station, starting offline with the exact preflighted CLI experiment."""
    return GroundStationWindow(
        event_log=EventLog(), simulation_root=session.root, startup_preferences_path=session.root / "station.json",
        initial_simulation=(session, watch),
    )


def run(root, scene, experiment, seed, watch):
    """Launch exclusively in simulation mode, without bootstrapping real services."""
    session = Session(root, scene, experiment, seed)
    missing = resources(session.spec, manual=True)
    print(session.summary(missing), flush=True)
    if missing:
        raise ValueError("ground_station 预检未通过 · " + " · ".join(missing))
    app = QApplication.instance() or QApplication([])
    apply_theme(app)
    window = create_window(session, watch)
    return run_station(app, window)


def _read_preview(path, session, revision):
    """Coalesce the two independently replaced snapshots without rolling back the editor."""
    draft, view = (json.loads((path / name).read_text()) for name in ("draft.json", "view.json"))
    if draft["session"] != session or view["session"] != session:
        raise ValueError("快照不属于当前会话")
    if draft["revision"] < revision or view.get("revision", draft["revision"]) != draft["revision"]:
        return None
    return draft, view


def watch(path):
    """Attach after a restart using two small atomic snapshots. No command endpoint."""
    from .workbench.window import WorkbenchWindow

    path = Path(path)
    manifest = json.loads((path / "manifest.json").read_text())
    session = manifest["station_id"]
    # Freeze survey geometry once. Changing the route must not move segment-linked tape.
    physical = dict(manifest["scene"])
    if not physical.get("layout_hash"):
        physical["lines"] = [
            dict(points=points.tolist(), **{k: line[k] for k in ("color", "width", "defects") if k in line})
            for line, points in zip(physical["lines"], line_paths(physical))
        ]
    physical.pop("segments", None)
    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow(scene=manifest["scene"], camera=manifest["camera"])
    window.attach_session(manifest)
    window.show()
    revision = -1
    selected = None
    manifest_stamp = None

    def refresh():
        nonlocal revision, selected, manifest_stamp
        try:
            # A full factory snapshot may contain thousands of boxes. Only
            # reread it after atomic replacement, even while the viewer is paused.
            stamp = (path / "manifest.json").stat().st_mtime_ns
            if stamp != manifest_stamp:
                latest = json.loads((path / "manifest.json").read_text())
                if latest["station_id"] != session or latest["scene"].get("layout_hash") != physical.get("layout_hash"):
                    raise ValueError("会话或布局已更改，请重新打开工作台")
                if latest["status"] != "running":
                    timer.stop()
                    if window.world.unreal:
                        window.world.unreal.stop()
                    window.context.setText("会话已结束 · 可回放本轮记录")
                    return
                manifest_stamp = stamp
            if window.session_paused():
                return
            pair = _read_preview(path, session, revision)
            if pair is None:
                return
            draft, view = pair
            scene = None
            if draft["revision"] > revision:
                revision, selected = draft["revision"], draft["selected"]
                scene = dict(physical, waypoints=draft["points"])
            pose = view["truth"][1] if view["truth"] else None
            status = f"{session[:8]} · 草稿 {revision} · {view['detail']}"
            if view.get("capture"):
                status += " · " + view["capture"]
            if "scan" in view:
                age = time.monotonic() - (view.get("received_at") or time.monotonic())
                window.map.planning.live(path, view["scan"], view["time"] + age,
                                         executing=view.get("avoidance_state") == AVOIDANCE_EXECUTING)
            window.update_session(scene, pose, selected, status, t=view.get("time", 0))
        except (KeyError, OSError, ValueError, EOFError) as exc:
            window.map.planning.clear()
            if window.world.unreal:
                window.world.unreal.stop()
            window.update_session(status=f"观察数据不可用 · {exc}")

    timer = QTimer(window)
    timer.timeout.connect(refresh)
    timer.start(100)
    # Follow the same append-only simulation samples as playback. Never change
    # station polling, command receipts or the control lease to pace a viewer.
    if physical.get("world", {}).get("crop"):
        panel = window.world
        panel.live_drive = []
        cursor = 0

        def animate():
            nonlocal cursor
            if not timer.isActive():
                clock.stop()
                return
            try:
                size = len(panel.live_drive)
                with (path / "timeline.jsonl").open("rb") as stream:
                    stream.seek(cursor)
                    for line in stream:
                        if not line.endswith(b"\n"):
                            break
                        if line.startswith(b'{"stream":"drive",'):
                            panel.live_drive.append(json.loads(line))
                        elif panel.unreal and line.startswith(b'{"stream":"rig",'):
                            panel.unreal.live_rig.append(json.loads(line))
                        cursor += len(line)
                observing = panel.mode.currentIndex() or (panel.unreal and panel.unreal.peer)
                if len(panel.live_drive) > size and not window.session_paused() and observing:
                    sample = panel.live_drive[-1]
                    if sample.get("valid", True) and sample.get("pose") is not None:
                        panel.display(sample["pose"], {"truth": sample}, panel.preview, sample["t"])
            except (OSError, ValueError) as exc:
                window.warn(f"读取气流记录失败  {exc}")
                clock.stop()

        clock = QTimer(window)
        clock.timeout.connect(animate)
        clock.start(16)
    return app.exec()
