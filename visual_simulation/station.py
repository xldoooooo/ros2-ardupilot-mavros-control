"""ground_station with an isolated simulation backend and a detachable read-only workbench."""

import json
import math
from pathlib import Path

import yaml
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QMenu,
    QPlainTextEdit,
    QPushButton,
)

from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.models import (
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ground_station_core.qt_ui.main_window import GroundStationWindow
from ground_station_core.qt_ui.preview_scene import SceneFrame
from ground_station_core.qt_ui.preview_tags import PreviewTags
from ground_station_core.qt_ui.theme import apply_theme
from ground_station_core.waypoint_io import Route, RouteTag

from .experiment import experiment_fields, inspection04_imaging
from .layout import LAYOUTS, layout_choices, load_layout
from .preflight import resources
from .recording import ROOT
from .scene import line_paths, load_scene
from .session import Session


class _LocalScene:
    """Use the inherited telemetry only. Never open a second host DDS subscriber."""

    odin = None

    def __init__(self, session, show_truth):
        self.session = session
        self.show_truth = show_truth

    def refresh(self, *args, **kwargs):
        if self.session.ready and self.show_truth.isChecked() and self.session.truth:
            return SceneFrame(cloud=(tuple(self.session.truth[1][:3]),))
        return SceneFrame()

    def close(self):
        pass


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
        """Read only the session-local effective file, never the lightweight demo table."""
        if self.session.calibration_mode != "multi":
            self.invalidate()
            self.reason = "当前仿真未启用视觉校准，不使用 Tag 表"
            return
        try:
            path = self.session.path / "config/correction/tag_pose.csv"
            self._simulation = True
            if self.source != str(path) or self.modified != path.stat().st_mtime_ns:
                self.table = _read_tags(path)
                self.modified = path.stat().st_mtime_ns
                self.source = str(path)
                self.reason = "仿真算法缓存 · 不代表物理位置"
        except (ImportError, OSError, ValueError) as exc:
            self.invalidate()
            self.reason = f"仿真标记缓存不可用 · {exc}"


class StationWindow(GroundStationWindow):
    """Keep the real ground_station editor, flight controls, gating, submission and task feedback."""

    def __init__(self, session, watch=True):
        self.session = session
        self.open_on_ready = watch
        self.owner = None
        super().__init__(
            ros_controller=session,
            environment=session,
            event_log=EventLog(),
            startup_preferences_path=session.root / "station.json",
        )
        imaging = session.options["video"]["backend"].upper()
        self.setWindowTitle(f"综合仿真 · ground_station 手动 · {imaging} · 上位机关闭")
        self.auto_connect_checkbox.hide()
        self.login_autostart_checkbox.hide()
        self.reboot_fcu_button.hide()
        self.restart_onboard_button.hide()
        self.operations.hardware_slot.hide()
        self.operations.communication_test_button.hide()
        self.operations.origin_settings_button.hide()
        self.operations.simulation_button.setText("启动手动闭环")
        self.operations.takeoff_altitude_input.setDecimals(2)
        for key, button in self._page_buttons.items():
            if key != "flight":
                button.hide()
        self.view_button = QPushButton("打开工作台")
        self.view_button.clicked.connect(self._open_workbench)
        self.replay_button = QPushButton("回放本轮")
        self.replay_button.clicked.connect(lambda: self._simulation.replay_record(self.session.path))
        self.sim_options = QPushButton("仿真选项")
        menu = QMenu(self.sim_options)
        if session.calibration_mode == "multi":
            menu.addAction("为当前航线指定 Tag CSV…", self._import_tags)
            menu.addAction("撤销指定，使用航线表或会话缓存", self._clear_tags)
            menu.addSeparator()
        for label, action in (
            ("遮挡 Tag", "hide_tags"),
            ("暂停下视", "camera_stop"),
            ("冻结 Odin", "odin_freeze"),
            ("中断 Odin", "odin_outage"),
        ):
            item = menu.addAction(label + " 2 秒", lambda checked=False, key=action: self._inject(key))
            if action in ("hide_tags", "camera_stop") and imaging == "NONE":
                item.setEnabled(False)
                item.setText(f"{label} · 无图模式未启用下视")
            if action == "hide_tags" and session.options["video"]["backend"] == "ue":
                item.setEnabled(False)
                item.setText("遮挡 Tag · UE 直传不支持运行期遮挡")
        self.sim_options.setMenu(menu)
        self.bound_route = self.bound_tags = None
        self.waypoints.waypoints_changed.connect(self._revoke_bound_tags)
        truth = QCheckBox("真值点")
        for button in (self.view_button, self.replay_button, self.sim_options, truth):
            self.nav_left.layout().addWidget(button)
        if layout := session.scene.get("world", {}).get("layout"):
            site = {"fuyang": "富阳", "jiande": "建德"}.get(layout["farm"], layout["farm"])
            rig = session.options.get("camera_rig")
            assembly = rig["aircraft_id"] if rig else "refresh"
            self.survey = QLabel(f"{site} r{layout['revision']} · {len(layout['aisles'])} 廊 · {assembly} · {imaging}")
            self.survey.setToolTip(f"{layout['layout_id']} · 修订 {layout['revision']}\n"
                                   f"布局摘要 {session.scene['layout_hash']}\n"
                                   "手动会话 · 上位机媒体业务已关闭")
            self.nav_left.layout().addWidget(self.survey)
        self.preview.bind_source(session.preview_samples, scene=_LocalScene(session, truth), tags=_Tags(session))
        truth.setChecked(self.preview.layer_actions["cloud"].isChecked())
        truth.toggled.connect(self.preview.layer_actions["cloud"].setChecked)
        panel = self.waypoints
        for index in range(panel.strategy_combo.count()):
            item = panel.strategy_combo.model().item(index)
            if panel.strategy_combo.itemData(index) not in session.strategies.values():
                item.setEnabled(False)
                item.setToolTip("请结束会话并重新选择视觉或原生规划环境")
        options = session.options
        panel.reference_combo.setCurrentIndex(WaypointReferenceGenerator[options["generator"].upper()].value)
        panel.tracking_combo.setCurrentIndex(WaypointTrackingController[options["tracker"].upper()].value)
        panel.strategy_combo.setCurrentIndex(session.strategies[options["strategy"]].value)
        if not options["tag_search"]:
            panel.tag_search.hide()
        else:
            panel.tag_search.setToolTip(
                f"仅本次提交有效，实际移动受机载限制。允许前方净空 {options['search_forward_clearance_m']:.2f} m。"
            )
        rows = session.scene["waypoints"]
        if rows:
            self.operations.takeoff_altitude_input.setValue(rows[0]["z"])
        panel.replace_waypoints(session.initial_points(), session.scene["name"])
        self._timer.timeout.connect(self._observe)
        self._observe()

    def _on_shutdown_done(self, report):
        if self.owner:
            self.owner.setEnabled(True)
            self.owner.show()
            self.owner._timer.start()
            self.owner._auto_connect_timer.start()
            if self.session.error:
                self.owner.activity_banner.set_message(f"隔离仿真失败 · {self.session.error}", LogLevel.ERROR)
            else:
                self.owner.activity_banner.set_message("已退出隔离仿真，上位机连接保持关闭", LogLevel.INFO)
            self.owner._upstream.set_session_mode("normal")
            self.owner._inspection_window = None
        super()._on_shutdown_done(report)

    def _auto_connect_hardware(self):
        """Disallow a deferred auto-connect callback even if a saved preference changes."""

    def _initialize_hardware(self):
        """Never let a queued or programmatic hardware-button signal leave the local session."""

    def _test_hardware_communication(self):
        """This window has no physical communication endpoints."""

    def _initialize_simulation(self):
        if self.session.busy or self.session.worker or self._workflow_busy or self._shutting_down:
            self.activity_banner.set_message("请先结束当前隔离会话", LogLevel.WARN)
            return
        super()._initialize_simulation()

    def _can_switch_avoidance_backend(self, snapshot):
        return False

    def _can_switch_navigation(self, snapshot):
        return False

    def _show_page(self, key):
        if key == "flight":
            super()._show_page(key)

    def _inject(self, action):
        if action == "hide_tags" and self.session.options["video"]["backend"] == "ue":
            self.activity_banner.set_message("UE 直传不支持运行期遮挡 Tag，请离线编辑退化布局", LogLevel.WARN)
            return
        try:
            self.session._send("inject", action=action, duration_s=2)
            self.activity_banner.set_message(f"仿真扰动 · {action} 2 秒", LogLevel.WARN)
        except ValueError as exc:
            self.activity_banner.set_message(str(exc), LogLevel.WARN)

    def _import_tags(self):
        path, _ = QFileDialog.getOpenFileName(self, "绑定本轮航线的仿真算法表", "", "Tag CSV (*.csv)")
        if not path:
            return
        try:
            table = _read_tags(Path(path))
            self.bound_tags = {
                k: RouteTag(v.x, v.y, v.z, math.degrees(v.yaw_rad), v.size_m) for k, v in table.items()
            }
            self.bound_route = self.waypoints.waypoints
            self.sim_options.setText(f"仿真表 · {len(table)} 码")
            self.activity_banner.set_message(f"仅对当前航线生效 · {path}", LogLevel.INFO)
        except (ImportError, ValueError, OSError) as exc:
            self._clear_tags()
            self.activity_banner.set_message(str(exc), LogLevel.WARN)

    def _clear_tags(self):
        self.bound_route = self.bound_tags = None
        self.sim_options.setText("仿真选项")

    def _revoke_bound_tags(self):
        """An edit followed by undo must not resurrect a previously imported CSV."""
        if self.bound_route is not None:
            self._clear_tags()
            self.activity_banner.set_message("航点已改动，已撤销本轮指定的 Tag 表", LogLevel.WARN)

    def _editor_route(self):
        """The shared submission step freezes the selected table alongside the edited points."""
        return Route(self.waypoints.waypoints, self._route_tags())

    def _route_tags(self):
        if self.session.calibration_mode != "multi":
            return {}
        if self.bound_route is not None:
            if self.bound_route == self.waypoints.waypoints:
                return self.bound_tags
            self._revoke_bound_tags()
        route = getattr(self.waypoints, "route", None)
        return route.tags if route else {}

    def _on_environment_done(self, success, message):
        if not success:
            self._reset_session()
        super()._on_environment_done(success, message)
        self._observe()
        if success and self.open_on_ready:
            self._open_workbench()

    def _open_workbench(self):
        """A missing viewer must not close the running control session."""
        try:
            self.session.open_workbench()
        except OSError as exc:
            self.activity_banner.set_message(f"观察窗未启动，手动闭环继续 · {exc}", LogLevel.WARN)

    def _reset_session(self):
        self._clear_tags()
        self.preview.tags.invalidate()
        self._task.reset_commands()
        self.waypoints.tag_search.setChecked(False)

    def _on_cleanup_done(self, report):
        self._reset_session()
        super()._on_cleanup_done(report)
        if report.success:
            if self.session.error:
                self.activity_banner.set_message(f"手动闭环失败 · {self.session.error}", LogLevel.ERROR)
            elif self.session.terminal:
                state = "已取消" if self.session.terminal == "cancelled" else "已完成"
                self.activity_banner.set_message(f"手动闭环{state} · 记录已结算 · {self.session.path}", LogLevel.INFO)
            self._observe()

    def _observe(self):
        """Coalesce editor updates. Loss of the observer cannot cancel or start a command."""
        session, panel = self.session, self.waypoints
        active = session.ready and not session.stopping
        if session.options["camera_rig"]:
            self.statusBar().showMessage(session.capture)
        self.view_button.setEnabled(active)
        self.sim_options.setEnabled(active)
        self.replay_button.setEnabled(
            bool(session.path and not session.worker and (session.path / "manifest.json").exists())
        )
        if active:
            row = panel.table.currentRow() if panel.table.selectedIndexes() else None
            profile = (
                panel.selected_strategy(),
                panel.selected_reference_generator(),
                panel.selected_tracking_controller(),
            )
            try:
                session.observe(panel.waypoints, row, profile, self._route_tags(), search=panel.tag_search.isChecked())
            except (OSError, ValueError) as exc:
                self.activity_banner.set_message(f"观察快照写入失败 · {exc}", LogLevel.WARN)


class ResearchTools:
    """Session-scoped research actions. No control or observation survives a source change."""

    def __init__(self, window, session):
        self.window, self.session = window, session
        self.revision = 0
        self.bound_tags = self.bound_route = None
        self.backend = session.options["video"]["backend"]
        self.observer_error = ""
        self.cloud = window.preview.layer_actions["cloud"]
        self.preview = {"scene": _LocalScene(session, self.cloud), "tags": _Tags(session)}

    def attach(self, menu):
        """Only the active session may install its actions or observe route edits."""
        w = self.window
        self.menu = menu.addMenu("科研操作")
        self.viewer = self.menu.addAction("打开只读工作台", self.open_workbench)
        self.cloud_label = self.cloud.text()
        self.cloud.setText("仿真真值点")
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
        if session.options.get("camera_rig"):
            self.capture.setText(session.capture or "等待采集状态")
        if not active:
            return
        row = panel.table.currentRow() if panel.table.selectedIndexes() else None
        profile = (panel.selected_strategy(), panel.selected_reference_generator(), panel.selected_tracking_controller())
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
    window.show()
    try:
        return app.exec()
    finally:
        window.finalize_process_exit()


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
            window.update_session(scene, pose, selected, status, t=view.get("time", 0))
        except (KeyError, OSError, ValueError) as exc:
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


def _manual_options(profile, *, native, imaging, rig, search, shared):
    """Use inspection imaging presets without taking the automatic inspection driver."""
    fields = experiment_fields(profile)
    if native:
        fields.update(native_planner=True, strategy="hover_on_obstacle", correction="off")
        return fields
    fields.update(tag_search=search, shared_camera=shared)
    if imaging != "opencv":
        if rig == "04":
            fields.update(inspection04_imaging(imaging))
        else:
            fields["camera_rig"] = rig
            video = fields.setdefault("video", {})
            video["backend"] = imaging
            if rig is None:
                video.update(rectify=True, residual_px=0)
    return fields


def choose_session(owner):
    """Preflight one frozen manual session before leaving an idle ground_station window."""
    from .camera import CAMERAS
    from .cameras.schema import AIRCRAFT_RIGS, load_rig

    def idle():
        snapshot = owner._ros.snapshot()
        return not (
            getattr(owner, "_inspection_window", None)
            or getattr(owner._environment, "simulation_only", False)
            or snapshot.armed
            or snapshot.control_authority
            or owner._environment_active
            or owner._workflow_busy
            or owner._communication_busy
            or owner._pending_commands
            or owner._ros.ready
            or owner._shutting_down
            or owner.auto_connect_checkbox.isChecked()
            or owner._upstream_sequence
        )

    if not idle():
        raise ValueError("请先停止已有会话、关闭实机自动连接")
    dialog = QDialog(owner)
    dialog.setWindowTitle("综合仿真 · ground_station 手动闭环")
    dialog.setMinimumWidth(540)
    layout = QFormLayout(dialog)
    scenes, profiles, backend = QComboBox(), QComboBox(), QComboBox()
    backend.addItem("视觉 · 直线 / 巡线 / 逐码校准", False)
    backend.addItem("原生规划 · 遇障悬停 / 自主避障 / 直线对照", True)
    layout.addRow("会话能力", backend)
    profiles.addItem("无注入偏差", "fuyang")
    profiles.addItem("横向 +0.20 m", "multi")
    scene_row = QHBoxLayout()
    scene_row.addWidget(scenes, 1)
    open_layout = QPushButton("导入布局…")
    scene_row.addWidget(open_layout)
    layout.addRow("场景", scene_row)
    imaging = QComboBox()
    imaging.addItem("快速 · OpenCV 简化成像", "opencv")
    imaging.addItem("快速 · EGL", "egl")
    imaging.addItem("高保真 · 本机 UE5 离屏", "ue")
    layout.addRow("科研成像", imaging)
    rig = QComboBox()
    rig.addItem("refresh · 单路下视")
    for key in AIRCRAFT_RIGS:
        rig.addItem(f"{key} · 下视与{'双侧' if key == '04' else '单侧'}", key)
    rig.setToolTip("多廊 UE 需要装配。标准 04 跟随成像后端，导入的装配保留原曝光。")
    rig_row = QHBoxLayout()
    rig_row.addWidget(rig, 1)
    open_rig = QPushButton("导入装配…")
    rig_row.addWidget(open_rig)
    layout.addRow("机型和镜头", rig_row)
    layout.addRow("定位误差", profiles)
    search = QCheckBox("启用寻码协议，发点时逐次选择")
    search.setChecked(True)
    shared = QCheckBox("使用共享下视采集")
    layout.addRow(search)
    layout.addRow(shared)
    observer = QCheckBox("就绪后打开只读工作台")
    observer.setChecked(True)
    layout.addRow(observer)
    layout.addRow(QLabel("启动后断开上位机，只运行本机隔离 SITL。视觉会话由图像驱动校准。\n"
                         "手动会话不交付巡检媒体。定时校准和样例媒体请用轻量仿真。"))
    hint = QLabel()
    hint.setTextFormat(Qt.TextFormat.PlainText)
    hint.setWordWrap(True)
    layout.addRow(hint)
    review = QPlainTextEdit(readOnly=True)
    review.hide()
    layout.addRow(review)
    buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
    confirm = buttons.button(QDialogButtonBox.StandardButton.Ok)
    confirm.setText("预检")
    buttons.rejected.connect(dialog.reject)
    layout.addRow(buttons)
    session = None

    def invalidate():
        nonlocal session
        if not review.isHidden():
            hint.setText("本轮参数已变更，请重新预检")
        session = None
        review.hide()
        confirm.setText("预检")

    def enable_rig():
        enabled = imaging.currentData() != "opencv"
        rig.setEnabled(enabled)
        open_rig.setEnabled(enabled)

    def select_sensor():
        key = scenes.currentData()
        if not key:
            return
        # L1 choices carry a path. The original named single-aisle examples stay separate.
        multi = Path(key).is_absolute()
        factory = multi or key == "factory" or key.startswith("strawberry_")
        imaging.model().item(imaging.findData("egl")).setEnabled(factory)
        imaging.model().item(imaging.findData("ue")).setEnabled(factory and key != "factory")
        previous = imaging.currentData()
        if not factory:
            imaging.setCurrentIndex(imaging.findData("opencv"))
        elif (multi and imaging.currentData() == "opencv") or (key == "factory" and imaging.currentData() == "ue"):
            imaging.setCurrentIndex(imaging.findData("egl"))
        if multi and not isinstance(rig.currentData(), dict):
            rig.setCurrentIndex(rig.findData("04"))
        shared.setChecked(multi)
        enable_rig()
        hint.setText("点云与原生规划 · 不支持校准和寻码，直线对照不避障" if backend.currentData()
                     else "odom 绝对航点 · 默认前方额外净空 0 m")
        if imaging.currentData() != previous:
            hint.setText(f"场景已切换，当前成像为「{imaging.currentText()}」，请核对后预检。")

    def import_layout():
        path, _ = QFileDialog.getOpenFileName(dialog, "导入巡检布局", str(LAYOUTS), "布局 (*.json *.yaml *.yml)")
        if not path:
            return
        invalidate()
        try:
            survey = load_layout(path)
            scene = load_scene(survey)
        except (OSError, ValueError, TypeError, KeyError, IndexError, yaml.YAMLError) as exc:
            hint.setText(f"保留当前场景，布局不可用 · {exc}")
            return
        source = str(Path(path).resolve())
        title = f"{survey['layout_id']} · r{survey['revision']} · {scene['layout_hash'][:8]}"
        index = scenes.findData(source)
        if index < 0:
            index = scenes.count()
            scenes.addItem(title, source)
        else:
            scenes.setItemText(index, title)
        scenes.setCurrentIndex(index)
        hint.setText(f"已导入 {len(scene['waypoints'])} 个航点 · 以预检冻结的修订为准")

    def import_rig():
        """Keep the selected portable assembly even if its source file changes later."""
        path, _ = QFileDialog.getOpenFileName(dialog, "导入摄像头装配", str(CAMERAS), "装配 (*.json)")
        if not path:
            return
        invalidate()
        try:
            snapshot = load_rig(path)
        except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
            hint.setText(f"保留当前装配，导入失败 · {exc}")
            return
        if isinstance(rig.itemData(rig.count()-1), dict):
            rig.removeItem(rig.count()-1)
        rig.addItem(f"{snapshot['rig_id']} · {snapshot['rig_hash'][:10]}", snapshot)
        rig.setCurrentIndex(rig.count()-1)
        hint.setText("已导入装配，切换成像后端时保留原曝光。请在预检中核对差异。")

    def capabilities():
        native = backend.currentData()
        scenes.clear()
        open_layout.setEnabled(not native)
        search.setEnabled(not native)
        shared.setEnabled(not native)
        if native:
            scenes.addItem("aisle", "aisle")
            return
        scenes.addItem("富阳 · 原十点简化场景", "fuyang")
        for name in ("standard", "tag13", "factory", "strawberry_jiande", "strawberry_fuyang"):
            scenes.addItem(name, name)
        for title, path in layout_choices():
            scenes.addItem(title, str(path))

    def preflight_or_start():
        """Changing an input invalidates approval. The observer owns no engineering input."""
        nonlocal session
        if session is not None:
            dialog.accept()
            return
        try:
            options = _manual_options(profiles.currentData(), native=backend.currentData(),
                                      imaging=imaging.currentData(), rig=rig.currentData(),
                                      search=search.isChecked(), shared=shared.isChecked())
            candidate = Session(ROOT / "visual_simulation/local/stations", scenes.currentData(), options)
            missing = resources(candidate.spec, manual=True)
            review.setPlainText(candidate.summary(missing))
            review.show()
            if missing:
                hint.setText("本轮缺少必要资源，请调整选项或补齐后重新预检")
                return
            session = candidate
            hint.setText("预检通过 · 实际提交时另行复核航线")
            confirm.setText("启动手动闭环")
        except (OSError, ValueError, TypeError, KeyError, IndexError, RuntimeError, yaml.YAMLError) as exc:
            hint.setText(f"预检失败 · {exc}")

    for selector in (scenes, profiles, backend, imaging, rig):
        selector.currentIndexChanged.connect(invalidate)
    search.toggled.connect(invalidate)
    shared.toggled.connect(invalidate)
    open_layout.clicked.connect(import_layout)
    open_rig.clicked.connect(import_rig)
    scenes.currentIndexChanged.connect(select_sensor)
    imaging.currentIndexChanged.connect(enable_rig)
    backend.currentIndexChanged.connect(capabilities)
    buttons.accepted.connect(preflight_or_start)
    capabilities()
    accepted = dialog.exec()
    watch_on_ready = observer.isChecked()
    dialog.deleteLater()
    if not accepted or session is None:
        return
    if not idle():
        raise ValueError("预检后地面站状态已改变，请先结束当前会话")
    owner._upstream.set_session_mode("offline")
    try:
        owner._dispose_tools()
        child = StationWindow(session, watch_on_ready)
    except Exception:
        owner._upstream.set_session_mode("normal")
        raise
    owner._auto_connect_timer.stop()
    owner._timer.stop()
    owner.setEnabled(False)
    owner.hide()
    child.owner = owner
    owner._inspection_window = child
    child.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
    child.show()
    child._initialize_simulation()
