"""原窗口的隔离仿真选择、编辑器草稿和会话切换。普通启动不加载仿真依赖。"""

from __future__ import annotations

import json
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from urllib.parse import urlsplit

from PySide6.QtCore import QSignalBlocker
from PySide6.QtGui import QKeySequence
from PySide6.QtWidgets import QApplication, QFileDialog, QLabel, QMenu, QPushButton

from ..config import MAX_WAYPOINT_COUNT, PROJECT_ROOT
from ..connection_workflow import StationSource
from ..event_log import LogLevel
from ..models import (
    MotionGuardMode,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ..waypoint_io import RouteTag, normalize_waypoint


@dataclass
class _Draft:
    """保留未完成的表格，不把实机缓存写入仿真偏好。"""

    points: tuple
    tags: dict
    altitude: float
    strategy: int
    generator: int
    tracker: int
    controls: tuple[int, int, int]
    path_follow: bool = False  # 旧草稿只有轨迹跟踪参数。
    motion_guard: int = MotionGuardMode.MONITOR.value  # 旧草稿保持仅监测。

    @classmethod
    def current(cls, window):
        panel, ops = window.waypoints, window.operations
        return cls(
            panel.waypoints, dict(panel.table.tags), ops.takeoff_altitude(),
            panel.strategy_combo.currentIndex(), panel.reference_combo.currentIndex(),
            panel.tracking_combo.currentIndex(),
            (ops.coordinate_mode_combo.currentIndex(), ops.left_sensitivity_combo.currentIndex(),
             ops.right_sensitivity_combo.currentIndex()),
            panel.selected_reference_generator() == WaypointReferenceGenerator.PATH_FOLLOW,
            int(panel.selected_motion_guard()),
        )

    @classmethod
    def simulation(cls, session, saved):
        """场地切换不沿用别处的航线。草稿只能修改编辑器，不能启用会话未声明的能力。"""
        cfg = session.options
        if saved is None:
            points = session.initial_points()
            generator = WaypointReferenceGenerator[cfg["generator"].upper()]
            strategy = session.strategies[cfg["strategy"]]
            guard = MotionGuardMode.MONITOR if strategy.requires_avoidance else MotionGuardMode[
                cfg.get("motion_guard", "monitor").upper()
            ]
            path = generator == WaypointReferenceGenerator.PATH_FOLLOW
            if path:
                # 跟踪模式独立于下方四项轨迹生成设置，协议值 5 不是下拉框行号。
                generator = WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE
            return cls(
                points, {}, points[0].z if points else 1.2, strategy.value,
                generator.value, WaypointTrackingController[cfg["tracker"].upper()].value, (0, 0, 0), path,
                guard.value,
            )
        draft = cls(**saved)
        if not isinstance(draft.points, (list, tuple)) or len(draft.points) > MAX_WAYPOINT_COUNT:
            raise ValueError("航点列表无效")
        draft.points = tuple(normalize_waypoint(point) for point in draft.points)
        draft.tags = {int(key): RouteTag(*values) for key, values in draft.tags.items()}
        if (draft.strategy not in tuple(WaypointFlightStrategy)
                or draft.generator not in range(4) or draft.tracker not in range(2)
                or type(draft.path_follow) is not bool
                or type(draft.motion_guard) is not int or draft.motion_guard not in tuple(MotionGuardMode)
                or (WaypointFlightStrategy(draft.strategy).requires_avoidance
                    and (draft.path_follow or draft.motion_guard != MotionGuardMode.MONITOR))
                or not 0.1 <= draft.altitude <= 50 or len(draft.controls) != 3):
            raise ValueError("飞行设置与本轮能力不符")
        return draft

    def apply(self, window, name):
        panel, ops = window.waypoints, window.operations
        ops.takeoff_altitude_input.setValue(self.altitude)
        for combo, value in zip(
            (ops.coordinate_mode_combo, ops.left_sensitivity_combo, ops.right_sensitivity_combo,
             panel.strategy_combo, panel.reference_combo, panel.tracking_combo),
            (*self.controls, self.strategy, self.generator, self.tracker), strict=True,
        ):
            if type(value) is int and 0 <= value < combo.count():
                combo.setCurrentIndex(value)
        panel.mode_combo.setCurrentIndex(
            panel.mode_combo.findData(WaypointReferenceGenerator.PATH_FOLLOW) if self.path_follow else 0
        )
        panel.motion_guard_combo.setCurrentIndex(
            panel.motion_guard_combo.findData(MotionGuardMode(self.motion_guard))
        )
        window.workspace.clear_business()
        panel.replace_waypoints(self.points, name, tags=self.tags)
        window.preview.canvas.fit_new_route()


class IsolatedSimulation:
    """在原飞行页切换隔离执行器。任务编排及所有飞行意图仍走原窗口。"""

    def __init__(self, window, root: Path, preferences: Path, only: bool, initial=None):
        self.window, self.root, self.preferences = window, root, preferences
        self.only = self.auto_paused = only
        self.selecting = False
        self.pending = self.session = self.last_record = None
        self.options = {}
        self._drafts = {}
        self.initial = initial
        self.research = None
        self._loaded = False

    @property
    def active(self):
        return self.session is not None

    @property
    def restricted(self):
        return self.only or self.active or self.pending is not None

    @property
    def blocks_commands(self):
        return self.pending is not None or (
            self.restricted and (not self.active or not self.options.get("business"))
        )

    @property
    def label(self):
        names = {"fuyang": "富阳", "standard": "标准", "tag13": "13 米", "aisle": "规划通道",
                 "cylinder": "圆柱演示"}
        site = names.get(self.options["scene"], self.session.scene["name"])
        if layout := self.session.scene.get("world", {}).get("layout"):
            farm = {"fuyang": "富阳", "jiande": "建德"}.get(layout["farm"], layout["farm"])
            site = f"{farm} r{layout['revision']} · {len(layout['aisles'])} 廊"
        return f"隔离 · {site}"

    def install(self, context):
        """将回放和实机切换操作放在顶栏菜单，复用已有的会话按钮槽。"""
        w = self.window
        self._title = w.windowTitle()
        self.launch = context.addAction("切换至隔离仿真…", self.choose)
        self.launch.setVisible(False)
        self.replay = context.addAction("回放上次隔离仿真", lambda: self.replay_record())
        self.replay.setEnabled(False)
        self.open_record = context.addAction("打开隔离仿真记录…", self._open_record)
        self.info = QPushButton("仿真详情")
        self.info.setProperty("compact", True)
        self.info.setFixedHeight(w.operations.hardware_slot.height())
        menu = QMenu(self.info)
        self.detail_lines = [menu.addAction("") for _ in range(4)]
        for action in self.detail_lines:
            action.setEnabled(False)
        menu.addSeparator()
        menu.addAction(self.replay)
        menu.addAction(self.open_record)
        self.info.setMenu(menu)
        self.badge = QLabel()
        self.badge.setObjectName("simulationMode")
        self.badge.setContentsMargins(4, 0, 4, 0)
        self.badge.hide()
        w.nav_left.layout().addWidget(self.badge)
        w.operations.hardware_slot.addWidget(self.info)
        if self.only:
            w.operations.simulation_button.setText("隔离仿真")

    def _warn(self, message):
        self.window._events.warn("simulation", message)
        self.window.activity_banner.set_message(message, LogLevel.WARN)

    def _load(self):
        if self._loaded:
            return
        self._loaded = True
        try:
            data = json.loads(self.preferences.read_text(encoding="utf-8"))
            if not isinstance(data["options"], dict) or not isinstance(data["drafts"], dict):
                raise TypeError("设置不是有效的字典")
            self.options, self._drafts = data["options"], data["drafts"]
        except FileNotFoundError:
            return
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self._warn(f"隔离仿真偏好读取失败，请重新选择 · {exc}")

    def save(self):
        """业务航线的编号归属本轮 02，不能另存为下一轮手动草稿。"""
        if not self.active or self.options.get("cli"):
            return
        w = self.window
        if w._upstream_route is None and not w._upstream_route_error:
            scene = self._draft_key
            draft = _Draft.current(w)
            # 无图场次只能选直线，不能借此覆盖同一场地下次视觉飞行的选择。
            previous = self._drafts.get(scene)
            if (isinstance(previous, dict) and previous.get("strategy") == WaypointFlightStrategy.LINE_FOLLOW
                    and WaypointFlightStrategy.LINE_FOLLOW not in self.session.strategies.values()):
                draft.strategy = WaypointFlightStrategy.LINE_FOLLOW.value
            self._drafts[scene] = asdict(draft)
        try:
            data = json.dumps({"options": self.options, "drafts": self._drafts}, allow_nan=False)
            self.preferences.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.preferences.with_suffix(".json.tmp")
            temporary.write_text(data + "\n", encoding="utf-8")
            temporary.replace(self.preferences)
        except (OSError, ValueError) as exc:
            self._warn(f"仿真偏好仅本次有效 · {exc}")

    def can_switch(self):
        w = self.window
        if self.active or self.pending or w._shutting_down:
            return False
        reason = w._workflow.switch_error(
            w._ros.snapshot(),
            pending=bool(w._pending_commands or w._waypoint_running or w._upstream_sequence
                         or w._navigation_restart.target or w._backend_switch_target
                         or w._cleanup_thread or getattr(w._environment, "busy", False)),
            confirming=bool(w._takeoff_confirming or w._waypoint_confirmation or w._upstream_countdown
                            or QApplication.activeModalWidget()),
        )
        if reason:
            self._warn(reason)
        return not reason

    def _needs_cleanup(self):
        w = self.window
        return (w._environment_active or w._ros.ready or w._ros.domain_id is not None
                or w._workflow.source.cleanup_required)

    def _confirm_switch(self, business, station):
        """区分将释放的飞行连接与巡检沿用的上位机，不展示 URL 凭据或令牌。"""
        lines = []
        if self._needs_cleanup():
            lines.append("将释放当前飞行连接，暂停实机自动连接并关闭设备工具页。")
        if station.connected:
            if business:
                address = urlsplit(station.url)
                host = address.netloc.rsplit("@", 1)[-1]
                lines.append(f"将继续使用已连接的上位机 {address.scheme}://{host}（{station.client_no}），"
                             "接收仿真命令并发送仿真状态。请确认测试站点。")
            else:
                lines.append("离线手动模式将断开当前上位机。")
        return not lines or self.window._confirm_action("切换至隔离仿真", "\n".join(lines))

    def choose(self):
        """只读预检与实际切换分离。确认过程中掉线、起飞或换会话均使本次选择失效。"""
        if self.selecting or not self.can_switch():
            return
        self.selecting = True
        w = self.window
        operation = w._workflow.operation
        try:
            if self.initial is None:
                from visual_simulation.station_settings import select_session

                self._load()
                choice = select_session(w, self.root, self.options)
            else:
                # CLI 已预检。文件实验不读写桌面草稿，初次启动后可手工重选。
                session, watch = self.initial
                self.initial = None
                choice = session, {
                    "scene": session.scene["name"], "cli": True, "watch": watch, "business": False, "media_source": "off",
                }
            if not choice or operation is not w._workflow.operation or not self.can_switch():
                return
            station = w._upstream.snapshot()
            if not self._confirm_switch(choice[1]["business"], station):
                return
            if operation is not w._workflow.operation or not self.can_switch():
                return
            if not station.same_connection(w._upstream.snapshot()):
                self._warn("确认期间上位机连接已变化，请重新选择仿真")
                return
            self._switch(*choice, station)
        except Exception as exc:  # noqa: BLE001 - 仿真是可选模块，故障不得影响实机入口。
            self._warn(f"无法启动隔离仿真 · {exc}")
        finally:
            self.selecting = False

    def _switch(self, session, options, station):
        """准备所有本地对象后，先关闭旧入口和订阅，再异步清理旧控制端。"""
        from visual_simulation.sitl.parameters import HOME
        from visual_simulation.station import ResearchTools

        w = self.window
        # 自定义布局修订和原生规划不沿用同名普通场地的编辑状态。
        self._draft_key = options["scene"]
        if layout_hash := session.scene.get("layout_hash"):
            self._draft_key += f"@{layout_hash}"
        if session.options["native_planner"]:
            self._draft_key += "@native"
        try:
            draft = _Draft.simulation(session, None if options.get("cli") else self._drafts.get(self._draft_key))
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError) as exc:
            self._warn(f"仿真草稿不可用，载入场地航线 · {exc}")
            draft = _Draft.simulation(session, None)
        if draft.strategy not in session.strategies.values():
            strategy = session.strategies[session.options["strategy"]]
            self._warn(f"本轮不支持原草稿策略，已保留航线和标记，本次选择{strategy.label}")
            draft.strategy = strategy.value
        research = ResearchTools(w, session)
        self._original = _Draft.current(w)
        self._origin = w.operations.origin()
        self._precision = w.operations.takeoff_altitude_input.decimals()
        self._tooltips = {item: item.toolTip() for item in (
            w.waypoints.tag_search, w.waypoints.backend_combo, w.operations.origin_summary,
        )}
        self._detached = {k for k, action in w._detached_actions.items() if action.isChecked()}
        # 旧上位机面板关闭时会保存输入，须在切换偏好文件前完成。
        w._dispose_tools()
        mode = options["media_source"] if options["business"] else "offline"
        w._upstream.set_session_mode(mode, expected_station=station)
        self.pending = session, options, draft, research, HOME[:3]
        self.auto_paused = True
        w._auto_connect_timer.stop()
        if self._needs_cleanup():
            w._clean_source("正在清理原连接，随后启动隔离仿真…")
        else:
            w._finish_task_session("即将切换到隔离仿真", "旧会话已结束")
            self.after_cleanup()

    def after_cleanup(self, report=None):
        """清理失败保持空闲，不启动第二套飞控。"""
        w = self.window
        session, options, draft, research, origin = self.pending
        self.pending = None
        if report is not None and not report.success:
            self._resume()
            return False
        try:
            w._workflow.bind_source(StationSource(session, session), w.preview.bind_source, **research.preview)
            self.session, self.options, self.research = session, options, research
            research.attach(self.info.menu())
            w.upstream_panel_button.setEnabled(not self.blocks_commands)
            if not self.blocks_commands:
                # 窗口菜单栏的角落按钮在部分桌面无法通过辅助功能访问。
                w.flight_panel_button.setShortcut(QKeySequence("Alt+1"))
                w.upstream_panel_button.setShortcut(QKeySequence("Alt+2"))
            w._page_buttons["flight"].actions()[0].setChecked(True)
            w._show_flight()
            w.operations.takeoff_altitude_input.setDecimals(2)
            with QSignalBlocker(w.operations):
                w.operations.set_origin(origin)
            w.operations.origin_summary.setText(
                f"SITL Home · 纬度 {origin[0]:.7f}  经度 {origin[1]:.7f}  高度 {origin[2]:.1f} m"
            )
            w.operations.origin_summary.setToolTip("仿真 Home 由本轮 SITL 参数固定")
            self._strategies(session.strategies.values())
            draft.apply(w, session.scene["name"])
            self.update_details()
            self.save()
            w._events.info("operator", "操作者请求启动隔离仿真")
            w._begin_environment_workflow("simulation", "正在启动隔离仿真环境…")
            if not session.initialize_simulation(w._post(w._on_environment_status), w._post(w._on_environment_done)):
                w._workflow.setup_declined()
                self.leave("仿真初始化未能排队")
                w._refresh()
        except Exception as exc:  # noqa: BLE001 - 旧环境已断开，失败后仅恢复空闲界面。
            self._warn(f"隔离仿真启动失败 · {exc}")
            if self.active:
                w._clean_source("初始化异常，正在清理本轮隔离仿真…")
            else:
                self._resume()
                w._refresh()
        return True

    def _strategies(self, supported=None):
        panel = self.window.waypoints
        for i in range(panel.strategy_combo.count()):
            enabled = supported is None or panel.strategy_combo.itemData(i) in supported
            item = panel.strategy_combo.model().item(i)
            item.setEnabled(enabled)
            item.setToolTip("" if enabled else "本轮未启用对应的视觉或规划能力")

    def update_details(self):
        """窄窗顶栏仅显示业务模式，完整配置始终保留在仿真详情中。"""
        session = self.session
        mode = {"multi": "视觉多码", "timed": "定时 5 秒", "off": "校准关闭"}[session.calibration_mode]
        cfg = session.options
        backend = cfg["video"]["backend"]
        camera = backend != "none"
        sensor = {"none": "无图", "opencv": "下视 OpenCV", "egl": "下视 EGL", "ue": "UE5 成像"}[backend]
        if rig := cfg.get("camera_rig"):
            sensor += " · " + rig["aircraft_id"]
        if cfg["shared_camera"]:
            sensor += " · 共享下视" + ("并录制" if cfg["shared_recording"] else "")
        media = "离线手动" if self.blocks_commands else (
            "上位机 · 样例媒体" if self.options["media_source"] == "sample" else "上位机 · 媒体关闭"
        )
        title = f"{self.label} · {sensor} · {mode} · {media}"
        self.window.setWindowTitle(f"{self._title} · {title}")
        self.detail_lines[0].setText(title)
        self.detail_lines[1].setText("仅私有回环 · 域 231 · Odin 外部定位")
        self.detail_lines[2].setText("飞行策略 · " + " / ".join(s.label for s in session.strategies.values()))
        layout = session.scene.get("world", {}).get("layout")
        self.detail_lines[3].setVisible(bool(layout))
        if layout:
            self.detail_lines[3].setText(f"{layout['layout_id']} · 布局摘要 {session.scene['layout_hash']}")
        channel = "离线" if self.blocks_commands else "上位机"
        compact = self.window.station_identity.title.isHidden()
        short_sensor = "下视" if camera else "无图"
        self.badge.setText(channel if compact else f"{short_sensor} · {mode} · {channel}")
        self.badge.setToolTip(title)
        self.window.auto_connect_checkbox.hide()
        self.window.login_autostart_checkbox.hide()
        self.badge.show()
        self.info.setToolTip(title)

    def _resume(self):
        """无论清理是否成功，离开切换状态都要恢复原窗口入口。"""
        w = self.window
        for key, button in w._page_buttons.items():
            button.setEnabled(self.page_available(key))
        w.auto_connect_checkbox.setEnabled(not self.only)
        w.login_autostart_checkbox.setEnabled(not self.only)
        w._upstream.set_session_mode("offline" if self.only else "normal")
        if not self.only:
            w._auto_connect_timer.start()
            if w.auto_connect_checkbox.isChecked():
                w.auto_connect_checkbox.setToolTip("实机自动连接已暂停。重新勾选后恢复。")

    def record_outcome(self):
        """飞行证据与归档状态各自显示，均不推断上位机交付结果。"""
        session = self.session
        if not session.path:
            return
        landed = {True: "已落地", False: "未落地", None: "落地未确认"}[session.landed]
        archive = session.archive_status or "未确认"
        detail = f"仿真结束 · {session.terminal or '状态未知'} · {landed} · 归档 {archive} · {session.path}"
        self.window._events.info("simulation", detail)
        if (session.path / "manifest.json").is_file():
            self.last_record = session.path
            self.replay.setEnabled(True)
            self.replay.setToolTip(detail)

    def leave(self, error=""):
        """保留回放路径和仿真草稿，切回空闲的原客户端并保持自动连接暂停。"""
        w = self.window
        self.save()
        self.record_outcome()
        w._dispose_tools()
        self.research.detach()
        w.flight_panel_button.setShortcut(QKeySequence())
        w.upstream_panel_button.setShortcut(QKeySequence())
        self.research = None
        w._workflow.bind_source(w._primary, w.preview.bind_source)
        # 恢复策略会同步触发刷新。第一帧就要按已绑定的原客户端消费回执。
        self.session = None
        if self.options.get("cli"):
            self.options = {}
        w.setWindowTitle(self._title)
        self._strategies()
        w.operations.takeoff_altitude_input.setDecimals(self._precision)
        with QSignalBlocker(w.operations):
            w.operations.set_origin(self._origin)
        self._original.apply(w, "原窗口草稿")
        for item, hint in self._tooltips.items():
            item.setToolTip(hint)
        for key, button in w._page_buttons.items():
            button.actions()[int(key in self._detached)].setChecked(True)
        self.badge.hide()
        w.auto_connect_checkbox.show()
        w.login_autostart_checkbox.show()
        self._resume()
        if "flight" in self._detached:
            w._show_flight()
        if error:
            self._warn(error)

    def page_available(self, key):
        """工具的直接调用和菜单使用同一准入条件。"""
        return not self.restricted or key == "flight" or (key == "upstream" and not self.blocks_commands)

    def refresh(self):
        """在常规可用性计算后约束硬件专属入口，保留终止、悬停和降落操作。"""
        if not hasattr(self, "launch"):
            return
        w = self.window
        # 已连接实机时“启动仿真”禁用，保留受同一检查约束的切换入口。
        self.launch.setVisible(w._environment_active and not self.restricted)
        self.launch.setEnabled(not (self.active or self.pending or self.selecting
                                    or w._workflow.state.locked or w._shutting_down))
        if not self.restricted:
            return
        ops = w.operations
        w.auto_connect_checkbox.setEnabled(False)
        w.login_autostart_checkbox.setEnabled(False)
        ops.hardware_button.setEnabled(False)
        ops.communication_test_button.setEnabled(False)
        ops.origin_settings_button.setEnabled(False)
        for key, button in w._page_buttons.items():
            if not self.page_available(key):
                button.setEnabled(False)
                button.set_status("unknown", "隔离仿真未启用该服务，禁止连接现场设备")
        if self.active:
            ops.hardware_slot.setCurrentWidget(self.info)
            panel = w.waypoints
            self.research.refresh()
            panel.backend_combo.setEnabled(False)
            panel.backend_combo.setToolTip("原生 CPU 规划器，本轮不切换后端" if self.session.options["native_planner"]
                                           else "本轮未启用规划器或 FPGA")

    def _open_record(self):
        folder = QFileDialog.getExistingDirectory(self.window, "选择含 manifest.json 的记录", str(self.root))
        if folder:
            self.replay_record(Path(folder))

    def replay_record(self, folder=None):
        """独立进程只读取已结算记录，不继承控制套接字。"""
        path = folder or self.last_record
        if not path or not (path / "manifest.json").is_file():
            self._warn("所选目录没有仿真记录")
            return
        if self.active and self.session.path and path.resolve() == self.session.path.resolve():
            self._warn("本轮仍在写入，请终止会话并等待归档后再回放")
            return
        try:
            subprocess.Popen(
                [sys.executable, "-m", "visual_simulation", "workbench", "--record", str(path)],
                cwd=PROJECT_ROOT, stdin=subprocess.DEVNULL,
            )
        except OSError as exc:
            self._warn(f"启动回放失败 · {exc}")
