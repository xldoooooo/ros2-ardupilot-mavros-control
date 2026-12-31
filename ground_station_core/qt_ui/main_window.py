"""PySide6 地面站主窗口：组合面板、桥接线程事件并执行安全交互。"""

from __future__ import annotations

import os
import threading
import time
from collections.abc import Iterator
from dataclasses import dataclass, replace
from pathlib import Path

from PySide6.QtCore import QEvent, QObject, Qt, QTimer, Signal
from PySide6.QtGui import (
    QAction,
    QActionGroup,
    QCloseEvent,
    QIcon,
    QKeySequence,
    QMouseEvent,
    QResizeEvent,
    QShortcut,
)
from PySide6.QtWidgets import (
    QAbstractButton,
    QAbstractItemView,
    QAbstractSpinBox,
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMenu,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSplitter,
    QStackedWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from ..command_results import reconcile_gap
from ..config import (
    AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS,
    HARDWARE_DOMAIN_ID,
    INTERFACE_VERSION,
    MAX_WAYPOINT_COUNT,
    PROJECT_ROOT,
)
from ..connection_workflow import AutomaticAction, ConnectionWorkflow, SetupEffect, StationSource
from ..environment import EnvironmentInitializer
from ..event_log import EventLog, LogLevel
from ..models import (
    AvoidanceBackendSnapshot,
    FlightMode,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ..navigation_restart import NavigationRestart
from ..process_manager import CleanupReport
from ..ros_controller import GroundStationRosController
from ..startup import (
    APP_NAME,
    ICON_PATH,
    PREFERENCES_PATH,
    load_preferences,
    login_autostart_enabled,
    save_preferences,
    set_login_autostart,
)
from ..upstream import (
    UpstreamAction,
    UpstreamCommand,
    UpstreamCommunicationService,
)
from ..upstream import admission
from ..upstream.inspection import Failure, operator_feedback, rejected_without_mission
from ..upstream.models import CommandOrigin, RejectedRoute
from ..upstream.route_adapter import AdaptedRoute, adapt_route
from ..upstream.sequence import (
    Abort, Action, Complete, ExecutionPlan, FlightSequence, HangarCheck, Landed, LandingRequest, LinkLanding,
    Notice, RouteInvalidated, RouteStaged, SequenceEnded, StationTask, Submission, TaskSignal, WaypointRequest,
    UnresolvedCommand, WaypointsStopped,
)
from ..waypoint_confirmation import ManualConfirmation, WaypointSession
from ..waypoint_io import (
    Route,
    WaypointExportCancelled,
    WaypointExportError,
    WaypointImportError,
    default_waypoint_export_path,
    load_route_file,
    save_waypoint_file,
    waypoint_export_dialog_filter,
    waypoint_file_dialog_filter,
)
from ..waypoint_preflight import inspection_error, waypoint_errors
from ..waypoint_submission import SubmissionSettings, prepare_inspection, prepare_waypoints
from .cached_shadow import CachedShadowEffect
from .flight_checks import FlightCheckPanel
from .log_panel import LogPanel
from .module_status import (
    ModuleButton,
    StationIdentity,
    avoidance_status,
    calibration_status,
    connection_status,
    video_status,
)
from .operations_panel import OperationsPanel
from .raw_frame_panel import RawFramePanel, UpstreamActivity
from .route_workspace import RouteWorkspace
from .navigation_restart import make_restart_onboard_button, restart_prompt
from .simulation_session import IsolatedSimulation
from .state import UiAvailability, derive_availability, takeoff_voltage_reason
from .upstream_panel import UpstreamCommunicationPanel
from .waypoint_preflight import warn_waypoint_errors
from .tag_search import SEARCH_PHASES, SEARCH_WARNING, search_tone
from .waypoint_panel import WaypointPanel
from .widgets import (
    ActivityBanner,
    NavigationModeSwitch,
    ShadowMessageBox,
    StatusBadge,
    repolish,
    set_text_if_changed,
    set_tooltip_if_changed,
)


class _ThreadBridge(QObject):
    """把 Python/ROS 工作线程的纯数据安全投递回 Qt 主线程。"""

    environment_event = Signal(object, object, tuple)
    backend_stopped = Signal(object)
    shutdown_done = Signal(object)
    upstream_command = Signal(object)


@dataclass(eq=False)
class _WaypointPrompt:
    """仅界面层保留原客户端引用和当前弹窗，嵌套确认按本对象身份区分。"""

    client: GroundStationRosController
    intent: ManualConfirmation
    dialog: QMessageBox | None = None


class GroundStationWindow(QMainWindow):
    """地面站主窗口入口；持续飞控仍完全位于机载 C++ 服务。"""

    _REFRESH_INTERVAL_MS = 100
    _SHADOW_MARGIN = 14
    # 上位机操作保留取消机会，超时后自动执行。
    _UPSTREAM_COUNTDOWN_SECONDS = 3
    # 自动连接仅低频重试；每次完整工作流自身已有逐步超时和状态日志。
    _AUTO_CONNECT_INTERVAL_MS = 5000

    def __init__(
        self,
        *,
        event_log: EventLog | None = None,
        ros_controller: GroundStationRosController | None = None,
        environment: EnvironmentInitializer | None = None,
        upstream_service: UpstreamCommunicationService | None = None,
        auto_start: bool = False,
        isolated_start: bool = False,
        initial_simulation: tuple | None = None,
        simulation_root: Path | None = None,
        startup_preferences_path: Path = PREFERENCES_PATH,
        parent: QWidget | None = None,
    ) -> None:
        """创建后端依赖、模块化面板、线程桥和周期状态刷新。"""
        super().__init__(parent)
        inferred_log = getattr(ros_controller, "event_log", None)
        self._events = event_log or inferred_log or EventLog(
            log_path=PROJECT_ROOT / "log" / "ground_station.log"
        )
        client = ros_controller or GroundStationRosController(event_log=self._events)
        self._primary = StationSource(client, environment or EnvironmentInitializer(client, event_log=self._events))
        # 旧 03 可能在切换完成后才投递。仅记已结算航线的会话号，不保留客户端和执行副本。
        self._settled_route_sessions: set[str] = set()
        self._workflow = ConnectionWorkflow(
            clock=lambda: time.monotonic(), retry_interval=self._AUTO_CONNECT_INTERVAL_MS / 1000,
            source=self._primary,
        )
        isolated_start = isolated_start or initial_simulation is not None
        self._simulation = IsolatedSimulation(
            self, simulation_root or PROJECT_ROOT / "visual_simulation/local/station",
            startup_preferences_path.with_name("isolated-simulation.json"), isolated_start, initial_simulation,
        )
        self._bridge = _ThreadBridge(self)
        self._upstream = upstream_service or UpstreamCommunicationService(
            event_log=self._events,
            on_command=self._bridge.upstream_command.emit,
        )
        if isolated_start:
            self._upstream.set_session_mode("offline")
        self._upstream_panel: UpstreamCommunicationPanel | None = None
        self._startup_preferences_path = startup_preferences_path
        try:
            self._startup_preferences = load_preferences(startup_preferences_path)
        except (OSError, ValueError, TypeError) as exc:
            self._startup_preferences = {}
            self._events.warn("startup", f"读取启动偏好失败，使用手动连接：{exc}")
        self._navigation_restart = NavigationRestart()
        self._last_navigation_notice: object = None
        self._backend_switch_target: str | None = None
        self._backend_switch_started = 0.0
        self._waypoint_confirmation: _WaypointPrompt | None = None
        # 实机提醒和确认都会进入嵌套事件循环，此时还没有可互锁的起飞票。
        self._takeoff_confirming = False
        self._upstream_setting_route = False
        self._upstream_countdown: ShadowMessageBox | None = None
        self._hardware_low_power_notice_latched = False
        self._low_voltage_takeoff_blocked = False
        self._hardware_abnormal_notice_latched = False
        self._last_ros_error = ""
        self._connection_note = ""
        self._cleanup_thread: threading.Thread | None = None
        self._shutdown_thread: threading.Thread | None = None
        self._shutdown_cleanup_lock = threading.Lock()
        self._shutdown_report: CleanupReport | None = None
        self._shutdown_settled = False
        self._upstream_stopped = False
        self._shutting_down = False
        self._allow_close = False
        # 仅缓存显示层应用签名；ROS 快照和安全状态仍保持 10 Hz 读取。
        self._last_availability_render_key: object | None = None
        self._availability = derive_availability(
            VehicleSnapshot(),
            ros_ready=False,
            busy=False,
            closing=False,
            environment_active=False,
            connection_mode="none",
            pending_mode="none",
            waypoint_count=0,
            waypoint_running=False,
        )

        self.setWindowTitle(APP_NAME)
        self.setWindowIcon(QIcon(str(ICON_PATH)))
        self.setObjectName("groundStationWindow")
        self._configure_window_chrome()
        self.resize(1600, 1020)
        self.setMinimumSize(820, 440)
        self._build_ui()
        if "origin" in self._startup_preferences:
            self.operations.set_origin(self._startup_preferences["origin"])
        self._build_menu_bar()
        self.operations.layout_button.setChecked(self._startup_preferences.get("virtual_sticks") is True)
        self.operations.layout_button.toggled.connect(self._save_startup_preferences)
        self._connect_signals()
        self._setup_shortcuts()
        self._module_buttons = (
            self.upstream_panel_button, self.camera_panel_button, self.file_manager_button,
            self.correction_panel_button, self.waypoints.parameters_button, self.preflight.button,
        )
        self._indicator_timer = QTimer(self)
        self._indicator_timer.timeout.connect(self._animate_indicators)
        self._indicator_timer.setInterval(40)  # 25 帧/秒，仅重绘有动效的控件。

        # 插件启动失败不得影响 ROS、仿真或原有本地操作入口。
        try:
            if not isolated_start:
                self._upstream.start()
        except Exception as exc:
            self._events.warn("upstream", f"上位机通讯模块启动失败：{exc}")

        self._timer = QTimer(self)
        self._timer.setInterval(self._REFRESH_INTERVAL_MS)
        self._timer.timeout.connect(self._refresh)
        self._timer.start()
        self._auto_connect_timer = QTimer(self)
        self._auto_connect_timer.setInterval(self._AUTO_CONNECT_INTERVAL_MS)
        self._auto_connect_timer.timeout.connect(self._auto_connect_hardware)
        if not isolated_start:
            self._auto_connect_timer.start()
        self._events.info("ui", "Qt 地面站界面已创建")
        self._events.info(
            "startup",
            f"source_id={getattr(self._ros, 'source_id', '--')}；接口={INTERFACE_VERSION}；"
            f"实机domain={HARDWARE_DOMAIN_ID}；当前domain={getattr(self._ros, 'domain_id', None)}；"
            f"桌面自启={self.login_autostart_checkbox.isChecked()}；"
            f"自动连接飞机={self.auto_connect_checkbox.isChecked()}；原点={self.operations.origin()}",
        )
        self._refresh()
        if self._detached_actions["flight"].isChecked():
            QTimer.singleShot(0, self, self._show_flight)
        # 默认保持手动连接；启用自动连接后复用正式实机工作流。
        if isolated_start:
            QTimer.singleShot(0, self, self._simulation.choose)
        elif auto_start:
            QTimer.singleShot(0, self._start_ros)
        if not isolated_start:
            QTimer.singleShot(0, self, self._auto_connect_hardware)

    # 手动仿真入口与导航面板继续按原名称读取会话；既有离屏替身只需绑定模式和有效性。
    @property
    def _ros(self):
        return self._workflow.source.client

    @property
    def _environment(self):
        return self._workflow.source.environment

    @property
    def _task(self) -> StationTask:
        return self._workflow.source.task

    @property
    def _environment_active(self) -> bool:
        return self._workflow.state.active

    @_environment_active.setter
    def _environment_active(self, active: bool) -> None:
        self._workflow.bind_session(active=active, mode=self._connection_mode)

    @property
    def _connection_mode(self) -> str:
        return self._workflow.state.mode

    @_connection_mode.setter
    def _connection_mode(self, mode: str) -> None:
        self._workflow.bind_session(active=self._environment_active, mode=mode)

    @property
    def _workflow_busy(self) -> bool:
        return self._workflow.state.busy

    @property
    def _communication_busy(self) -> bool:
        return self._workflow.state.communication_busy

    @property
    def _hardware_maintenance_active(self) -> bool:
        return self._workflow.state.maintenance

    @property
    def _auto_reconnect_required(self) -> bool:
        return self._workflow.state.recovery_required

    @property
    def _communication_cancel_pending(self) -> bool:
        return self._workflow.state.cancel_pending

    @property
    def _upstream_sequence(self) -> FlightSequence | None:
        return self._task.sequence

    @property
    def _upstream_route(self) -> AdaptedRoute | None:
        return self._task.inspection.route

    @property
    def _upstream_route_error(self) -> str:
        return self._task.inspection.route_error

    @property
    def _pending_commands(self) -> frozenset[str]:
        """待办仅供按钮、导航和手动会话入口读取。"""
        return self._task.commands.pending

    @property
    def _waypoint_running(self) -> bool:
        return self._task.commands.waypoint_running

    @property
    def _active_waypoint_ticket(self) -> int | None:
        return self._task.commands.waypoint_ticket

    @property
    def _last_result_sequence(self) -> int:
        return self._task.commands.last_result_sequence

    @property
    def event_log(self) -> EventLog:
        """返回当前窗口的共享结构化日志总线。"""
        return self._events

    def _configure_window_chrome(self) -> None:
        """创建覆盖菜单、内容和状态栏的完整自绘外框与阴影。"""
        self.setWindowFlag(Qt.WindowType.FramelessWindowHint, True)
        self.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground, True)
        self.setMouseTracking(True)
        content_margin = self._SHADOW_MARGIN + 1
        self.setContentsMargins(*([content_margin] * 4))

        self.outer_window_frame = QFrame(self)
        self.outer_window_frame.setObjectName("outerWindowFrame")
        self.outer_window_frame.setAttribute(
            Qt.WidgetAttribute.WA_TransparentForMouseEvents, True
        )
        self.outer_window_frame.setProperty("windowMaximized", False)
        self._window_shadow = CachedShadowEffect(self.outer_window_frame)
        self.outer_window_frame.setGraphicsEffect(self._window_shadow)
        self.outer_window_frame.lower()

    def _sync_window_chrome(self) -> None:
        """按普通或最大化状态同步留边、圆角、阴影和控制按钮。"""
        maximized = self.isMaximized() or self.isFullScreen()
        frame_margin = 0 if maximized else self._SHADOW_MARGIN
        content_margin = frame_margin + 1
        expected_margins = (content_margin,) * 4
        current = self.contentsMargins()
        if (current.left(), current.top(), current.right(), current.bottom()) != (
            expected_margins
        ):
            self.setContentsMargins(*expected_margins)
        self.outer_window_frame.setGeometry(
            self.rect().adjusted(
                frame_margin, frame_margin, -frame_margin, -frame_margin
            )
        )
        self.outer_window_frame.lower()
        if self._window_shadow.isEnabled() == maximized:
            self._window_shadow.setEnabled(not maximized)
        if self.outer_window_frame.property("windowMaximized") != maximized:
            self.outer_window_frame.setProperty("windowMaximized", maximized)
            repolish(self.outer_window_frame)
        if hasattr(self, "maximize_button"):
            set_text_if_changed(
                self.maximize_button, "❐" if maximized else "□"
            )
            set_tooltip_if_changed(
                self.maximize_button, "还原" if maximized else "最大化"
            )

    def _resize_edges_at(self, x: float, y: float) -> Qt.Edge:
        """把透明留边中的坐标映射为原生四边或四角缩放方向。"""
        if self.isMaximized() or self.isFullScreen():
            return Qt.Edge(0)
        band = self._SHADOW_MARGIN
        edges = Qt.Edge(0)
        if x <= band:
            edges |= Qt.Edge.LeftEdge
        elif x >= self.width() - band:
            edges |= Qt.Edge.RightEdge
        if y <= band:
            edges |= Qt.Edge.TopEdge
        elif y >= self.height() - band:
            edges |= Qt.Edge.BottomEdge
        return edges

    @staticmethod
    def _resize_cursor(edges: Qt.Edge) -> Qt.CursorShape | None:
        """返回与缩放边/角一致的鼠标形状。"""
        if edges in (
            Qt.Edge.LeftEdge | Qt.Edge.TopEdge,
            Qt.Edge.RightEdge | Qt.Edge.BottomEdge,
        ):
            return Qt.CursorShape.SizeFDiagCursor
        if edges in (
            Qt.Edge.RightEdge | Qt.Edge.TopEdge,
            Qt.Edge.LeftEdge | Qt.Edge.BottomEdge,
        ):
            return Qt.CursorShape.SizeBDiagCursor
        if edges & (Qt.Edge.LeftEdge | Qt.Edge.RightEdge):
            return Qt.CursorShape.SizeHorCursor
        if edges & (Qt.Edge.TopEdge | Qt.Edge.BottomEdge):
            return Qt.CursorShape.SizeVerCursor
        return None

    def _toggle_maximized(self) -> None:
        """在最大化和普通窗口之间切换。"""
        if self.isMaximized():
            self.showNormal()
        else:
            self.showMaximized()

    def resizeEvent(self, event: QResizeEvent) -> None:  # noqa: N802 - Qt API
        """窗口尺寸变化时保持外框覆盖完整客户区。"""
        super().resizeEvent(event)
        self._sync_window_chrome()
        if hasattr(self, "_shortcuts"):
            # 窄窗缩短页签，保留环境标识和维护入口。
            compact = event.size().width() < 1170
            if self.station_identity.title.isHidden() != compact:
                self.station_identity.title.setHidden(compact)
                if self._simulation.active:
                    self._simulation.update_details()
                self.station_identity.layout().activate()
                self.nav_left.layout().setSpacing(2 if compact else 8)
                self.login_autostart_checkbox.setText("自启" if compact else "开机自启")
                self.auto_connect_checkbox.setText("自连" if compact else "自动连接")
                self.preflight.button.setFixedWidth(146 if compact else 162)
                self.nav_left.setStyleSheet(
                    "QCheckBox, QPushButton { font-size: 12px; } QPushButton { padding: 0 3px; }"
                    if compact else ""
                )
                self.window_controls.setStyleSheet(
                    'QPushButton[compact="true"] { padding: 0 7px; }' if compact else ""
                )
                self.nav_left.layout().activate()
                for button, short in zip(self._page_buttons.values(), ("飞行", "通讯", "相机", "文件", "校准")):
                    button.setText(short if compact else button.accessibleName())
                self.window_controls.layout().setSpacing(1 if compact else 3)
                self.menuBar().setCornerWidget(self.nav_left, Qt.Corner.TopLeftCorner)
                self.menuBar().setCornerWidget(self.window_controls, Qt.Corner.TopRightCorner)
            self._sync_shortcut_focus(None, QApplication.focusWidget())
            self._size_log()

    def _remember_log_size(self, _position: int, _index: int) -> None:
        """手动拖过分隔条后不再随主窗缩放重置阅读高度。"""
        self._log_size_custom = True

    def _size_log(self) -> None:
        """正常高度保留约五行日志，矮屏优先留出目标、进度和控制区。"""
        if not self._log_size_custom and not self.log_pages.isHidden():
            height = max(100, min(192, (self.height() - 340) // 3))
            self.main_splitter.setSizes((max(165, self.height() - 205 - height), height))

    def changeEvent(self, event: QEvent) -> None:  # noqa: N802 - Qt API
        """最大化状态变化后在下一事件周期刷新阴影留边。"""
        super().changeEvent(event)
        if event.type() == QEvent.Type.WindowStateChange:
            QTimer.singleShot(0, self, self._sync_window_chrome)

    def mouseMoveEvent(self, event: QMouseEvent) -> None:  # noqa: N802 - Qt API
        """在透明外沿显示正确的缩放光标。"""
        cursor = self._resize_cursor(
            self._resize_edges_at(event.position().x(), event.position().y())
        )
        if cursor is None:
            self.unsetCursor()
        else:
            self.setCursor(cursor)
        super().mouseMoveEvent(event)

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802 - Qt API
        """左键按下外沿时交给窗口系统执行原生缩放。"""
        if event.button() == Qt.MouseButton.LeftButton:
            edges = self._resize_edges_at(
                event.position().x(), event.position().y()
            )
            handle = self.windowHandle()
            if edges and handle is not None and handle.startSystemResize(edges):
                event.accept()
                return
        super().mousePressEvent(event)

    def leaveEvent(self, event: QEvent) -> None:  # noqa: N802 - Qt API
        """鼠标离开窗口后恢复默认指针。"""
        self.unsetCursor()
        super().leaveEvent(event)

    def eventFilter(self, watched: object, event: QEvent) -> bool:  # noqa: N802
        """独立窗口关闭仅隐藏原页；主窗口仍可从菜单空白处拖动。"""
        if event.type() == QEvent.Type.Close:
            for key, view in self._page_views.items():
                if watched is view:
                    self._page_buttons[key].setChecked(False)
                    break
        if watched is getattr(self, "_drag_menu_bar", None) and isinstance(
            event, QMouseEvent
        ):
            point = event.position().toPoint()
            empty_area = self._drag_menu_bar.actionAt(point) is None
            if empty_area and event.button() == Qt.MouseButton.LeftButton:
                if event.type() == QEvent.Type.MouseButtonDblClick:
                    self._toggle_maximized()
                    event.accept()
                    return True
                if event.type() == QEvent.Type.MouseButtonPress:
                    handle = self.windowHandle()
                    if handle is not None and handle.startSystemMove():
                        event.accept()
                        return True
        return super().eventFilter(watched, event)

    def _build_ui(self) -> None:
        """在完整窗口外框内构建状态带、双栏工作区和底部日志。"""
        central = QWidget()
        central.setObjectName("centralRoot")
        # centralRoot 的 QSS 背景覆盖完整客户区；声明不透明可阻止 Qt
        # 在 2x 高 DPI resize 时递归重绘其后的透明顶层表面。
        central.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent, True)
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        surface = QFrame()
        surface.setObjectName("windowSurface")
        outer.addWidget(surface)
        self.window_surface = surface

        root = QVBoxLayout(surface)
        root.setContentsMargins(12, 5, 12, 3)
        root.setSpacing(4)
        self.operations = OperationsPanel()

        # 坐标系与连接控件共用首行，为遥测旁的起降、制动按钮留出宽度。
        self.navigation_switch = NavigationModeSwitch()
        self.navigation_switch.clicked.connect(lambda: self._request_navigation_restart(same_mode=False))
        self.operations.session_row.addWidget(self.navigation_switch)
        self.operations.session_row.addWidget(self.operations.compact_mode)
        self.activity_banner = ActivityBanner()
        self.readiness = self.activity_banner.title
        self.operations.activity_row.addWidget(self.activity_banner, 1)
        self.operations.activity_row.addWidget(self.operations.engineering_toggle)

        self.connection_label = QLabel("环境 · 未初始化")
        self.connection_label.setObjectName("environmentChip")
        self.link_badge = StatusBadge("机载链路")
        self.aircraft_badge = StatusBadge("飞行器")
        self.mode_badge = StatusBadge("控制模式")
        self.control_badge = StatusBadge("控制器")
        self.navigation_label = QLabel("odom · 等待连接")
        details = self.operations.engineering_panel.session
        for field in (self.link_badge, self.aircraft_badge,
                      self.mode_badge, self.control_badge, self.navigation_label):
            details.addWidget(field)
        help_icon = QLabel("?")
        help_icon.setObjectName("cardHelpIcon")
        help_icon.setFixedSize(18, 18)
        help_icon.setAlignment(Qt.AlignmentFlag.AlignCenter)
        help_icon.setAccessibleName("环境与连接帮助")
        help_icon.setToolTip(
            "本地 SITL 使用自身 Home。连接实机会申请控制租约并执行原点和消息频率维护。"
            "Wi-Fi 按钮仅检测通讯，不向飞机发送控制命令。"
        )
        details.insertWidget(0, help_icon)
        self.interface_label = self.operations.engineering_panel.interface_label
        root.addWidget(self.operations)

        self.main_splitter = QSplitter(Qt.Orientation.Vertical)
        self.main_splitter.setObjectName("mainVerticalSplitter")
        self.main_splitter.setChildrenCollapsible(False)
        self.main_splitter.splitterMoved.connect(self._remember_log_size)
        self.waypoints = WaypointPanel()
        self.workspace = RouteWorkspace(self.waypoints, self.operations.manual_panel, self.operations.manual_button)
        self.workspace_splitter = self.workspace.splitter
        self.preview = self.workspace.preview
        self.preview.pose_source = getattr(self._ros, "preview_samples", None)
        self.manual_button = self.operations.manual_button
        self.manual_button.clicked.connect(self._toggle_manual_panel)

        self.log_panel = LogPanel(self._events)
        self.frame_panel = RawFramePanel(self._upstream.journal)
        self.log_pages = QStackedWidget()
        self.log_pages.addWidget(self.log_panel)
        self.log_pages.addWidget(self.frame_panel)
        # 隐藏的工具不占用最小尺寸。各页只创建一次，切页保留编辑及预览。
        self._active_page = "flight"
        self._tool_pages: dict[str, QWidget] = {}
        self._page_logs: dict[str, tuple[bool, int]] = {}
        self._page_area = QWidget()
        self._page_layout = QVBoxLayout(self._page_area)
        self._page_layout.setContentsMargins(0, 0, 0, 0)
        self._page_layout.addWidget(self.workspace)
        self._page_views = {"flight": self.workspace}
        self.main_splitter.addWidget(self._page_area)
        self.main_splitter.addWidget(self.log_pages)
        self.main_splitter.setStretchFactor(0, 1)
        self.main_splitter.setStretchFactor(1, 0)
        self._log_size_custom = False
        self._size_log()
        # 小屏同时展开详情与日志时允许纵向滚动，起降及接管按钮始终在滚动区外。
        self.work_scroll = QScrollArea()
        self.work_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.work_scroll.setWidgetResizable(True)
        body = QWidget()
        body_layout = QVBoxLayout(body)
        body_layout.setContentsMargins(0, 0, 0, 0)
        body_layout.setSpacing(5)
        body_layout.addWidget(self.operations.engineering_panel)
        body_layout.addWidget(self.main_splitter, 1)
        self.work_scroll.setWidget(body)
        self.operations.engineering_toggle.toggled.connect(
            lambda expanded: self.work_scroll.verticalScrollBar().setValue(0) if expanded else None
        )
        root.addWidget(self.work_scroll, 1)

        footer = QHBoxLayout()
        footer.setSpacing(3)
        self.log_buttons = []
        for index, title in enumerate(("事件日志", "上位机通讯日志")):
            button = QPushButton(title)
            button.setProperty("viewTab", True)
            button.setProperty("compact", True)
            button.setCheckable(True)
            button.setAccessibleName(title)
            button.clicked.connect(lambda _checked, page=index: self._select_log(page))
            self.log_buttons.append(button)
            footer.addWidget(button)
        footer.addStretch()
        root.addLayout(footer)
        self._set_log_visible(True, reveal=False)

    def _select_log(self, page: int) -> None:
        """再次点击当前页折叠，两个视图保留各自的搜索、暂停和滚动位置。"""
        visible = self.log_pages.isHidden() or self.log_pages.currentIndex() != page
        self.log_pages.setCurrentIndex(page)
        if self.show_log_action.isChecked() != visible:
            self.show_log_action.setChecked(visible)
        else:
            self._set_log_visible(visible)

    def _set_log_visible(self, visible: bool, *, reveal: bool = True) -> None:
        self.log_pages.setVisible(visible)
        self._size_log()
        if visible and reveal:
            QTimer.singleShot(0, self, self._reveal_log)
        for index, button in enumerate(self.log_buttons):
            selected = visible and self.log_pages.currentIndex() == index
            button.setChecked(selected)
            button.setText(button.accessibleName() + (" ▾" if selected else " ▸"))

    def _reveal_log(self) -> None:
        """等待分隔条分配日志高度，矮窗口打开时直接看到日志。"""
        if self.log_pages.isVisible():
            self.work_scroll.widget().layout().activate()
            QApplication.sendEvent(self.work_scroll, QEvent(QEvent.Type.LayoutRequest))
            bar = self.work_scroll.verticalScrollBar()
            bar.setValue(bar.maximum())

    def _build_menu_bar(self) -> None:
        """构建环境、启动偏好、维护和页面导航条。"""
        menu_bar = self.menuBar()
        menu_bar.setNativeMenuBar(False)
        menu_bar.setProperty("environment", "none")
        menu_bar.setMouseTracking(True)
        menu_bar.installEventFilter(self)
        self._drag_menu_bar = menu_bar
        self.station_identity = StationIdentity(self.connection_label)
        self.nav_left = QWidget()
        self.nav_left.setObjectName("navLeft")
        left = QHBoxLayout(self.nav_left)
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(8)
        left.addWidget(self.station_identity)
        # 低频操作保留在顶栏空白处的右键菜单，不占用导航宽度。
        context = QMenu(menu_bar)
        menu_bar.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        menu_bar.customContextMenuRequested.connect(lambda pos: context.popup(menu_bar.mapToGlobal(pos)))
        self.show_log_action = QAction("显示实时日志", self)
        self.show_log_action.setCheckable(True)
        self.show_log_action.setChecked(True)
        self.show_log_action.toggled.connect(self._set_log_visible)
        context.addAction(self.show_log_action)
        context.addAction("恢复默认布局", self._reset_layout)
        self._simulation.install(context)
        context.addAction("键盘控制说明", self._show_shortcut_help)
        context.addAction("关于地面站", self._show_about)

        controls = QWidget()
        controls.setObjectName("windowControlStrip")
        self.window_controls = controls
        controls_layout = QHBoxLayout(controls)
        controls_layout.setContentsMargins(0, 0, 4, 0)
        controls_layout.setSpacing(3)
        self.login_autostart_checkbox = QCheckBox("开机自启")
        self.login_autostart_checkbox.setObjectName("loginAutostartCheckbox")
        self.login_autostart_checkbox.setToolTip(
            "当前用户登录 Ubuntu 桌面后自动启动地面站。"
        )
        self.login_autostart_checkbox.setChecked(login_autostart_enabled())
        self.login_autostart_checkbox.toggled.connect(self._set_login_autostart)

        self.auto_connect_checkbox = QCheckBox("自动连接")
        self.auto_connect_checkbox.setObjectName("autoConnectAircraftCheckbox")
        self.auto_connect_checkbox.setToolTip(
            "启动及运行期间自动连接实机并申请控制权，满足地面维护条件时配置消息频率和原点。"
            "连接动作不会解锁或起飞。手动断开会关闭此选项。"
        )
        self.auto_connect_checkbox.setChecked(
            self._startup_preferences.get("auto_connect_aircraft") is True
        )
        self.auto_connect_checkbox.toggled.connect(self._set_auto_connect_hardware)
        self.operations.origin_changed.connect(self._save_startup_preferences)
        left.addWidget(self.login_autostart_checkbox)
        left.addWidget(self.auto_connect_checkbox)
        self.reboot_fcu_button = QPushButton("重启飞控")
        self.reboot_fcu_button.setProperty("role", "danger")
        self.reboot_fcu_button.setProperty("compact", True)
        self.reboot_fcu_button.setToolTip("仅实机已落地、未解锁、待机且无任务时允许重启，需再次确认")
        self.reboot_fcu_button.setEnabled(False)
        self.restart_onboard_button = make_restart_onboard_button()
        self.preflight = FlightCheckPanel(self, self.restart_onboard_button, self.reboot_fcu_button)
        self.preflight.recheck.clicked.connect(self._recheck_flight)
        left.addWidget(self.preflight.button)
        self.reboot_fcu_button.clicked.connect(self._reboot_fcu)
        self.restart_onboard_button.clicked.connect(lambda: self._request_navigation_restart(same_mode=True))
        menu_bar.setCornerWidget(self.nav_left, Qt.Corner.TopLeftCorner)

        self._page_buttons = {}
        self._detached_actions = {}
        detached = self._startup_preferences.get("detached_pages", [])
        for key, label, tooltip, callback in (
            ("flight", "飞行控制", "返回航点、飞行预览与手动操纵", self._show_flight),
            ("upstream", "上位机通讯", "连接、命令映射、原始报文与 JSON 配置", self._open_upstream_panel),
            ("camera", "摄像头", "实时视频、推流、录像与抓拍", self._open_camera_panel),
            ("files", "文件管理", "任务媒体、文件及预览", self._open_file_manager),
            ("correction", "标记校准", "标记配置、滑窗校准与定位诊断", self._open_correction_panel),
        ):
            button = QPushButton(label) if key == "flight" else ModuleButton(label)
            button.setAccessibleName(label)
            button.setObjectName("fileManagerButton" if key == "files" else f"{key}PanelButton")
            button.setProperty("compact", True)
            button.setCheckable(True)
            button.setChecked(key == "flight")
            tooltip += "\n右键选择集成显示或独立窗口"
            if isinstance(button, ModuleButton):
                button.set_hint(tooltip)
            else:
                button.setToolTip(tooltip)
            button.clicked.connect(callback)
            button.setContextMenuPolicy(Qt.ContextMenuPolicy.ActionsContextMenu)
            modes = QActionGroup(button)
            for separate, title in ((False, "集成到主窗口"), (True, "独立窗口显示")):
                action = QAction(title, modes)
                action.setCheckable(True)
                action.setChecked(separate == (isinstance(detached, list) and key in detached))
                button.addAction(action)
                if separate:
                    self._detached_actions[key] = action
            modes.triggered.connect(lambda _action, entry=button: self._change_page_mode(entry))
            controls_layout.addWidget(button)
            self._page_buttons[key] = button
        self._upstream_activity = UpstreamActivity(self._upstream, self)
        self.flight_panel_button = self._page_buttons["flight"]
        self.upstream_panel_button = self._page_buttons["upstream"]
        self.camera_panel_button = self._page_buttons["camera"]
        self.file_manager_button = self._page_buttons["files"]
        self.correction_panel_button = self._page_buttons["correction"]
        self.exit_button = QPushButton("退出")
        self.exit_button.setObjectName("exitButton")
        self.exit_button.setProperty("role", "danger")
        self.exit_button.setProperty("compact", True)
        self.exit_button.setToolTip("安全退出地面站")
        self.exit_button.clicked.connect(self.close)
        controls_layout.addWidget(self.exit_button)
        self.minimize_button = self._window_control_button("—", "最小化")
        self.maximize_button = self._window_control_button("□", "最大化")
        self.close_button = self._window_control_button("×", "关闭", close=True)
        self.minimize_button.clicked.connect(self.showMinimized)
        self.maximize_button.clicked.connect(self._toggle_maximized)
        self.close_button.clicked.connect(self.close)
        controls_layout.addWidget(self.minimize_button)
        controls_layout.addWidget(self.maximize_button)
        controls_layout.addWidget(self.close_button)
        for button in (self.flight_panel_button, self.minimize_button, self.maximize_button):
            button.setProperty("environment", "none")
        menu_bar.setCornerWidget(controls, Qt.Corner.TopRightCorner)

    @staticmethod
    def _window_control_button(
        text: str, tooltip: str, *, close: bool = False
    ) -> QPushButton:
        """创建固定宽度的自绘窗口控制按钮。"""
        button = QPushButton(text)
        button.setProperty("windowControl", True)
        button.setProperty("closeControl", close)
        button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        button.setFixedWidth(31)
        button.setToolTip(tooltip)
        return button

    def _reset_layout(self) -> None:
        """收回独立窗口，恢复双栏与日志区域的默认比例。"""
        if any(action.isChecked() for action in self._detached_actions.values()):
            for key in self._detached_actions:
                self._page_buttons[key].actions()[0].setChecked(True)
                if key in self._page_views and self._page_views[key].isWindow():
                    self._dock_page(key)
            self._save_startup_preferences()
        self._show_flight()
        self.workspace.reset_sizes()
        self.log_pages.setCurrentIndex(0)
        self.show_log_action.setChecked(True)
        self._set_log_visible(True)
        self._log_size_custom = False
        self._size_log()

    def _show_shortcut_help(self) -> None:
        """显示飞行键位及输入焦点安全规则。"""
        self._show_notice(
            "键盘控制说明",
            "W/S：升降    I/K：前后    J/L：左右\n"
            "A/D：偏航    Space：悬停\n\n"
            "手动页切到虚拟摇杆后，方向键位只用于试杆，空格仍可制动。\n"
            "航线预览画布聚焦时，空格复位视角，飞行快捷键停用。\n"
            "点击手动操纵卡片的空白处可恢复键盘焦点。\n"
            "当输入框、下拉框、表格、日志、按钮或弹窗获得焦点时，飞行快捷键停用。",
            QMessageBox.Icon.Information,
        )

    def _show_about(self) -> None:
        """展示地面站职责边界和接口版本。"""
        self._show_notice(
            "关于地面站",
            f"{APP_NAME}\nArduPilot ROS 2 地面站\n接口 {INTERFACE_VERSION}\n\n"
            "本界面负责高层任务、状态和日志；100 Hz 飞行控制闭环位于机载服务。",
            QMessageBox.Icon.Information,
        )

    def _message_box(
        self,
        title: str,
        message: str,
        icon: QMessageBox.Icon,
        buttons: QMessageBox.StandardButton = QMessageBox.StandardButton.Ok,
        default: QMessageBox.StandardButton = QMessageBox.StandardButton.Ok,
    ) -> ShadowMessageBox:
        """构造统一带边框和阴影的子窗口，但不立即进入模态循环。"""
        dialog = ShadowMessageBox(self)
        dialog.setWindowTitle(title)
        dialog.setText(message)
        dialog.setIcon(icon)
        dialog.setStandardButtons(buttons)
        dialog.setDefaultButton(default)
        return dialog

    def _show_notice(
        self, title: str, message: str, icon: QMessageBox.Icon
    ) -> None:
        """显示只有确认按钮的统一提示子窗口。"""
        self._message_box(title, message, icon).exec()

    def _create_tool(self, key: str) -> QWidget:
        """按需导入与建页。未打开工具时不创建相机、媒体或校准客户端。"""
        if key == "upstream":
            self._upstream_panel = UpstreamCommunicationPanel(
                self._upstream, embedded=True, simulation=self._simulation.active,
            )
            return self._upstream_panel
        if key == "camera":
            from video_service.camera_app.panel import CameraPanelWindow

            panel = CameraPanelWindow(parent=self, embedded=True)
            panel.files_requested.connect(self._show_media_session)
            return panel
        if key == "files":
            from video_service.file_manager_app import FileManagerWindow

            return FileManagerWindow(parent=self, embedded=True)
        if key == "correction":
            from correction_service.correction_panel import CorrectionPanelWindow

            return CorrectionPanelWindow(parent=self, embedded=True)
        raise ValueError(f"未知页面 {key}")

    def _change_page_mode(self, button: QPushButton) -> None:
        """沿用原按钮入口复核校准等限制，偏好不影响其他页面。"""
        self._save_startup_preferences()
        button.click()

    def _dock_page(self, key: str) -> None:
        """把同一份工作区移回布局，保留播放器、表格和客户端。"""
        view = self._page_views[key]
        view.removeEventFilter(self)
        view.hide()
        view.setParent(self._page_area, Qt.WindowType.Widget)
        self._page_layout.addWidget(view)
        self._page_buttons[key].setChecked(False)

    def _leave_embedded_page(self) -> None:
        """当前页移出或停用时回到飞行页，飞行页已分离则留出日志区。"""
        self._select_embedded_page("" if self._detached_actions["flight"].isChecked() else "flight")

    def _show_page(self, key: str) -> None:
        """每页只创建一次，独立显示时保留当前主窗页面和日志。"""
        if self._shutting_down:
            return
        if not self._simulation.page_available(key):
            self._page_buttons[key].setChecked(False)
            return
        if key not in self._page_views:
            try:
                page = self._create_tool(key)
            except Exception as exc:
                message = f"{self._page_buttons[key].text()}暂不可用：{exc}"
                self._events.error("ui", message)
                self.activity_banner.set_message(message, LogLevel.ERROR)
                self._page_buttons[key].setChecked(False)
                return
            self._tool_pages[key] = page
            view = QScrollArea()
            view.setFrameShape(QFrame.Shape.NoFrame)
            view.setWidgetResizable(True)
            view.setWidget(page)
            self._page_views[key] = view
            view.hide()
            self._page_layout.addWidget(view)
        view = self._page_views[key]
        button = self._page_buttons[key]
        if self._detached_actions[key].isChecked():
            if not view.isWindow():
                if self._active_page == key:
                    self._leave_embedded_page()
                view.setParent(None, Qt.WindowType.Window)
                view.setWindowTitle(f"{button.accessibleName()} · {APP_NAME}")
                view.setWindowIcon(self.windowIcon())
                view.installEventFilter(self)
                area = self.screen().availableGeometry()
                view.resize(min(1180, area.width()), min(780, area.height()))
            button.setChecked(True)
            if view.isMinimized():
                view.showNormal()
            else:
                view.show()
            view.raise_()
            view.activateWindow()
            return
        if view.isWindow():
            self._dock_page(key)
        self._select_embedded_page(key)

    def _select_embedded_page(self, key: str) -> None:
        """仅切换主窗口内的工作区，空键表示只显示状态与日志。"""
        if key:
            self._page_buttons[key].setChecked(True)
        previous = self._active_page
        if key == previous:
            return
        self._page_logs[previous] = (self.show_log_action.isChecked(), self.log_pages.currentIndex())
        self._active_page = key
        if previous:
            self._page_buttons[previous].setChecked(False)
            self._page_views[previous].hide()
        self._page_area.setVisible(bool(key))
        if key:
            self._page_views[key].show()
        # 通讯页的原始帧可与底部事件日志对照，避免两处同时显示同一批报文。
        default_logs = (not key or (key == "upstream" and self.height() >= 700), 0)
        visible, index = self._page_logs.get(key, default_logs)
        self.log_pages.setCurrentIndex(index)
        if visible != self.show_log_action.isChecked():
            self.show_log_action.setChecked(visible)
        else:
            self._set_log_visible(visible, reveal=False)
        self.work_scroll.verticalScrollBar().setValue(0)
        self._sync_shortcut_focus(None, QApplication.focusWidget())

    def _show_flight(self) -> None:
        self._show_page("flight")

    def _toggle_manual_panel(self, checked: bool) -> None:
        """从工具页点击常驻手动按钮时，直接返回飞行页并展开手动面板。"""
        manual = checked or not self.workspace.isVisible()
        self._show_flight()
        self.workspace.show_page(3 if manual else 0)
        if manual and self.operations.layout_button.isChecked():
            self.operations.virtual_sticks.setFocus()

    def _open_camera_panel(self) -> None:
        self._show_page("camera")

    def _open_file_manager(self) -> None:
        self._show_page("files")

    def _show_media_session(self, aircraft_id: str, session_id: str) -> None:
        """从媒体状态跳到对应任务，不覆盖用户直接切回文件页时的筛选。"""
        self._open_file_manager()
        if "files" in self._tool_pages and self._tool_pages["files"].isVisible():
            self._tool_pages["files"].set_context(aircraft_id, session_id)

    def _open_correction_panel(self) -> None:
        """map 重定位期间不允许从工具导航绕开原有校准限制。"""
        if self._ros.snapshot().navigation_frame != "odom" or self._navigation_restart.target:
            self.correction_panel_button.setChecked(False)
            message = "map 重定位模式暂不支持 Odin-Tag 修正"
            self._events.warn("navigation", message)
            self.activity_banner.set_message(message, LogLevel.WARN)
            return
        self._show_page("correction")

    def _open_upstream_panel(self) -> None:
        self._show_page("upstream")

    def _dispose_tools(self) -> None:
        """只释放本窗口创建的客户端，不停止设备服务或取消独立任务。"""
        if self._active_page in self._tool_pages:
            self._leave_embedded_page()
        if self._page_views["flight"].isWindow():
            self._dock_page("flight")
        for key, page in self._tool_pages.items():
            view = self._page_views.pop(key)
            if view.isWindow():
                view.removeEventFilter(self)
                view.hide()
            self._page_buttons[key].setChecked(False)
            try:
                page.close()
            except Exception as exc:
                self._events.warn("ui", f"关闭{self._page_buttons[key].text()}失败：{exc}")
            self._page_layout.removeWidget(view)
            view.deleteLater()
        self._tool_pages.clear()
        self._upstream_panel = None

    def _connect_signals(self) -> None:
        """连接面板意图、线程桥和主窗口业务槽。"""
        self.operations.simulation_requested.connect(self._initialize_simulation)
        button = self.operations.simulation_button
        button.setContextMenuPolicy(Qt.ContextMenuPolicy.CustomContextMenu)
        button.customContextMenuRequested.connect(self._simulation_menu)
        button.setAccessibleDescription("单击启动轻量仿真，右键在原窗口选择隔离仿真")
        self.operations.hardware_requested.connect(self._initialize_hardware)
        self.operations.communication_test_requested.connect(
            self._test_hardware_communication
        )
        self.operations.stop_simulation_requested.connect(self._stop_simulation)
        self.operations.disconnect_hardware_requested.connect(
            self._disconnect_hardware
        )
        self.operations.takeoff_requested.connect(self._takeoff)
        self.operations.land_requested.connect(self._land)
        self.operations.hover_requested.connect(self._hover)
        self.operations.motion_requested.connect(self._send_motion)
        self._stick_session: WaypointSession | None = None
        self._stick_first_ticket: int | None = None
        self.operations.stick_control.toggled.connect(self._toggle_stick_control)
        self.operations.virtual_sticks.sample.connect(self._send_stick)
        self.operations.coordinate_mode_changed.connect(
            self._log_coordinate_mode_change
        )
        self.waypoints.send_requested.connect(self._send_waypoints)
        self.waypoints.strategy_combo.currentIndexChanged.connect(self._refresh)
        self.waypoints.mode_combo.currentIndexChanged.connect(self._refresh)
        self.waypoints.backend_combo.activated.connect(self._switch_avoidance_backend)
        self.waypoints.clear_requested.connect(self._confirm_clear_waypoints)
        self.waypoints.import_file_requested.connect(self._choose_waypoint_file)
        self.waypoints.export_file_requested.connect(self._choose_waypoint_export_file)
        self.waypoints.files_dropped.connect(self._import_dropped_waypoint_files)
        self.waypoints.waypoints_changed.connect(self._on_waypoints_changed)
        self._bridge.environment_event.connect(self._on_environment_event)
        self._bridge.backend_stopped.connect(self._on_backend_stopped)
        self._bridge.shutdown_done.connect(self._on_shutdown_done)
        self._bridge.upstream_command.connect(self._handle_upstream_command)

    def _setup_shortcuts(self) -> None:
        """注册原功能键位；输入控件聚焦时由槽函数主动忽略。"""
        definitions = {
            "W": "up",
            "S": "down",
            "I": "forward",
            "K": "back",
            "J": "left",
            "L": "right",
            "A": "yaw_left",
            "D": "yaw_right",
        }
        self._shortcuts: list[QShortcut] = []
        for key, name in definitions.items():
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.setContext(Qt.ShortcutContext.WindowShortcut)
            shortcut.activated.connect(
                lambda button_name=name: self._shortcut_motion(button_name)
            )
            self._shortcuts.append(shortcut)
        hover_shortcut = QShortcut(QKeySequence(Qt.Key.Key_Space), self)
        hover_shortcut.setContext(Qt.ShortcutContext.WindowShortcut)
        hover_shortcut.activated.connect(self._shortcut_hover)
        self._shortcuts.append(hover_shortcut)
        QApplication.instance().focusChanged.connect(self._sync_shortcut_focus)
        self._sync_shortcut_focus(None, QApplication.focusWidget())

    def _sync_shortcut_focus(self, _old, focus) -> None:
        """将空格等按键交还表格、搜索框或独立窗口；各命令入口仍复核可用性。"""
        enabled = (
            self._active_page == "flight" and focus is not None and focus.window() is self
            and not self._focus_is_input()
        )
        for shortcut in self._shortcuts:
            if shortcut.isEnabled() != enabled:
                shortcut.setEnabled(enabled)
        hover = self.operations.hover_button
        show_key = enabled and hover.isEnabled() and self.width() >= 1000
        set_text_if_changed(hover, "制动  SPACE" if show_key else "制动")
        hint = "键盘快捷键已启用" if enabled else "点击卡片空白处使用快捷键"
        if self.workspace.isWindow():
            hint = "飞行页集成后可用快捷键"
        if self.operations.manual_card.width() < 560:
            hint = "键盘已启用" if enabled else "键盘未启用"
        set_text_if_changed(self.operations.keyboard_hint, hint)

    def _start_ros(self) -> None:
        """显式请求时创建 ROS 客户端；单纯打开窗口不会加入远端 DDS 图。"""
        if self._simulation.restricted or self._simulation.selecting:
            return
        if self._shutting_down:
            return
        try:
            self._ros.start()
        except Exception as exc:
            self._events.error("ui", f"启动 ROS 2 客户端失败：{exc}")
            self.activity_banner.set_message(str(exc), LogLevel.ERROR)
        self._refresh()

    # ---- 环境工作流 ----

    def _set_login_autostart(self, enabled: bool) -> None:
        """同步当前用户的桌面自启项，失败时保留其实际开关状态。"""
        try:
            set_login_autostart(enabled)
        except OSError as exc:
            self.login_autostart_checkbox.blockSignals(True)
            self.login_autostart_checkbox.setChecked(login_autostart_enabled())
            self.login_autostart_checkbox.blockSignals(False)
            self._events.error("startup", f"设置地面站开机自启失败：{exc}")
            self.activity_banner.set_message(str(exc), LogLevel.ERROR)
            return
        self._events.info("startup", f"地面站桌面登录自启已{'开启' if enabled else '关闭'}")

    def _save_startup_preferences(self, _origin: object = None) -> None:
        """保存自动连接、原点和页面偏好，写盘失败只告警。"""
        if self._simulation.restricted:
            return
        try:
            save_preferences(
                self.auto_connect_checkbox.isChecked(),
                self.operations.origin(),
                self._startup_preferences_path,
                detached_pages=tuple(key for key, action in self._detached_actions.items() if action.isChecked()),
                virtual_sticks=self.operations.layout_button.isChecked(),
            )
        except OSError as exc:
            message = f"保存启动偏好失败，仅本次会话生效：{exc}"
            self._events.warn("startup", message)
            self.activity_banner.set_message(message, LogLevel.WARN)

    def _set_auto_connect_hardware(self, enabled: bool) -> None:
        """保存用户选择，并在开启后从正式实机连接入口开始尝试。"""
        if self._simulation.restricted or self._simulation.selecting:
            return
        self._simulation.auto_paused = False
        self._auto_connect_timer.start()
        self._save_startup_preferences()
        self._workflow.preference_changed()
        self._events.info(
            "startup", f"自动连接飞机已{'开启' if enabled else '关闭'}；原点={self.operations.origin()}"
        )
        if enabled:
            QTimer.singleShot(0, self, self._auto_connect_hardware)

    def _recheck_flight(self) -> None:
        """只在已连接的实机会话中重试维护，绝不从自检入口建立控制会话。"""
        self._refresh()
        if self._workflow.state.hardware_active:
            self._workflow.preference_changed()
            self._auto_connect_hardware()

    def _auto_connect_hardware(self) -> None:
        """补齐首次/失败连接与未解锁时的重启维护，不发送任何飞行动作。"""
        if self._simulation.restricted or self._simulation.selecting:
            return
        if (
            self._shutting_down
            or self._workflow.state.locked
            or self._navigation_restart.target is not None
            or bool(getattr(self._environment, "busy", False))
            or self._cleanup_thread is not None
            or self._pending_commands
            or self._upstream_sequence is not None
        ):
            return
        action = self._workflow.automatic_action(
            read_snapshot=self._ros.snapshot,
            enabled=lambda: not self._simulation.auto_paused and self.auto_connect_checkbox.isChecked(),
        )
        if action is AutomaticAction.MAINTAIN:
            self._events.info("startup", "已持有实机控制权，检查消息频率和 GPS 原点")
            self._begin_environment_workflow("hardware", "正在补齐实机消息频率与原点…")
            started = self._environment.maintain_hardware_connection(
                self.operations.origin(), self._post(self._on_environment_status), self._post(self._on_environment_done),
            )
            if not started:
                self._workflow.setup_declined(maintenance=True)
                self._refresh()
        elif action is AutomaticAction.CONNECT:
            self._events.info("startup", f"自动尝试连接实机服务；原点={self.operations.origin()}")
            self._connect_hardware_workflow()

    def _simulation_menu(self, position) -> None:
        """按需加载开发机仿真工作台，普通启动不依赖视觉平台。"""
        button = self.operations.simulation_button
        menu = QMenu(self)
        if not self._simulation.only:
            menu.addAction("轻量仿真 · 定时校准和样例媒体", self._initialize_simulation)
        menu.addAction(self._simulation.launch)
        menu.addAction(self._simulation.replay)
        menu.addAction(self._simulation.open_record)
        menu.exec(button.mapToGlobal(position))

    def _initialize_simulation(self) -> None:
        """选择本地仿真工作流；SITL 使用自身 Home，不写 GUI 缓存原点。"""
        if self._simulation.only:
            self._simulation.choose()
            return
        if self._simulation.restricted or self._simulation.selecting or self._shutting_down:
            return
        if self._environment_active and not self._confirm_action(
            "切换为本地仿真",
            "当前环境将断开并释放控制权，本项目启动的本地进程会被清理。"
            "确认切换到本地 SITL 仿真吗？",
        ):
            return
        if self._environment_active and not self._simulation.can_switch():
            return
        self._start_simulation()

    def _start_simulation(self) -> None:
        """启动当前绑定的唯一仿真后端，失败时不调用其他启动器。"""
        self._events.info("operator", "操作者请求启动本地仿真")
        self._begin_environment_workflow("simulation", "正在启动本地仿真环境…")
        started = self._environment.initialize_simulation(
            self._post(self._on_environment_status), self._post(self._on_environment_done)
        )
        if not started:
            self._workflow.setup_declined()
            if self._simulation.active:
                self._simulation.leave("仿真初始化未能排队")
            self._refresh()

    def _initialize_hardware(self) -> None:
        """确认实机连接及自动维护风险，起飞另行自检和确认。"""
        if self._simulation.restricted or self._simulation.selecting:
            return
        origin = self.operations.origin()
        message = (
            "即将连接可能对应真实飞行器的机载服务并申请控制租约。\n\n"
            "连接后发送控制心跳，满足地面维护条件时自动配置消息频率并写入飞控原点 "
            f"{origin[0]:.7f}, {origin[1]:.7f}, {origin[2]:.1f} m。\n"
            "自检未通过时保留连接并禁止起飞。连接动作本身不会解锁或起飞，"
            "解锁/起飞仍须操作者另行确认。"
        )
        if not self._confirm_action("连接实机服务", message, critical=True):
            return
        self._events.warn("operator", "操作者确认完整连接实机机载服务")
        self._connect_hardware_workflow()

    def _connect_hardware_workflow(self) -> None:
        """人工和自动连接共用同一实机会话入口。"""
        if self._simulation.restricted or self._simulation.selecting:
            return
        self._begin_environment_workflow("hardware", "正在连接实机机载服务…")
        started = self._environment.initialize_hardware(
            self._post(self._on_environment_status), self._post(self._on_environment_done)
        )
        if not started:
            self._workflow.setup_declined()
            self._refresh()

    def _test_hardware_communication(self) -> None:
        """启动纯订阅检测；检测期间同一按钮切换为显式终止入口。"""
        if self._simulation.restricted or self._simulation.selecting:
            return
        if self._communication_busy:
            self._cancel_hardware_communication_test()
            return
        if not self._availability.communication_test:
            return
        self._events.info("operator", "操作者请求检测实机通讯链路（零控制命令）")
        self._workflow.communication_started()
        self.activity_banner.set_message(
            "正在被动检测实机状态与日志链路…", LogLevel.INFO, state="busy"
        )
        self._refresh()
        started = self._environment.test_hardware_communication(
            self._post(self._on_environment_status),
            self._post(self._on_communication_done),
        )
        if not started:
            self._workflow.communication_ended()
            self._refresh()

    def _cancel_hardware_communication_test(self) -> None:
        """请求环境线程停止检测，且不复用会清理进程/租约的通用断开路径。"""
        if self._communication_cancel_pending:
            return
        cancel = getattr(
            self._environment, "cancel_hardware_communication_test", None
        )
        if cancel is None or not cancel():
            self.activity_banner.set_message(
                "通讯检测已结束或暂时无法终止。", LogLevel.WARN
            )
            return
        self._workflow.cancellation_requested()
        self._events.warn("operator", "操作者请求终止实机通讯检测")
        self.activity_banner.set_message("正在终止实机通讯检测…", LogLevel.WARN, state="busy")
        self._refresh()

    def _begin_environment_workflow(self, mode: str, message: str) -> None:
        """原子锁定互斥入口并记录待完成环境类型。"""
        self._workflow.setup_started(mode)
        self.activity_banner.set_message(message, LogLevel.INFO, state="busy")
        self._refresh()

    def _post(self, callback):
        """创建工作线程前冻结本次操作身份，投递至主线程后再次比对。"""
        operation = self._workflow.operation

        def post(*args):
            self._bridge.environment_event.emit(operation, callback, args)

        return post

    def _on_environment_event(self, operation, callback, args):
        if operation is self._workflow.operation and not self._shutting_down:
            callback(*args)

    def _on_environment_status(self, level: LogLevel, message: str) -> None:
        """在主线程显示源端已经标级的环境进度。"""
        self._connection_note = message
        self.activity_banner.set_message(
            message, level, state="error" if level == LogLevel.ERROR else "busy"
        )

    def _on_environment_done(self, success: bool, message: str) -> None:
        """完成环境切换并解除互斥锁。"""
        connected = (success and self._workflow.state.pending_mode == "hardware"
                     and not self._hardware_maintenance_active)
        self._connection_note = "" if success else message
        level = LogLevel.INFO if success else LogLevel.ERROR
        for effect in self._workflow.setup_finished(success):
            if effect is SetupEffect.RESET_EDITOR:
                if success and self._environment_active:
                    self._finish_task_session("飞行环境已切换", message)
                self._hardware_low_power_notice_latched = False
                self._hardware_abnormal_notice_latched = False
                self.waypoints.tag_search.setChecked(False)
            elif effect is SetupEffect.MAINTENANCE_FAILED:
                level = LogLevel.WARN
            elif effect is SetupEffect.SESSION_ENDED:
                self._finish_task_session("飞行环境中断", message)
        if not success and self._simulation.active:
            self._simulation.leave(message)
        self.activity_banner.set_message(message, level)
        self._refresh()
        if success and self._simulation.active and self._simulation.options.get("watch"):
            self._simulation.research.open_workbench()
        if connected:
            self._auto_connect_hardware()

    def _on_communication_done(self, success: bool, message: str) -> None:
        """显示 Wi-Fi 检测结果，保持环境与连接模式不变。"""
        was_cancelled = self._workflow.communication_ended(message)
        if success:
            level = LogLevel.INFO
        elif was_cancelled:
            level = LogLevel.WARN
        else:
            level = LogLevel.ERROR
        self.activity_banner.set_message(
            message, level, state="success" if success or was_cancelled else "error"
        )
        self._refresh()

    def _stop_simulation(self) -> None:
        """确认后终止本地 SITL 会话并释放控制权。"""
        self._begin_session_teardown(
            kind="simulation",
            title="终止仿真",
            progress="正在释放控制权并终止本地仿真进程…",
            confirm_body="确认释放控制权、终止本轮隔离仿真并归档吗？" if self._simulation.active else (
                "确认终止本项目启动的本地 SITL、MAVROS、仿真机载节点与避障演示吗？"
                "控制租约将被释放。"
            ),
        )

    def _disconnect_hardware(self) -> None:
        """确认后释放实机控制租约；不远程终止机载进程。"""
        self._begin_session_teardown(
            kind="hardware",
            title="断开实机连接",
            progress="正在释放控制权并断开实机机载服务…",
            confirm_body=(
                "确认断开与远端机载服务的连接并释放控制租约吗？"
                "远端机载进程不会被终止。本机残留仿真进程"
                "会一并清理。"
            ),
        )

    def _begin_session_teardown(
        self,
        *,
        kind: str,
        title: str,
        progress: str,
        confirm_body: str,
    ) -> None:
        """后台统一释放租约，并仅终止本机受管仿真进程。"""
        if self._cleanup_thread is not None:
            return
        if not self._workflow.state.can_disconnect(kind):
            return
        operation = self._workflow.operation
        snapshot = self._ros.snapshot()
        risk = (
            "飞行器当前已武装。断开会释放控制租约，机载端将按失联策略"
            "先悬停、宽限期后自动降落；该操作不是立即降落命令。\n\n"
            if snapshot.armed
            else ""
        )
        if not self._confirm_action(
            title,
            risk + confirm_body,
            critical=snapshot.armed,
        ):
            return
        if operation is not self._workflow.operation or self._shutting_down:
            return
        self._events.warn("operator", f"操作者确认：{title}")
        if kind == "hardware":
            self.auto_connect_checkbox.setChecked(False)
        self._clean_source(progress)

    def _clean_source(self, progress: str) -> None:
        """清理指定的旧客户端，结束前保留读方向以收取终态。"""
        self._workflow.cleanup_started()
        self._cancel_waypoint_confirmation(progress)
        if self._upstream_countdown is not None:
            self._upstream_countdown.reject()
            self._upstream_countdown = None
        environment = self._environment
        done = self._post(self._on_cleanup_done)
        self.activity_banner.set_message(progress, LogLevel.WARN, state="busy")

        def worker() -> None:
            try:
                report = environment.cleanup()
            except Exception as exc:
                report = CleanupReport(errors=(str(exc),))
                self._events.error("environment", f"清理线程异常：{exc}")
            done(report)

        self._cleanup_thread = threading.Thread(
            target=worker, name="ground-station-qt-cleanup", daemon=True
        )
        self._cleanup_thread.start()
        self._refresh()

    def _finish_task_session(self, summary: str, detail: str) -> None:
        """先收取已到达的可靠终态，再清退本轮界面关联和未决票。"""
        self._cancel_waypoint_confirmation(summary)
        self._consume_video_results()
        self._consume_results()
        self._navigation_restart.clear()
        self._backend_switch_target = None
        self._apply_task_notices(self._task.session_ended(summary, detail))
        if self._task.inspection.route_error and (session_id := getattr(self._ros, "id", "")):
            self._settled_route_sessions.add(session_id)
        try:
            self._upstream.reset_runtime()
        except Exception as exc:
            self._events.warn("upstream", f"会话状态重置失败：{exc}")

    def _on_cleanup_done(self, report: CleanupReport) -> None:
        """显示可审计清理结果并恢复环境入口。"""
        self._workflow.cleanup_finished(success=report.success)
        self._connection_note = ""
        self._cleanup_thread = None
        if self._shutting_down:
            return
        self._finish_task_session("地面站已断开", "飞行会话清理")
        if self._simulation.pending is not None:
            if self._simulation.after_cleanup(report):
                return
        elif self._simulation.active:
            self._simulation.leave()
            if report.success:
                self.activity_banner.set_message("隔离仿真已终止，已返回空闲状态", LogLevel.INFO)
                self._refresh()
                return
        self._hardware_low_power_notice_latched = False
        self._hardware_abnormal_notice_latched = False
        if report.success:
            message = (
                f"断开完成：终止 {report.managed_stopped} 个受管进程、"
                f"{len(report.stale_stopped)} 个历史残留；远端机载服务未终止。"
            )
            level = LogLevel.INFO
        else:
            message = f"清理不完整：残留={report.remaining}，错误={report.errors}"
            level = LogLevel.ERROR
        self.activity_banner.set_message(message, level)
        self._refresh()

    # ---- 飞行动作 ----

    def _handle_upstream_command(self, command: UpstreamCommand | RejectedRoute) -> None:
        """在 Qt 主线程按当前活动会话把已映射动作交给原有操作入口。"""
        if not isinstance(command, (UpstreamCommand, RejectedRoute)):
            self._events.warn("upstream", "拒绝无法识别的上位机命令对象")
            return
        received = command.received_session
        if received and received.session_id and received.session_id != getattr(self._ros, "id", ""):
            reason = "命令投递期间隔离会话已结束"
            self._events.warn("upstream", reason)
            if isinstance(command, UpstreamCommand):
                failure = rejected_without_mission(
                    command, reason, local_draft=received.session_id not in self._settled_route_sessions,
                )
                if failure:
                    self._report_inspection_failure(failure)
            return
        if self._simulation.blocks_commands or self._shutting_down or self._cleanup_thread is not None:
            # 工作线程可能已确认并去重。按原收件身份结算，不能让下一轮认领。
            if isinstance(command, UpstreamCommand):
                self._apply_task_notices(self._task.reject(command, "飞行会话正在切换或结束"))
            return
        session = self._waypoint_session(upstream=True)
        if command.received_session is not None and command.received_session != replace(session, station=None):
            reason = "命令投递期间飞行会话或持权已变化"
            if isinstance(command, UpstreamCommand):
                self._reject_upstream_command(command, reason)
            else:
                self._events.warn("upstream", reason)
            return
        if isinstance(command, RejectedRoute):
            # 解析失败已经按收件站回报，切站也要撤销该站尚未执行的旧 02。
            staged = self._task.inspection.command
            if (session.active and session.mode in {"simulation", "hardware"}
                    and command.origin == (staged.origin if staged else session.station)):
                self._simulation.save()
                self._apply_task_notices(self._task.invalid_replacement(command))
            return
        if command.received_origin is not None and command.received_origin != session.station:
            self._reject_upstream_command(command, "命令投递期间上位机已断开或切换")
            return
        if (command.action is UpstreamAction.EXECUTE_WAYPOINTS
                and not self._task.inspection.accepts_execution(command)):
            self._reject_upstream_command(command, "上位机与航线来源不同，请重新下发 02")
            return
        refusal = admission.before_refresh(
            command, mode=self._connection_mode, active=self._environment_active,
            manual_confirmation=self._waypoint_confirmation is not None,
            countdown=self._upstream_countdown is not None,
        )
        if refusal is not None:
            if refusal.feedback_only:
                self._apply_task_notices(self._task.reject(command, refusal.reason))
            else:
                self._reject_upstream_command(command, refusal.reason)
            return
        if self._upstream_countdown is not None:
            # 降落可抢占尚未发送的操作，旧模态调用返回后不得再继续提交。
            dialog = self._upstream_countdown
            self._upstream_countdown = None
            dialog.reject()
        # 使用与按钮相同的最新门控；不活动时绝不猜测仿真或实机目标。
        self._refresh(admitting_inspection=command.action is UpstreamAction.EXECUTE_WAYPOINTS)
        snapshot, current = self._command_context(upstream=True)
        if session != current:
            self._reject_upstream_command(command, "命令处理期间连接或持权代次已改变")
            return
        reason = admission.after_refresh(
            command.action, self._availability, active=self._environment_active, mode=self._connection_mode,
            shutting_down=self._shutting_down, busy=self._workflow_busy, inspecting=self._task.inspecting,
        )
        if reason is not None:
            self._reject_upstream_command(command, reason)
            return

        if command.action is UpstreamAction.STAGE_WAYPOINTS:
            # replace_route 或无效替换都会撤销手动表的保存资格。
            self._simulation.save()
            try:
                profiles = os.getenv("SIMULATION_ROUTE_PROFILES") if self._simulation.active else None
                route = adapt_route(
                    command.waypoints, command.point_indexes, command.photo_nos,
                    command.raw_payload.get("routId", command.raw_payload.get("routeId", "")),
                    directory=Path(profiles) if profiles else None,
                )
            except ValueError as exc:
                self._apply_task_notices(self._task.invalid_replacement(RejectedRoute(command.origin, str(exc))))
                self._reject_upstream_command(command, str(exc))
                return
            self._apply_task_notices(self._task.replace_route())
            self.waypoints.replace_waypoints(command.waypoints, "上位机命令 02")
            self._apply_task_notices(self._task.route_staged(command, route))
            self._handle_ignored_upstream_point_fields(command)
            self._events.info(
                "upstream",
                f"上位机命令 02 已替换 GUI 航点列表，共 {len(command.waypoints)} 点，"
                f"规则 {route.name} · {route.profile_version[:12]}",
            )
            self.activity_banner.set_message(
                f"已接收上位机航点：{len(command.waypoints)} 个。",
                LogLevel.INFO,
            )
            try:
                self._upstream.report_waypoints_staged(command.command_id, origin=command.origin)
            except Exception as exc:
                self._events.warn("upstream", f"状态 02 上报失败：{exc}")
            self._refresh()
            return

        if command.action is UpstreamAction.EXECUTE_WAYPOINTS:
            self._start_inspection_sequence(command, snapshot, session)
            return

        if command.action is UpstreamAction.RETURN_HOME:
            self._start_return_sequence("return", snapshot, command=command, session=session)
            return

        if command.action is UpstreamAction.TAKEOFF:
            if self._takeoff(upstream=True, submission_session=session) is None:
                self._reject_upstream_command(command, "起飞操作已取消或未进入发送队列")
            return

        if admission.is_landing(command.action):
            ticket = self._land(refresh_after_queue=False, upstream=True, submission_session=session)
            if ticket is None:
                self._reject_upstream_command(command, "降落操作已取消或未进入发送队列")
                return
            self._apply_task_notices(self._task.landing_requested(command, ticket, session=session))
            self._refresh()
            return

        self._reject_upstream_command(command, "当前地面站没有该动作实现")

    def _reject_upstream_command(
        self, command: UpstreamCommand, reason: str
    ) -> None:
        """统一给维护者显示业务拒绝；协议接收确认仍已由通讯线程发送。"""
        self._apply_task_notices(self._task.reject(command, reason))
        message = f"拒绝上位机命令 {command.command_no}（{command.label}）：{reason}"
        self._events.warn(
            "upstream", f"{message} (clientNo={command.client_no})"
        )
        self.activity_banner.set_message(message, LogLevel.WARN)

    def _lock_waypoint_editor(self) -> None:
        """在进入 Qt 嵌套事件循环前锁定编辑和手动发送，保留接管操作。"""
        self._availability = replace(self._availability, waypoint_edit=False, waypoint_configuration=False)
        self.waypoints.apply_availability(self._availability, inspection_locked=True)
        self._last_availability_render_key = None

    def _editor_route(self) -> Route:
        """在提交规则要求时才读取编辑表，避免提前复制整条航线。"""
        if self._simulation.active:
            return self._simulation.research.route()
        return self.waypoints.route

    def _inspection_route(self) -> Route:
        """实机适配航线沿用缓存。隔离会话可为当前 02 指定单独的算法表。"""
        route = self._upstream_route
        if route is None:
            return self._editor_route()
        if self._simulation.active:
            return self._simulation.research.route(route)
        return Route(route.waypoints, {})

    def _inspection_error(self, plan: ExecutionPlan, snapshot: VehicleSnapshot) -> str:
        """复核实际执行副本，仿真和实机各自使用生效的标记表。"""
        route = self._inspection_route()
        return inspection_error(
            plan, snapshot, simulation=self._connection_mode == "simulation",
            tags=route.tags, calibration_mode=getattr(self._ros, "calibration_mode", None),
        )

    def _start_inspection_sequence(
        self, command: UpstreamCommand, snapshot: VehicleSnapshot, session: WaypointSession,
    ) -> None:
        """把 03 组合为起飞、巡检航点和末点降落。"""
        if self._upstream_route_error:
            self._reject_upstream_command(command, self._upstream_route_error + "；请重新下发 02")
            return
        route = self._upstream_route
        values = route.waypoints if route is not None else self.waypoints.waypoints
        settings = self._selected_settings(inspection=True)
        gates = self._flight_availability(snapshot, inspection_strategy=settings.strategy)
        reason = admission.inspection_gate_error(
            snapshot, gates, has_points=bool(values), sequence_active=self._upstream_sequence is not None,
        )
        if reason is not None:
            self._reject_upstream_command(command, reason)
            return

        plan = ExecutionPlan.for_inspection(
            self._task.inspection, command, waypoints=values, coordinate_frame=snapshot.navigation_frame,
            session=session,
            navigation_map=snapshot.navigation_map,
            strategy=settings.strategy,
            reference_generator=settings.generator,
            tracking_controller=settings.controller,
            tag_search=self.waypoints.tag_search.isChecked(),
        )
        try:
            if reason := self._inspection_error(plan, snapshot):
                raise ValueError(reason)
            plan = prepare_inspection(
                plan, snapshot, read_local_route=self._inspection_route,
                calibration_mode=getattr(self._ros, "calibration_mode", None),
            )
            if self._simulation.active:
                # 没有 02 的本地草稿按顺序编号。显式空照片号仍标识上位机触发。
                plan = replace(
                    plan, sample_files=self._upstream.freeze_samples(),
                    photo_nos=plan.photo_nos or ("",) * len(plan.waypoints),
                )
                self._ros.validate_inspection(plan)
        except ValueError as exc:
            self._reject_upstream_command(command, str(exc))
            self.waypoints.set_result(str(exc), running=False)
            return
        if route is not None:
            self._upstream_setting_route = True
            try:
                self.waypoints.replace_waypoints(values, route.name)
            finally:
                self._upstream_setting_route = False
            self.workspace.use_source(2)
            self._task.editor_synced(route)
            self._events.info("upstream", f"命令 03 使用 {route.name}，共 {len(values)} 点")
        if plan.strategy != self.waypoints.selected_strategy():
            self._events.warn("upstream", "兼容原轻量仿真，本次 03 执行直线飞行，保留编辑器中的避障选择")
        self.waypoints.tag_search.setChecked(False)
        sequence = self._task.begin_inspection(command, plan)
        self._lock_waypoint_editor()
        self._set_standby_blocked(True)

        ticket = self._takeoff(refresh_after_queue=False, upstream=True, sequence=sequence)
        if not self._accept_sequence_ticket(sequence, ticket):
            return
        self._events.info(
            "upstream",
            "上位机命令 03 已启动组合动作：起飞→巡检航点→末点降落",
        )
        self._refresh()

    def _start_return_sequence(
        self,
        kind: str,
        snapshot: VehicleSnapshot,
        *,
        command: UpstreamCommand | None = None,
        session: WaypointSession | None = None,
    ) -> bool:
        """以当前三项航点组合执行原点航点，稳定后降落。"""
        if self._upstream_countdown is not None:
            return False
        active = self._upstream_sequence
        if conflict := admission.return_conflict(snapshot, active.kind if active else None):
            if command is not None:
                self._reject_upstream_command(command, conflict)
            return False
        if not self._availability.hover:
            if command is not None:
                self._reject_upstream_command(command, self._availability.flight_reason)
            else:
                self._events.warn(
                    "upstream",
                    f"无法启动 {kind} 返航：{self._availability.flight_reason}",
                )
            return False

        session = session or self._waypoint_session(upstream=True, snapshot=snapshot)
        self._cancel_waypoint_confirmation("返航已接管")
        self._apply_task_notices(self._task.interrupt("返航接管", f"返航组合 {kind}"))
        # TODO(返航机库): 当前以本地 ENU 原点与起飞高度作为机库上方点；
        # 待机库设备接入后，应改为实际引导/对接位。
        return_point = (
            0.0,
            0.0,
            float(self.operations.takeoff_altitude()),
            float(snapshot.yaw),
        )
        strategy = self.waypoints.selected_strategy()
        plan = ExecutionPlan(
            session=session,
            command_id=command.command_id if command else "",
            origin=command.origin if command else None,
            coordinate_frame="local",
            waypoints=(return_point,),
            point_indexes=(1,),
            photo_nos=(),
            strategy=strategy,
            reference_generator=self.waypoints.selected_reference_generator(),
            tracking_controller=self.waypoints.selected_tracking_controller(),
        )
        sequence = self._task.begin_return(kind, plan)
        self._set_standby_blocked(True)
        if kind == "low_power":
            # TODO(低电量充电): 当前仅执行返航与降落，待充电设备接入后
            # 再增加对接、充电和续检策略。
            self._events.warn("upstream", "低电量已触发自动返航与降落组合")
        elif kind == "abnormal":
            # TODO(异常策略): 当前由平滑航点启动或入点连续失败标记异常；
            # 后续应把其他权威健康项纳入同一分类与恢复策略。
            self._events.error(
                "upstream",
                "无人机状态异常已触发返航与降落组合："
                f"{snapshot.vehicle_abnormal_reason or '--'}",
            )
        if request := self._task.prepare_waypoints(sequence):
            self._submit_sequence_waypoints(request)
        return self._task.return_submitted(kind, sequence)

    def _handle_vehicle_abnormal(
        self, snapshot: VehicleSnapshot, *, upstream_connected: bool
    ) -> None:
        """按 WebSocket 和环境类型处理机载异常边沿。"""
        if not snapshot.vehicle_abnormal:
            self._task.clear_alarm()
            self._hardware_abnormal_notice_latched = False
            return
        if not upstream_connected:
            # 上位机离线时禁用通讯协议附带的异常自动返航策略。
            self._hardware_abnormal_notice_latched = False
            return
        if self._connection_mode == "hardware":
            if not self._hardware_abnormal_notice_latched:
                reason = snapshot.vehicle_abnormal_reason or "原因未提供"
                message = (
                    "检测到实机无人机状态异常；当前仅提示地面站，"
                    f"未执行自动返航或降落：{reason}"
                )
                self._events.error("upstream", message)
                self.activity_banner.set_message(message, LogLevel.ERROR)
                self._hardware_abnormal_notice_latched = True
            # TODO(实机异常返航): 完善实机风险确认、接管和返航降落策略后实现。
            pass  # noqa: PIE790 - 用户要求显式保留空实现。
            return
        if self._connection_mode != "simulation":
            return
        if self._task.abnormal_handled():
            return
        if not snapshot.armed:
            session = self._waypoint_session(snapshot=snapshot)
            try:
                in_hangar = self._upstream.is_in_hangar(snapshot)
            except Exception as exc:
                self._events.warn("upstream", f"机库位置判定失败：{exc}")
                return
            if not in_hangar:
                return
            self._apply_task_notices(self._task.abnormal_in_hangar(snapshot.vehicle_abnormal_reason, session=session))
            return
        self._start_return_sequence("abnormal", snapshot)

    def _sequence_session(self, sequence: FlightSequence, *, upstream: bool = False) -> WaypointSession | None:
        """可靠回执仍归原票，只有后续自动下发需要复核本轮控制权。"""
        if sequence is not self._upstream_sequence:
            return None
        session = sequence.submission_session(self._waypoint_session(upstream=upstream))
        if session is None:
            self._abort_upstream_sequence("控制会话或持权已改变，已取消后续操作")
        return session

    def _submit_sequence_waypoints(self, request: WaypointRequest) -> None:
        """任务模块已锁定本轮航点，提交后再核对轮次归属。"""
        sequence = request.sequence
        plan = sequence.plan
        # 发送返回时可能已交接控制权，媒体关联必须使用确认提交的原身份。
        session = self._sequence_session(sequence, upstream=True)
        if session is None:
            return
        ticket = self._send_waypoints(
            plan.waypoints,
            plan.strategy,
            plan.reference_generator,
            plan.tracking_controller,
            plan.photo_nos,
            allow_running_override=request.returning,
            refresh_after_queue=False,
            local_coordinates=request.returning,
            tag_search=plan.tag_search,
            upstream=True,
            submission_session=session,
        )
        if not self._accept_sequence_ticket(sequence, ticket):
            return
        mission_kind = request.mission_kind
        try:
            media = {}
            if self._simulation.active and mission_kind == "inspection":
                media = {"simulation_session": session.session_id, "sample_files": plan.sample_files}
            self._upstream.begin_mission(
                ticket, mission_kind, plan.point_indexes,
                source_id=session.source_id, lease_generation=session.lease_generation or 0,
                command_id=plan.command_id, photo_nos=plan.photo_nos,
                waypoints=plan.waypoints, origin=plan.origin, **media,
            )
        except Exception as exc:
            self._events.warn("upstream", f"任务状态关联失败：{exc}")
            if mission_kind == "inspection":
                self._apply_task_notices(self._task.fail("任务状态关联失败", str(exc)))
        if request.returning and self._ros.snapshot().navigation_frame == "odom":
            # 新航点请求由机载端原子覆盖旧任务；GUI 同步显示真实返航点。
            self.waypoints.replace_waypoints(
                plan.waypoints, "上位机返航组合"
            )
            # 替换列表会清除之前的进度，重新关联这次实际提交的返航请求。
            self.waypoints.queue_progress(
                ticket, len(plan.waypoints), source_id=session.source_id, lease_generation=session.lease_generation,
            )
            self._task.editor_synced(1)
        self._events.info(
            "upstream",
            f"{sequence.kind} 组合已排队 {len(plan.waypoints)} 个航点",
        )
        self._refresh()

    def _accept_sequence_ticket(self, sequence: FlightSequence, ticket: int | None) -> bool:
        """只对本轮实际排队的操作关联后续状态；被抢占的旧弹窗不再更新界面。"""
        result = self._task.submitted(sequence, ticket)
        if isinstance(result, Abort):
            self._abort_upstream_sequence(result.reason)
            if sequence.phase == "takeoff":
                self._refresh()
        return result is Submission.QUEUED

    def _drive_upstream_sequence(self, snapshot: VehicleSnapshot) -> None:
        """在每次权威快照刷新后驱动已就绪但尚未下发的阶段。"""
        if self._upstream_sequence is None:
            return
        action = self._task.advance(
            snapshot, self._availability, countdown=self._upstream_countdown is not None, now=time.monotonic(),
        )
        if isinstance(action, WaypointRequest):
            self._submit_sequence_waypoints(action)
            return
        if isinstance(action, LandingRequest):
            sequence = action.sequence
            ticket = self._land(refresh_after_queue=False, upstream=True, sequence=sequence)
            if not self._accept_sequence_ticket(sequence, ticket):
                return
            self._link_landing(action.link(ticket))
            self._refresh()
            return
        if isinstance(action, HangarCheck):
            sequence = action.sequence
            try:
                in_hangar = self._upstream.is_in_hangar(action.snapshot)
            except Exception as exc:
                self._events.warn("upstream", f"机库位置判定失败：{exc}")
                return
            action = action.resolve(in_hangar=in_hangar, mode=self._connection_mode)
            if action is Action.CLEAR_ABNORMAL:
                # TODO(异常清除): 现阶段的近原点判定只是机库证据占位；
                # 未来必须在此叠加机库硬件确认后才允许清除。
                session = self._sequence_session(sequence)
                if session is None:
                    return
                try:
                    ticket = self._ros.request_clear_abnormal(**session.confirmed_options())
                except ValueError as exc:
                    self._abort_upstream_sequence(f"未能清除异常：{exc}")
                    return
                self._task.abnormal_clear_queued(sequence, ticket)
                self._events.info("upstream", "已入库并请求清除无人机异常状态")
                return
        if isinstance(action, Complete):
            self._apply_task_notices(self._task.complete(action.reason))

    def _link_landing(self, link: LinkLanding) -> None:
        """保持重发、外部接管与组合降落的错误处理差异。"""
        try:
            self._upstream.begin_landing(link.ticket, link.command_id, origin=link.origin)
        except Exception as exc:
            reason = "降落状态重绑失败" if link.rebind else "降落状态关联失败"
            self._events.warn("upstream", f"{reason}：{exc}")
            if link.inspection:
                self._apply_task_notices(self._task.fail(reason, str(exc)))

    def _set_standby_blocked(self, blocked: bool) -> None:
        """待机投影失败时只提示，不阻断原有操作。"""
        try:
            if blocked:
                self._upstream.block_standby()
            else:
                self._upstream.release_standby()
        except Exception as exc:
            action = "锁定" if blocked else "解锁"
            self._events.warn("upstream", f"待机状态{action}失败：{exc}")

    def _apply_task_notices(self, notices: Iterator[Notice], *, snapshot: VehicleSnapshot | None = None) -> None:
        """同步逐项处理。领域层在 0D 尝试上报后才能释放原票与待机锁。"""
        for notice in notices:
            if isinstance(notice, Failure):
                self._report_inspection_failure(notice)
            elif isinstance(notice, RouteInvalidated):
                self.workspace.invalidate(notice.reason)
            elif isinstance(notice, RouteStaged):
                self.workspace.receive(notice.command, notice.route)
            elif isinstance(notice, WaypointsStopped):
                self.waypoints.set_result(notice.summary, running=False)
            elif isinstance(notice, UnresolvedCommand):
                message = f"{notice.reason}，{notice.command} 结果未知"
                self._events.warn("command", f"{message} (source_id={self._ros.source_id}, ticket={notice.ticket})")
                if notice.command == "waypoints":
                    self.waypoints.reset_progress()
                    self.waypoints.set_result(message, running=False)
            elif isinstance(notice, LinkLanding):
                self._link_landing(notice)
            elif isinstance(notice, Landed):
                sequence = notice.sequence
                delay = (
                    self._upstream.standby_policy.inspection_delay_seconds
                    if sequence.kind == "inspection"
                    else 0.0
                )
                self._task.standby_delay_read(notice, now=time.monotonic(), delay=delay)
                self._events.info(
                    "upstream", f"{sequence.kind} 已降落，待机判定将在 {delay:.1f} s 后开放",
                )
            elif isinstance(notice, SequenceEnded):
                if notice.aborted:
                    message = f"{notice.kind} 组合已终止：{notice.reason}"
                    if notice.kind == "inspection":
                        message = operator_feedback(snapshot or self._ros.snapshot(), notice.reason)
                    self._events.error(
                        "upstream", f"{message} (source_id={self._ros.source_id}, ticket={notice.ticket})"
                    )
                    self.activity_banner.set_message(message, LogLevel.ERROR)
                else:
                    self._events.info("upstream", f"{notice.kind} 组合完成：{notice.reason}")
            elif notice in (TaskSignal.BLOCK_STANDBY, TaskSignal.RELEASE_STANDBY):
                self._set_standby_blocked(notice is TaskSignal.BLOCK_STANDBY)

    def _report_inspection_failure(self, failure: Failure) -> None:
        """详细错误只写本地日志，拒绝与终止已有的整份航点清单不重复打印。"""
        context = "" if "巡检航点预检失败" in failure.detail else f"：{failure.detail}"
        self._events.warn(
            "upstream", f"巡检未完成 0D (id={failure.command.command_id}) {failure.summary}{context}"
        )
        try:
            self._upstream.report_inspection_failure(
                failure.command, failure.summary, interrupt=failure.interrupt,
            )
        except Exception as exc:
            self._events.error("upstream", f"巡检 0D 排队失败：{exc}")

    def _abort_upstream_sequence(self, reason: str) -> None:
        """如实终止组合，不伪造后续阶段成功。"""
        self._apply_task_notices(self._task.abort(reason))

    def _handle_ignored_upstream_point_fields(
        self, command: UpstreamCommand
    ) -> None:
        """02 仅暂存映射，实际发送发生在 03 起飞后的航点提交。"""
        if not command.ignored_camera_fields:
            return
        self._events.info(
            "upstream",
            "命令 02 已保存点号和 photoNo，按约定忽略 cameraAngle",
        )

    def _log_coordinate_mode_change(self, mode: str, label: str) -> None:
        """将操作者切换的手动坐标系及其输入语义写入结构化日志。"""
        detail = (
            "右摇杆增量按最新机头航向旋转到本地 ENU"
            if mode == "body"
            else "右摇杆增量沿本地 ENU 固定 X/Y 轴发送"
        )
        self._events.info(
            "operator", f"手动操纵坐标系切换为「{label}」：{detail}"
        )

    def _avoidance_backend_snapshot(self) -> AvoidanceBackendSnapshot:
        """允许旧客户端或缺失可选接口的环境照常运行 CPU 界面。"""
        reader = getattr(self._ros, "avoidance_backend_snapshot", None)
        return reader() if reader is not None else AvoidanceBackendSnapshot()

    def _can_switch_avoidance_backend(self, snapshot: VehicleSnapshot) -> bool:
        """硬件后端只在实机待机时切换，隔离会话的规划器由本轮预检固定。"""
        return bool(
            not self._simulation.restricted and self._environment_active and self._availability.waypoint_configuration
            and snapshot.onboard_available and snapshot.control_authority
            and snapshot.on_ground and not snapshot.armed and not snapshot.reboot_in_progress
            and not snapshot.controller_active and snapshot.active_mode is FlightMode.IDLE
            and snapshot.waypoint_count == 0 and not self._waypoint_running
            and self._upstream_sequence is None and not self._pending_commands
            and self._backend_switch_target is None
        )

    def _switch_avoidance_backend(self, index: int) -> None:
        """提交异步后端请求，等待机载权威状态而不提前显示 FPGA 成功。"""
        target = str(self.waypoints.backend_combo.itemData(index))
        snapshot = self._ros.snapshot()
        backend = self._avoidance_backend_snapshot()
        self.waypoints.update_backend(backend, can_switch=False, switching=None)
        if (target == backend.backend or not self._can_switch_avoidance_backend(snapshot)
                or not backend.manager_available or (target == "fpga" and not backend.available)):
            self._refresh()
            return
        self._backend_switch_target = target
        self._backend_switch_started = time.monotonic()
        self._events.info("avoidance", f"请求切换规划后端至 {target.upper()}")
        self._task.queued("avoidance_backend", self._ros.request_avoidance_backend(target))
        self._refresh()

    def _refresh_avoidance_backend(self, snapshot: VehicleSnapshot) -> None:
        """核对权威后端状态；超时或管理器离线只撤销可选切换。"""
        backend = self._avoidance_backend_snapshot()
        target = self._backend_switch_target
        if target is not None:
            if (backend.manager_available and backend.backend == target
                    and (target == "cpu" or backend.ready)):
                self._backend_switch_target = None
                self._task.discard("avoidance_backend")
            elif time.monotonic() - self._backend_switch_started >= AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS:
                self._backend_switch_target = None
                self._task.discard("avoidance_backend")
                message = f"规划后端切换确认超时；当前显示 {backend.backend.upper()}，请核对机载状态"
                self._events.warn("avoidance", message)
                self.activity_banner.set_message(message, LogLevel.WARN)
        if self.waypoints.selected_reference_generator() is WaypointReferenceGenerator.PATH_FOLLOW:
            # 路径跟随不使用规划后端，避免把可选避障模块离线显示为跟随故障。
            error = snapshot.path_follow_error()
            status = ("warn", error) if error else ("good", "路径跟随接口已确认")
            if not self._environment_active or not snapshot.onboard_available:
                status = ("unknown", "尚未确认机载路径跟随能力")
        else:
            status = avoidance_status(snapshot, backend) if self._environment_active else ("unknown", "尚未连接避障服务")
        self.waypoints.parameters_button.set_status(*status)
        self.waypoints.update_backend(
            backend,
            can_switch=backend.manager_available and self._can_switch_avoidance_backend(snapshot),
            switching=self._backend_switch_target,
        )

    def _navigation_idle(self, snapshot: VehicleSnapshot) -> bool:
        """沿用实机待机和控制权检查。"""
        return bool(
            self._connection_mode == "hardware" and self._availability.reboot_fcu
            and not self._pending_commands and self._navigation_restart.target is None
            and snapshot.on_ground and not snapshot.armed and not snapshot.controller_active
        )

    def _can_switch_navigation(self, snapshot: VehicleSnapshot) -> bool:
        """切换坐标系仍要求有效定位，同模式重启可用于恢复定位。"""
        return snapshot.local_position_valid and self._navigation_idle(snapshot)

    def _can_restart_onboard(self, snapshot: VehicleSnapshot) -> bool:
        """确认前后检查最新会话和任务状态，机载脚本还会独立复核。"""
        return (
            self._navigation_idle(snapshot)
            and snapshot.onboard_available and snapshot.connected and snapshot.control_authority
            and snapshot.navigation_frame in {"odom", "map"}
            and not snapshot.calibration_active
            and not snapshot.waypoint_count and not self._hardware_maintenance_active
            and self._upstream_countdown is None and self._waypoint_confirmation is None
        )

    def _request_navigation_restart(self, *, same_mode: bool) -> None:
        """重启与模式切换各自保留确认前后的刷新时机与门控。"""
        if same_mode:
            self._refresh()
        client = self._ros
        snapshot = client.snapshot()
        if same_mode:
            target = snapshot.navigation_frame
            allowed = self._can_restart_onboard
        else:
            target = "map" if self.navigation_switch.isChecked() else "odom"
            self.navigation_switch.setChecked(snapshot.navigation_frame == "map")
            allowed = self._can_switch_navigation
        if not allowed(snapshot):
            return
        session = self._waypoint_session(snapshot=snapshot)
        prompt = restart_prompt(target, same_mode=same_mode)
        confirmed = self._confirm_action(*prompt, critical=True) if same_mode else self._confirm_action(*prompt)
        if not confirmed:
            return
        if same_mode:
            self._refresh()
        snapshot = self._ros.snapshot()
        if (client is not self._ros or session != self._waypoint_session(snapshot=snapshot)
                or not allowed(snapshot) or (same_mode and snapshot.navigation_frame != target)):
            return
        try:
            ticket = client.request_navigation_mode(target, **session.confirmed_options())
        except ValueError as exc:
            self._events.warn("navigation", str(exc))
            self.activity_banner.set_message(str(exc), LogLevel.WARN)
            return
        self._navigation_restart.start(target, same_mode=same_mode)
        action = "重启机载服务" if same_mode else f"切换到 {target}"
        message = f"正在{action}，等待机载连接和控制权恢复…"
        self._events.warn("navigation", message)
        self.activity_banner.set_message(message, LogLevel.WARN, state="busy")
        self._task.queued("navigation_mode", ticket)
        self._refresh()

    def _refresh_navigation_restart(self, snapshot: VehicleSnapshot) -> None:
        """终态仅释放本地命令互锁，控制权依旧取自机载回读。"""
        result = self._navigation_restart.observe(snapshot)
        if result is not None:
            self._task.discard("navigation_mode")
            if result.success:
                self._events.info("navigation", result.message)
                self.activity_banner.set_message(result.message, LogLevel.INFO, state="success")
            else:
                self._events.warn("navigation", result.message)
                self.activity_banner.set_message(result.message, LogLevel.WARN)
        self.restart_onboard_button.setEnabled(self._can_restart_onboard(snapshot))
        self.navigation_switch.setChecked(snapshot.navigation_frame == "map")
        self.navigation_switch.setEnabled(self._can_switch_navigation(snapshot))

    def _refresh_navigation(self, snapshot: VehicleSnapshot) -> None:
        """Follow the actual frame and wait for restart plus lease recovery."""
        self._refresh_navigation_restart(snapshot)
        detail = snapshot.navigation_detail or ("定位已就绪" if snapshot.navigation_ready else "定位未就绪")
        label = (f"{snapshot.navigation_frame} · {'就绪' if snapshot.navigation_ready else '未就绪'}"
                 if snapshot.onboard_available else "坐标系 · 等待连接")
        if self._navigation_restart.target:
            label = "重启机载服务…" if self._navigation_restart.same_mode else f"切换 {self._navigation_restart.target}…"
        elif snapshot.onboard_available and not snapshot.local_position_valid:
            label = f"{snapshot.navigation_frame} · 等待定位"
            detail = "飞控本地定位无效"
            if snapshot.navigation_detail:
                detail += f"\n导航状态：{snapshot.navigation_detail}"
        set_text_if_changed(self.navigation_label, label)
        tip = f"任务坐标系：{snapshot.navigation_frame}\n{detail}"
        if snapshot.navigation_map:
            tip += f"\n地图：{snapshot.navigation_map}"
        tip += "\n仅实机落地、解除武装且空闲时可切换；原航点数值保持不变。"
        set_tooltip_if_changed(self.navigation_switch, tip)
        set_tooltip_if_changed(self.navigation_label, tip)
        # TODO(map-tag): Odin-Tag correction is not supported in map navigation.
        tag_supported = snapshot.navigation_frame == "odom" and not self._navigation_restart.target
        self.correction_panel_button.setEnabled(tag_supported)
        if not tag_supported:
            if self._active_page == "correction":
                self._leave_embedded_page()
            elif (view := self._page_views.get("correction")) is not None and view.isWindow() and view.isVisible():
                view.close()
        self.correction_panel_button.set_hint(
            "查看 AprilTag-Odin 校准、质量与数据链对照面板\n右键选择集成显示或独立窗口" if tag_supported
            else "map 重定位模式暂不支持 Odin-Tag 修正"
        )
        notice = (snapshot.navigation_frame, snapshot.navigation_ready, snapshot.navigation_detail)
        if snapshot.onboard_available and not self._navigation_restart.target:
            if not snapshot.navigation_ready:
                message = f"任务坐标系 {snapshot.navigation_frame} · {detail}"
                self.activity_banner.set_message(message, LogLevel.WARN)
            elif (self._last_navigation_notice is not None
                  and not self._last_navigation_notice[1]):
                self.activity_banner.set_message(
                    f"任务坐标系 {snapshot.navigation_frame} · {detail}", LogLevel.INFO
                )
            self._last_navigation_notice = notice

    def _can_reboot_fcu(self, snapshot: VehicleSnapshot, availability: UiAvailability) -> bool:
        """仅对实机维护入口追加任务互锁，不改变导航切换等共用条件。"""
        return (
            availability.reboot_fcu and not self._pending_commands
            and not snapshot.calibration_active and not snapshot.waypoint_count
            and self._waypoint_confirmation is None and self._upstream_countdown is None
            and not self._hardware_maintenance_active
        )

    def _reboot_fcu(self) -> None:
        """默认取消的危险操作确认；确认期间状态变化必须重新门控。"""
        client = self._ros
        snapshot = client.snapshot()
        if not self._can_reboot_fcu(snapshot, self._flight_availability(snapshot)):
            self._refresh()
            return
        session = self._waypoint_session(snapshot=snapshot)
        if not self._confirm_action(
            "重启机载飞控",
            "将热重启飞机飞控，控制链路会暂时中断。\n"
            "请确认飞机已落地、未解锁且无人正在操作。不会恢复此前飞行任务。",
            critical=True,
        ):
            return
        snapshot = self._ros.snapshot()
        if (client is not self._ros or session != self._waypoint_session(snapshot=snapshot)
                or not self._can_reboot_fcu(snapshot, self._flight_availability(snapshot))):
            self._refresh()
            return
        try:
            ticket = client.request_reboot_fcu(**session.confirmed_options())
        except ValueError as exc:
            self._events.warn("operator", str(exc))
            self.activity_banner.set_message(str(exc), LogLevel.WARN)
            return
        self.activity_banner.set_message(
            "正在重启机载飞控，等待恢复确认…", LogLevel.INFO, state="busy"
        )
        self._task.queued("reboot_fcu", ticket)
        self._refresh()

    def _takeoff_preflight_allowed(self, snapshot: VehicleSnapshot, owner: FlightSequence | None) -> bool:
        """按最新输入重算起飞许可，只排除当前 03 自己的组合互锁。"""
        gates = self._flight_availability(snapshot, takeoff_owner=owner)
        reason = "" if gates.takeoff else gates.flight_reason
        if snapshot.armed or snapshot.active_mode is not FlightMode.IDLE:
            reason = "当前飞行状态不允许起飞"
        if not reason and self._upstream_sequence and self._upstream_sequence.plan.tag_search:
            reason = snapshot.tag_search_error()
        if not reason:
            return True
        self._events.warn("takeoff", f"拒绝起飞：{reason}")
        self.activity_banner.set_message(reason, LogLevel.WARN)
        self._refresh()
        return False

    def _warn_waypoint_errors(self) -> None:
        """只在手动起飞且有本地列表时读取最新状态，告警不参与起飞确认。"""
        panel = self.waypoints
        points = panel.waypoints
        if not points:
            return
        errors = waypoint_errors(
            points, self._ros.snapshot(), strategy=panel.selected_strategy(),
            generator=panel.selected_reference_generator(), controller=panel.selected_tracking_controller(),
            search=panel.tag_search.isChecked(), simulation=self._connection_mode == "simulation",
            tags=self._editor_route().tags, calibration_mode=getattr(self._ros, "calibration_mode", None),
        )
        warn_waypoint_errors(errors, show_notice=self._show_notice, message_box=self._message_box)

    def _takeoff(
        self, *, refresh_after_queue: bool = True, upstream: bool = False, sequence: FlightSequence | None = None,
        submission_session: WaypointSession | None = None,
    ) -> int | None:
        """复用起飞入口；实机人工确认，上位机倒计时后执行。"""
        if self._takeoff_confirming or (sequence and sequence.phase != "takeoff"):
            return None
        client = self._ros
        snapshot, session = self._command_context(upstream=upstream)
        if submission_session is not None and session != submission_session:
            return None
        if sequence is not None and self._sequence_session(sequence, upstream=True) != session:
            return None
        if not self._takeoff_preflight_allowed(snapshot, sequence):
            return None
        altitude = self.operations.takeoff_altitude()
        inspection = sequence is not None and sequence.kind == "inspection"
        settings = self._selected_settings(inspection=inspection)
        strategy = settings.strategy
        mode = self.waypoints.mode_combo.currentText()
        simulation = self._connection_mode == "simulation"
        self._takeoff_confirming = True
        try:
            if not upstream:
                self._warn_waypoint_errors()
            search = sequence and sequence.plan.tag_search
            if not simulation and not self._confirm_action(
                "确认起飞",
                f"飞行器将尝试切换 GUIDED、武装并起飞至 {snapshot.navigation_frame} 系 Z={altitude:.1f} m。\n"
                f"本次锁定策略：{strategy.label} · {mode}，起飞后禁止修改。\n\n"
                f"{SEARCH_WARNING if search else ''}"
                "请确认螺旋桨区域无人、飞行空间安全且可随时人工接管。",
                critical=True,
                auto_execute=upstream,
            ):
                return None
        finally:
            self._takeoff_confirming = False
        if self._upstream_sequence is not sequence:
            return None
        current, current_session = self._command_context(upstream=upstream)
        reason = session.rejection(
            current_session, snapshot, current, same_client=client is self._ros,
        )
        if not reason and (
            settings != self._selected_settings(inspection=inspection) or altitude != self.operations.takeoff_altitude()
        ):
            reason = "起飞高度或航点配置已改变"
        if reason:
            message = f"已取消起飞：{reason}，请重新确认。"
            self._events.warn("takeoff", message)
            self.activity_banner.set_message(message, LogLevel.WARN)
            return None
        if not self._takeoff_preflight_allowed(current, sequence):
            return None
        if not simulation:
            # 倒计时期间可能首次收到机载标记表，须在起飞入队前复核同一巡检。
            if sequence is not None and sequence.kind == "inspection":
                if reason := self._inspection_error(sequence.plan, current):
                    self._abort_upstream_sequence(reason)
                    self.waypoints.set_result(reason, running=False)
                    self._refresh()
                    return None
            actor = "上位机倒计时结束，自动" if upstream else "操作者确认"
            self._events.warn(
                "upstream" if upstream else "operator",
                f"{actor}起飞至 {snapshot.navigation_frame} 系 Z={altitude:.1f} m",
            )
        else:
            self._events.info("operator", f"仿真模式请求起飞至 {snapshot.navigation_frame} 系 Z={altitude:.1f} m")
        try:
            ticket = client.request_takeoff(altitude, *settings, **session.confirmed_options(snapshot))
        except ValueError as exc:
            self._events.warn("takeoff", f"拒绝起飞：{exc}")
            self.activity_banner.set_message(str(exc), LogLevel.WARN)
            return None
        if not upstream:
            self._apply_task_notices(self._task.interrupt("地面站手动接管", "人工起飞"))
        self._task.queued("takeoff", ticket)
        self.activity_banner.set_message("起飞请求已发送，等待机载确认…", LogLevel.WARN, state="busy")
        if refresh_after_queue:
            self._refresh()
        return ticket

    def _land(
        self, *, refresh_after_queue: bool = True, upstream: bool = False,
        submission_session: WaypointSession | None = None, sequence: FlightSequence | None = None,
    ) -> int | None:
        """复用 LAND 入口；实机人工确认，上位机倒计时后执行。"""
        client = self._ros
        if sequence is not None:
            session = self._sequence_session(sequence)
            if session is None:
                return None
        else:
            session = submission_session or self._waypoint_session()
        self._cancel_waypoint_confirmation("已切换到降落操作")
        simulation = self._connection_mode == "simulation"
        if not simulation and not self._confirm_action(
            "确认降落",
            "飞行器将切换 LAND 并开始下降。请确认降落区安全。",
            critical=True,
            auto_execute=upstream,
        ):
            return None
        # 独立指令绑定收件站。已提交的巡检仍跟随原任务，人工降落不依赖上位机。
        if sequence is not None and sequence is not self._upstream_sequence:
            return None
        if client is not self._ros or session != self._waypoint_session(upstream=submission_session is not None):
            self._events.warn("upstream" if upstream else "operator", "降落确认期间连接会话已改变，旧指令已取消")
            return None
        if not simulation:
            actor = "上位机倒计时结束，自动" if upstream else "操作者确认"
            self._events.warn(
                "upstream" if upstream else "operator", f"{actor}发送 LAND"
            )
        else:
            self._events.info("operator", "仿真模式请求发送 LAND")
        try:
            ticket = client.request_land(**session.confirmed_options())
        except ValueError as exc:
            self._events.warn("upstream" if upstream else "operator", f"降落请求未提交：{exc}")
            self.activity_banner.set_message(str(exc), LogLevel.WARN)
            return None
        self._task.queued("land", ticket)
        self._apply_task_notices(self._task.land_queued(ticket, manual=not upstream, rebind=refresh_after_queue))
        self.activity_banner.set_message("降落请求已发送，等待机载确认…", LogLevel.WARN, state="busy")
        if refresh_after_queue:
            self._refresh()
        return ticket

    def _stick_blocked(self, snapshot: VehicleSnapshot, session: WaypointSession | None) -> str:
        """发送限于集成飞行页，保留主窗制动快捷键和既有手动许可。"""
        if not snapshot.onboard_available:
            return "离线试杆，不发送运动指令"
        if not snapshot.stick_available:
            return "未发现唯一的摇杆接收端，请核对两端接口和机载服务版本"
        if self.workspace.isWindow() or self._active_page != "flight":
            return "请将飞行控制集成到主窗口后启用操纵"
        if session is None or not session.authorized or "land" in self._pending_commands:
            return "未持权或正在结束飞行"
        if not self._availability.motion or snapshot.autopilot_mode != "GUIDED":
            return "等待允许手动操纵的 GUIDED 飞行状态"
        return ""

    def _toggle_stick_control(self, enabled: bool) -> None:
        """明确启用时绑定本次持权。关闭时只允许旧手势发出一次回中。"""
        if enabled:
            snapshot, session = self._command_context()
            reason = self._stick_blocked(snapshot, session)
            if reason or not self.operations.virtual_sticks.isVisible():
                self.operations.set_stick_availability(False, reason)
                return
            self._stick_session = session
            self._stick_first_ticket = None
        self.operations.virtual_sticks.set_live(enabled)
        if not enabled:
            self._stick_session = None
        self.operations.set_stick_availability(True)

    def _send_stick(self, axes: tuple[float, ...], start: bool) -> None:
        """一帧包含两杆。首帧接管，后续只在同一连接、持权和运动许可下续发。"""
        client, session = self._ros, self._stick_session
        if session is None:
            return
        sampled_at = time.monotonic()
        if start:
            self._cancel_waypoint_confirmation("虚拟摇杆已接管")
        snapshot, current = self._command_context()
        try:
            if client is not self._ros or current != session or self._stick_session != session:
                raise ValueError("控制会话或持权已改变，请重新启用摇杆")
            # 切页和失焦产生的最后一帧回中仍要发给原会话。
            if any(axes):
                if reason := self._stick_blocked(snapshot, current):
                    raise ValueError(reason)
                if not self.operations.virtual_sticks.hasFocus():
                    raise ValueError("摇杆已失去焦点")
            gates = self._flight_availability(snapshot)
            if not gates.motion:
                raise ValueError(gates.flight_reason)
            ticket = client.send_stick(axes, start=start, sampled_at=sampled_at, **session.confirmed_options())
        except ValueError as exc:
            self._stick_session = None
            self.operations.stick_control.setChecked(False)
            self._events.warn("operator", f"摇杆已停用：{exc}")
            self.activity_banner.set_message(str(exc), LogLevel.WARN)
            return
        if start:
            self._stick_first_ticket = ticket
            self._apply_task_notices(self._task.interrupt("地面站手动接管", "虚拟摇杆"))
        self.operations.mark_manual_command()

    def _send_motion(self, vx: float, vy: float, vz: float, yaw_rate: float) -> None:
        """发送一次速度/偏航增量，持续状态仍由机载端持有。"""
        if not self._availability.motion or not self._manual_takeover((vx, vy, vz, yaw_rate)):
            return
        self._events.debug(
            "operator",
            f"运动增量 V=({vx:+.2f},{vy:+.2f},{vz:+.2f}) yaw={yaw_rate:+.2f}",
        )
        self.activity_banner.set_message("运动意图已发送。", LogLevel.INFO)

    def _hover(self) -> None:
        """请求机载端抓取当前位置并进入悬停。"""
        if not self._availability.hover or not self._manual_takeover():
            return
        self._events.info("operator", "操作者请求悬停")
        self.activity_banner.set_message("悬停请求已发送。", LogLevel.INFO, state="busy")

    def _manual_takeover(self, motion: tuple[float, float, float, float] | None = None) -> bool:
        """关闭模态确认可能重入界面，接管只能使用按键时的授权。"""
        client = self._ros
        session = self._waypoint_session()
        action = "人工悬停" if motion is None else "手动操纵"
        self._cancel_waypoint_confirmation(f"{action}已接管")
        snapshot, current = self._command_context()
        try:
            if client is not self._ros or current != session:
                raise ValueError("控制会话或持权已改变，请重新操作")
            gates = self._flight_availability(snapshot)
            if not (gates.hover if motion is None else gates.motion):
                raise ValueError(gates.flight_reason)
            if motion is None:
                client.request_hover(**session.confirmed_options())
            else:
                client.adjust_velocity(*motion, **session.confirmed_options())
        except ValueError as exc:
            self._events.warn("operator", f"{action}未提交：{exc}")
            self.activity_banner.set_message(str(exc), LogLevel.WARN)
            return False
        self._apply_task_notices(self._task.interrupt("地面站手动接管", action))
        self.operations.mark_manual_command()
        return True

    def _selected_settings(self, *, inspection: bool = False) -> SubmissionSettings:
        """只在旧轻量仿真的 03 执行副本中把避障转为直线。"""
        strategy = self.waypoints.selected_strategy()
        if (inspection and self._connection_mode == "simulation" and not self._simulation.active
                and strategy.requires_avoidance):
            strategy = WaypointFlightStrategy.STRAIGHT
        return SubmissionSettings(
            strategy, self.waypoints.selected_reference_generator(),
            self.waypoints.selected_tracking_controller(),
        )

    def _command_context(self, *, upstream: bool = False) -> tuple[VehicleSnapshot, WaypointSession]:
        """命令输入和确认复核均从同一帧取得持权身份。"""
        client = self._ros
        snapshot, instance, generation, grant = client.command_context()
        station = self._upstream.snapshot() if upstream else None
        origin = None
        if station and station.connected:
            origin = CommandOrigin(
                station.url, station.client_no, int(self._connection_mode == "simulation"), station.temporary,
            )
        return snapshot, WaypointSession(
            client.source_id, client.domain_id,
            self._connection_mode, self._environment_active,
            origin,
            generation, grant, instance, getattr(client, "id", ""),
        )

    def _waypoint_session(
        self, *, upstream: bool = False, snapshot: VehicleSnapshot | None = None,
    ) -> WaypointSession:
        """已经用于门控的快照失权时不能补用之后获得的授权。"""
        _, session = self._command_context(upstream=upstream)
        if snapshot is not None and (
            not snapshot.control_authority or snapshot.lease_generation != session.lease_generation
        ):
            return replace(session, lease_generation=0)
        return session

    def _cancel_waypoint_confirmation(self, reason: str) -> None:
        """使嵌套事件循环的旧确认失效，接管后即使权限恢复也不能续发。"""
        pending = self._waypoint_confirmation
        if pending is None:
            return
        self._waypoint_confirmation = None
        if pending.dialog is not None:
            pending.dialog.reject()
        message = f"已取消航点提交：{reason}，请重新核对后发送。"
        self._events.warn("waypoints", message)
        self.activity_banner.set_message(message, LogLevel.WARN)

    def _check_waypoint_confirmation(
        self, snapshot: VehicleSnapshot, available: UiAvailability, session: WaypointSession | None = None,
    ) -> None:
        """刷新时捕获短暂失权，每道确认返回后再按最新快照复核一次。"""
        pending = self._waypoint_confirmation
        if pending is None:
            return
        reason = pending.intent.rejection(
            snapshot, session=session or self._waypoint_session(snapshot=snapshot),
            same_client=pending.client is self._ros,
            points=self.waypoints.waypoints, selected=self._selected_settings(), waypoint_send=available.waypoint_send,
        )
        if reason is not None:
            self._cancel_waypoint_confirmation(reason)

    def _confirm_manual_waypoints(
        self, intent: ManualConfirmation, prompts: list[tuple[str, str]],
    ) -> bool:
        """同一份列表贯穿所有人工提示，取消或失效后恢复编辑。"""
        pending = _WaypointPrompt(self._ros, intent)
        self._waypoint_confirmation = pending
        approved = False
        try:
            if prompts:
                self._lock_waypoint_editor()
            self._check_waypoint_confirmation(intent.snapshot, self._flight_availability(intent.snapshot), intent.session)
            if self._waypoint_confirmation is not pending:
                return False
            for title, body in prompts:
                if not self._confirm_action(title, body, critical=True, waypoint_confirmation=pending):
                    return False
                pending.dialog = None
                snapshot, session = self._command_context()
                self._check_waypoint_confirmation(snapshot, self._flight_availability(snapshot), session)
                if self._waypoint_confirmation is not pending:
                    return False
            approved = True
            return True
        finally:
            if self._waypoint_confirmation is pending:
                self._waypoint_confirmation = None
            if not approved:
                self._refresh()

    def _send_waypoints(
        self,
        waypoints: object,
        strategy: object | None = None,
        reference_generator: object | None = None,
        tracking_controller: object | None = None,
        photo_nos: object | None = None,
        *,
        allow_running_override: bool = False,
        refresh_after_queue: bool = True,
        local_coordinates: bool = False,
        upstream: bool = False,
        tag_search: bool = False,
        submission_session: WaypointSession | None = None,
    ) -> int | None:
        """确认组合语义后原子上传航点与三项飞行前锁定配置。"""
        client = self._ros
        snapshot, session = self._command_context(upstream=upstream)
        if submission_session is not None:
            if session != submission_session:
                self._events.warn("waypoints", "连接或持权代次已改变，已取消航点提交")
                return None
            session = submission_session
        values = tuple(waypoints)
        permitted = (
            self._availability.hover
            if allow_running_override
            else self._availability.waypoint_send
        )
        if self._waypoint_confirmation is not None:
            return None
        if not values or not permitted or (self._task.inspecting and not upstream):
            return None
        selected = (
            strategy
            if strategy is not None
            else self.waypoints.selected_strategy()
        )
        submitting_sequence = self._upstream_sequence if upstream else None
        flight_strategy = WaypointFlightStrategy.from_value(selected)
        selected_generator = (
            reference_generator
            if reference_generator is not None
            else self.waypoints.selected_reference_generator()
        )
        generator = WaypointReferenceGenerator.from_value(selected_generator)
        selected_controller = (
            tracking_controller
            if tracking_controller is not None
            else self.waypoints.selected_tracking_controller()
        )
        controller = WaypointTrackingController.from_value(selected_controller)
        generator_label = (
            WaypointReferenceGenerator.PLANNER_TRAJECTORY.label
            if flight_strategy is WaypointFlightStrategy.AVOID else generator.label
        )
        settings = SubmissionSettings(flight_strategy, generator, controller)
        if submitting_sequence and submitting_sequence.kind == "inspection":
            # 03 起飞到提交之间可能已换图，不能在新坐标系重新解释旧执行副本。
            plan = submitting_sequence.plan
            if (snapshot.navigation_frame, snapshot.navigation_map) != (plan.coordinate_frame, plan.navigation_map):
                self._events.warn("waypoints", "巡检坐标系或地图已改变，请重新下发 02")
                return None

            def read_route() -> Route:
                """执行副本决定本轮是否写 Tag；实机写入前仍由 options 复核活动表。"""
                return Route(plan.waypoints, dict(plan.route_tags))
        else:
            read_route = self._editor_route
        if reason := settings.refusal(snapshot):
            self.activity_banner.set_message(reason, LogLevel.WARN, state="warning")
            return None
        try:
            prepared = prepare_waypoints(
                values, snapshot, strategy=flight_strategy, local_coordinates=local_coordinates,
                read_search=lambda: tag_search if upstream else self.waypoints.tag_search.isChecked(),
                read_route=read_route,
                photo_nos=tuple(photo_nos) if photo_nos is not None else (),
                calibration_mode=getattr(client, "calibration_mode", None),
            )
        except ValueError as exc:
            message = f"航点提交被拒绝：{exc}"
            self.waypoints.set_result(message, running=False)
            self.activity_banner.set_message(message, LogLevel.WARN)
            self._events.warn("waypoints", message)
            return None
        values = prepared.points
        search = prepared.search
        tags = prepared.route_tags
        first = values[0]
        last = values[-1]
        prompts: list[tuple[str, str]] = []
        if not settings.recommended_pair:
            prompts.append((
                "实验组合警告",
                f"「{generator.label} + {controller.label}」不是已验证搭配；"
                "本次只保证基线以及三种连续参考 + 轨迹 PD+DOB 组合。"
                "\n\n如仍要执行，请确认已理解该组合未经调试。",
            ))
        simulation = self._connection_mode == "simulation"
        if not simulation:
            tag_note = ""
            if tags:
                tag_note = (
                    f"先用本航线的 {len(tags)} 个 Tag 替换机载 tag_pose.csv，核对成功后发送航点。"
                    "配置变更将清空旧校准窗口，航点未执行时也会保留已保存的缓存。\n\n"
                )
            elif any(p.is_calibration for p in values):
                tag_note = "本航线只有 Tag ID，将使用飞机现有的标记缓存。\n\n"
            prompts.append((
                "确认执行航点任务",
                f"即将上传并执行 {len(values)} 个 {'FCU local' if local_coordinates else snapshot.navigation_frame} 航点。\n"
                f"飞行策略：{flight_strategy.label}\n"
                f"命令生成：{generator_label}\n"
                f"跟踪控制：{controller.label}\n"
                f"首点 ({first[0]:+.1f}, {first[1]:+.1f}, {first[2]:+.1f})，"
                f"末点 ({last[0]:+.1f}, {last[1]:+.1f}, {last[2]:+.1f})。\n\n"
                f"{SEARCH_WARNING if search else ''}"
                f"{tag_note}任务执行将覆盖当前手动/悬停模式，确认继续吗？",
            ))
        if upstream:
            intent = ManualConfirmation(session, snapshot, values, settings)
            for title, body in prompts:
                if not self._confirm_action(title, body, critical=True, auto_execute=True):
                    return None
            current, current_session = self._command_context(upstream=True)
            gates = self._flight_availability(current)
            reason = intent.rejection(
                current, session=current_session, same_client=client is self._ros,
                points=values, selected=settings if allow_running_override else self._selected_settings(
                    inspection=bool(submitting_sequence and submitting_sequence.kind == "inspection"),
                ),
                waypoint_send=gates.hover if allow_running_override else gates.waypoint_send,
            )
            if reason:
                message = f"已取消航点提交：{reason}，请重新核对后发送。"
                self._events.warn("waypoints", message)
                self.activity_banner.set_message(message, LogLevel.WARN)
                return None
        elif prompts or not allow_running_override:
            # 仿真免确认时仍需按最新快照核对，不能只信上一次刷新时的按钮状态。
            intent = ManualConfirmation(session, snapshot, values, settings)
            if not self._confirm_manual_waypoints(intent, prompts):
                return None
        # 确认期间旧巡检可能已因离线或接管终止，不能再把它交给 ROS。
        if client is not self._ros or (upstream and self._upstream_sequence is not submitting_sequence):
            return None
        try:
            coordinate_options = prepared.options(
                simulation=simulation, mode=self._connection_mode,
                read_route=read_route if simulation else self._editor_route,
                manual_search=None if upstream else self.waypoints.tag_search.isChecked,
            )
            coordinate_options.update(session.confirmed_options(snapshot))
            if self._simulation.active and submitting_sequence and submitting_sequence.kind == "inspection":
                coordinate_options.update(
                    point_indexes=plan.point_indexes, command_id=plan.command_id,
                    staged_command_id=plan.staged_command_id, profile_version=plan.profile_version,
                )
            ticket = client.request_waypoints(
                values, flight_strategy, generator, controller, prepared.photo_nos,
                **coordinate_options,
            )
        except ValueError as exc:
            message = f"航点提交被拒绝：{exc}"
            self.waypoints.set_result(message, running=False)
            self.activity_banner.set_message(message, LogLevel.WARN)
            self._events.warn("waypoints", message)
            if refresh_after_queue:
                self._refresh()
            return None
        if not simulation:
            actor = "上位机倒计时结束，自动" if upstream else "操作者确认"
            self._events.warn(
                "upstream" if upstream else "operator",
                f"{actor}执行 {len(values)} 个航点（策略={flight_strategy.label}，"
                f"命令生成={generator_label}，跟踪={controller.label}，自动寻码={'开' if search else '关'}）",
            )
        else:
            self._events.info(
                "operator",
                f"仿真模式请求执行 {len(values)} 个航点"
                f"（策略={flight_strategy.label}，命令生成={generator_label}，"
                f"跟踪={controller.label}）",
            )
        self.workspace.submitted(values, local_coordinates, upstream=upstream)
        if not upstream:
            self.waypoints.tag_search.setChecked(False)
            self._apply_task_notices(self._task.interrupt("地面站手动接管", "人工下发航点"))
        self._task.queued("waypoints")
        # 新任务先清掉上一任务进度；同一任务后续 RUNNING 回报不会重置。
        self.waypoints.queue_progress(
            ticket, len(values), source_id=session.source_id, lease_generation=session.lease_generation,
        )
        self.activity_banner.set_message(
            "正在下发并核对机载 Tag，航点尚未发送。" if tags and not simulation
            else self.waypoints.QUEUE_MESSAGE, LogLevel.INFO, state="busy"
        )
        self._task.bind_waypoints(ticket)
        if refresh_after_queue:
            self._refresh()
        return ticket

    def _confirm_clear_waypoints(self) -> None:
        """避免误触清空尚未上传的任务编辑结果。"""
        count = len(self.waypoints.waypoints)
        if not count or not self._availability.waypoint_edit:
            return
        if self._confirm_action(
            "清空航点",
            f"确认删除本地列表中的 {count} 个航点吗？该操作不会取消机载任务。",
        ) and self._availability.waypoint_edit:
            self.waypoints.clear_waypoints()
            self._refresh()

    def _on_waypoints_changed(self, message: str) -> None:
        """记录编辑并更新上位机映射。内嵌画布由航线工作区同步。"""
        self._cancel_waypoint_confirmation("航点列表已更改")
        if not self._upstream_setting_route:
            self._apply_task_notices(self._task.editor_changed(message))
        # 02 和适配副本的原始点号在替换成功后重新绑定。
        self._task.editor_synced(len(self.waypoints.waypoints))
        self._events.debug("waypoint-editor", message)

    def _choose_waypoint_file(self) -> None:
        """打开单文件选择器，并把选中的受支持文件交给统一导入流程。"""
        if not self._availability.waypoint_edit:
            return
        example_directory = PROJECT_ROOT / "examples"
        initial_directory = (
            example_directory if example_directory.is_dir() else PROJECT_ROOT
        )
        selected_path, _selected_filter = QFileDialog.getOpenFileName(
            self,
            "选择航点文件",
            str(initial_directory),
            waypoint_file_dialog_filter(),
        )
        if selected_path:
            self._import_waypoint_file(Path(selected_path))

    def _import_dropped_waypoint_files(self, dropped: object) -> None:
        """接收列表拖放路径；一次只允许一个文件进入导入流程。"""
        if isinstance(dropped, (str, Path)):
            paths = (Path(dropped),)
        else:
            try:
                paths = tuple(Path(item) for item in dropped)  # type: ignore[arg-type]
            except (TypeError, ValueError):
                paths = ()
        if len(paths) != 1:
            self._show_waypoint_import_error("一次只能导入一个航点文件")
            return
        self._import_waypoint_file(paths[0])

    def _import_waypoint_file(self, path: Path) -> None:
        """完整解析后默认取消地确认，确认成功才原子替换当前列表。"""
        if not self._availability.waypoint_edit:
            self._show_waypoint_import_error(
                "当前航点列表不可编辑，请先启动仿真或连接机载服务"
            )
            return
        try:
            route = load_route_file(path)
        except WaypointImportError as exc:
            self._show_waypoint_import_error(str(exc))
            return

        imported = route.waypoints
        existing_count = len(self.waypoints.waypoints)
        missing = {p.calibration_tag_id for p in imported if p.is_calibration} - route.tags.keys()
        tag_summary = f"{len(route.tags)} 个 Tag 配置"
        if missing:
            tag_summary += f"，另有 {len(missing)} 个校准 Tag 仅含 ID"
        source_label = path.name or str(path)
        frame = self._ros.snapshot().navigation_frame
        coordinate_description = "绝对本地 ENU" if frame == "odom" else "地图全局"
        if not self._confirm_action(
            "从文件导入航点",
            f"已从 {source_label} 读取 {len(imported)} 个航点"
            f"（单次上限 {MAX_WAYPOINT_COUNT} 个）。\n"
            f"X/Y/Z 将按 {frame} 任务坐标（{coordinate_description}，米）导入，Yaw 按角度读取。\n\n"
            f"航线含 {tag_summary}。导入不会写入机载标记表。\n"
            f"继续将清空并替换当前列表中的 {existing_count} 个航点及其 Tag 配置。"
            "该操作不会取消已发送到机载端的任务。",
        ):
            self._events.debug(
                "waypoint-import", f"操作者取消从 {source_label} 导入航点"
            )
            return
        # 模态确认期间安全状态仍可能变化，替换前再次执行编辑门检查。
        if not self._availability.waypoint_edit:
            self._show_waypoint_import_error("航点编辑已被锁定，本次未替换列表")
            return

        self.waypoints.replace_waypoints(imported, source_label, tags=route.tags)
        if self.workspace.pages.currentIndex() in (0, 3):
            self.preview.canvas.fit_new_route()
        self._events.info(
            "waypoint-import",
            f"已从 {source_label} 导入 {len(imported)} 个 {self._ros.snapshot().navigation_frame} 航点，"
            f"替换原列表 {existing_count} 个航点",
        )
        self.activity_banner.set_message(
            f"已导入 {len(imported)} 个航点，{tag_summary}。", LogLevel.INFO
        )
        self._refresh()

    def _show_waypoint_import_error(self, message: str) -> None:
        """统一记录并显示不会改变现有列表的导入失败。"""
        self._events.warn("waypoint-import", f"航点导入失败：{message}")
        self.activity_banner.set_message(f"航点导入失败：{message}", LogLevel.WARN)
        self._show_notice("航点导入失败", message, QMessageBox.Icon.Warning)

    def _choose_waypoint_export_file(self) -> None:
        """让操作者选择 CSV 保存位置，并导出地面站当前列表快照。"""
        route = self.waypoints.route
        waypoints = route.waypoints
        if not waypoints:
            return
        initial_path = PROJECT_ROOT / default_waypoint_export_path()
        try:
            initial_path.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self._show_waypoint_export_error(f"无法创建默认导出目录：{exc}")
            return
        selected_path, _selected_filter = QFileDialog.getSaveFileName(
            self,
            "导出航点到文件",
            str(initial_path),
            waypoint_export_dialog_filter(),
            # 保存器补全 .csv 后再确认实际目标，避免漏问或重复询问。
            options=QFileDialog.Option.DontConfirmOverwrite,
        )
        if not selected_path:
            return
        try:
            destination = save_waypoint_file(
                selected_path, waypoints, tags=route.tags,
                confirm_overwrite=lambda path: self._confirm_action(
                    "确认覆盖航点文件", f"文件已存在，是否覆盖？\n{path}"
                ),
            )
        except WaypointExportCancelled:
            return
        except WaypointExportError as exc:
            self._show_waypoint_export_error(str(exc))
            return
        summary = f"{len(waypoints)} 个航点、{len(route.tags)} 个 Tag 配置"
        message = f"已将 {summary}导出到 {destination}"
        self._events.info("waypoint-export", message)
        self.activity_banner.set_message(
            f"已导出 {summary}。", LogLevel.INFO
        )

    def _show_waypoint_export_error(self, message: str) -> None:
        """统一记录并显示不影响当前列表的导出失败。"""
        self._events.warn("waypoint-export", f"航点导出失败：{message}")
        self.activity_banner.set_message(f"航点导出失败：{message}", LogLevel.WARN)
        self._show_notice("航点导出失败", message, QMessageBox.Icon.Warning)

    # ---- 周期刷新与结果 ----

    def _flight_availability(
        self, snapshot: VehicleSnapshot, *, takeoff_owner: FlightSequence | None = None,
        inspection_strategy: WaypointFlightStrategy | None = None,
    ) -> UiAvailability:
        """显示与确认后复核共用同一套可用性判据。"""
        busy = (
            self._workflow.state.locked
            or self._navigation_restart.target is not None
            or self._backend_switch_target is not None
            or self._cleanup_thread is not None
            or bool(getattr(self._environment, "busy", False))
        )
        # 03 已拥有完整航点副本，编辑器的空表或下轮草稿不参与本轮提交许可。
        plan = self._upstream_sequence.plan if self._task.inspecting else None
        if inspection_strategy is None:
            inspection_strategy = self.waypoints.selected_strategy()
        gates = derive_availability(
            snapshot,
            ros_ready=bool(self._ros.ready),
            busy=busy,
            closing=self._shutting_down,
            environment_active=self._environment_active,
            connection_mode=self._connection_mode,
            pending_mode=self._workflow.state.pending_mode,
            connection_recovery_pending=self._workflow.state.recovery_pending,
            waypoint_count=len(plan.waypoints if plan else self.waypoints.waypoints),
            waypoint_running=self._waypoint_running,
            flight_sequence_active=(
                self._upstream_sequence is not None and self._upstream_sequence is not takeoff_owner
            ),
            selected_strategy=plan.strategy if plan else inspection_strategy,
            takeoff_altitude=self.operations.takeoff_altitude(),
        )
        # 起飞入队后配置已经随请求发出，不能在解锁状态回传前再改动。
        if gates.waypoint_configuration and "takeoff" in self._pending_commands:
            gates = replace(gates, waypoint_configuration=False)
        # 03 使用已确认的执行副本。路径能力缺失只阻止起飞和航点上传。
        generator = plan.reference_generator if plan else self.waypoints.selected_reference_generator()
        if (
            generator == WaypointReferenceGenerator.PATH_FOLLOW
            and (gates.takeoff or gates.waypoint_send)
            and (reason := snapshot.path_follow_error())
        ):
            return replace(gates, takeoff=False, waypoint_send=False, flight_reason=reason)
        # 01 和 03 都要复用人工按钮的未决起飞互锁，包括没有 UUID 的旧工具。
        if gates.takeoff and (self._takeoff_confirming or "takeoff" in self._pending_commands):
            return replace(gates, takeoff=False, flight_reason="起飞请求尚未终结")
        return gates

    def _refresh(self, *, admitting_inspection: bool = False) -> None:
        """统一刷新快照、按钮状态、命令结果和日志，不跨线程触碰 Qt。"""
        snapshot = self._ros.snapshot()
        self._workflow.observe(snapshot)
        try:
            upstream = self._upstream.snapshot()
            upstream_connected = bool(upstream.connected)
        except Exception as exc:
            # 无法确认连接即按断线处理，飞行动作保持故障关闭。
            upstream_connected = False
            upstream = None
            self._events.warn("upstream", f"读取上位机连接状态失败：{exc}")
        self._refresh_module_status(upstream, snapshot)
        self._update_status_badges(snapshot)
        self.operations.update_snapshot(snapshot, self._connection_mode)
        self.waypoints.update_current_pose(snapshot)
        self._consume_video_results()
        self._consume_results(snapshot)
        closing_session = self._shutting_down or self._cleanup_thread is not None or bool(self._simulation.pending)
        session = self._waypoint_session(snapshot=snapshot) if self._environment_active and not closing_session else None
        # 03 已被接收时，由本次提交复核按 03 结算，避免抢先把同一轮错误记在 02。
        if not closing_session and not (admitting_inspection and not self._task.inspecting):
            self._apply_task_notices(self._task.observe(snapshot, session=session), snapshot=snapshot)
        selected = self.waypoints.selected_strategy()
        preserve = (
            self._task.inspecting and selected.requires_avoidance
            and self._connection_mode == "simulation" and not self._simulation.active
            and self._upstream_sequence.plan.strategy == snapshot.flight_strategy == WaypointFlightStrategy.STRAIGHT
        )
        self.waypoints.update_progress(snapshot, preserve_strategy=preserve)
        if selected != self.waypoints.selected_strategy():
            self.activity_banner.set_message(
                f"本地选择{selected.label}，已同步机载锁定策略「{self.waypoints.selected_strategy().label}」",
                LogLevel.WARN, state="warning",
            )

        cleanup_active = self._cleanup_thread is not None
        self._availability = self._flight_availability(snapshot)
        stick_reason = self._stick_blocked(snapshot, session)
        if self._stick_session is not None and (session != self._stick_session or stick_reason):
            self._stick_session = None  # 旧杆量及回中都不能转交新会话。
            self.operations.stick_control.setChecked(False)
        self.operations.set_stick_availability(not stick_reason, stick_reason)
        self._check_waypoint_confirmation(snapshot, self._availability)
        self.reboot_fcu_button.setEnabled(self._can_reboot_fcu(snapshot, self._availability))
        route_locked = self._task.inspecting or self._waypoint_confirmation is not None
        if route_locked:
            # 仅锁定编辑和手动提交，组合序列仍使用原有 waypoint_send 判据。
            self._availability = replace(
                self._availability, waypoint_edit=False, waypoint_configuration=False
            )
        voltage_reason = takeoff_voltage_reason(snapshot, self._connection_mode)
        if voltage_reason and not self._low_voltage_takeoff_blocked:
            self._events.warn("takeoff", voltage_reason)
        self._low_voltage_takeoff_blocked = bool(voltage_reason)
        render_key = (
            self._workflow.operation,
            self._simulation.restricted,
            self._availability,
            route_locked,
            self._shutting_down,
            self._communication_busy,
            self._communication_cancel_pending,
            cleanup_active,
            self._pending_commands,
        )
        if render_key != self._last_availability_render_key:
            self.operations.apply_availability(
                self._availability,
                closing=self._shutting_down,
                communication_running=self._communication_busy,
                communication_cancel_pending=self._communication_cancel_pending,
            )
            self.exit_button.setEnabled(not self._shutting_down)
            self.waypoints.apply_availability(self._availability, inspection_locked=route_locked)
            if cleanup_active:
                self.operations.stop_simulation_button.setEnabled(False)
                self.operations.disconnect_hardware_button.setEnabled(False)
            # 起飞仍严格防重入；LAND 必须能在前一请求未终结时幂等重发。
            if "takeoff" in self._pending_commands:
                self.operations.takeoff_button.setEnabled(False)
                self.operations.takeoff_button.setToolTip("起飞请求尚未终结")
            elif not self._availability.takeoff and snapshot.armed:
                self.operations.takeoff_button.setToolTip("飞行器已武装")
            if self._availability.land:
                self.operations.land_button.setToolTip("请求 LAND，待回执时仍可重发")
            self._last_availability_render_key = render_key

        self._sync_shortcut_focus(None, QApplication.focusWidget())
        self._refresh_navigation(snapshot)
        self.preflight.refresh(snapshot, self._availability, connection_note=self._connection_note)
        self._refresh_avoidance_backend(snapshot)
        self._simulation.refresh()
        if not closing_session:
            self._drive_upstream_sequence(snapshot)
        self._handle_vehicle_abnormal(
            snapshot, upstream_connected=upstream_connected
        )

        try:
            live = self._environment_active and not (cleanup_active or self._shutting_down or self._simulation.pending)
            sequence = self._upstream_sequence
            low_power_return_required = self._upstream.observe_vehicle(
                snapshot,
                self._connection_mode if live else "",
                can_takeoff=self._availability.takeoff,
                session=session if live else None,
                sample_files=sequence.plan.sample_files if sequence else None,
            )
            if (
                not upstream_connected
                or self._connection_mode != "hardware"
                or not snapshot.armed
            ):
                self._hardware_low_power_notice_latched = False
            if (
                low_power_return_required
                and upstream_connected
                and self._connection_mode == "hardware"
            ):
                if not self._hardware_low_power_notice_latched:
                    message = (
                        "检测到实机低电量；当前仅提示地面站，"
                        "未执行自动返航或降落"
                    )
                    self._events.warn("upstream", message)
                    self.activity_banner.set_message(message, LogLevel.WARN)
                    self._hardware_low_power_notice_latched = True
                # TODO(实机低电量返航): 完善实机阈值、接管和返航降落策略后实现。
                pass  # noqa: PIE790 - 用户要求显式保留空实现。
        except Exception as exc:
            # 通讯插件任何故障都不得中断 10 Hz 原地面站刷新。
            self._events.warn("upstream", f"状态投影异常：{exc}")

        if self._ros.error and self._ros.error != self._last_ros_error:
            self._last_ros_error = self._ros.error
            self.activity_banner.set_message(
                f"ROS 2 客户端错误：{self._ros.error}", LogLevel.ERROR
            )
        sequence = self._upstream_sequence
        self.workspace.update_status(snapshot, self._waypoint_running, sequence.progress if sequence else None)
        self._refresh_flight_header(snapshot, voltage_reason)
        animated = self.station_identity.mode != "none" or any(
            button.tone in ("warn", "bad") for button in self._module_buttons
        )
        if animated and not self._indicator_timer.isActive():
            self._indicator_timer.start()
        elif not animated and self._indicator_timer.isActive():
            self._indicator_timer.stop()
        details = self.operations.engineering_panel
        odin = self.preview.update_snapshot(
            snapshot,
            self._connection_mode if self._environment_active and not self._navigation_restart.target else "none",
            getattr(self._ros, "domain_id", None),
            odin=details.isVisible(),
        )
        details.update_odin(odin, simulation=self._connection_mode == "simulation")
        self.log_panel.poll()
        source_id = getattr(self._ros, "source_id", "--")
        status_message = f"接口 {INTERFACE_VERSION} · source_id={source_id}"
        set_text_if_changed(self.interface_label, status_message)
        set_tooltip_if_changed(self.interface_label, status_message)

    def _consume_results(self, snapshot: VehicleSnapshot | None = None) -> None:
        """增量显示可靠命令结果；日志等级已由 ROS 源端同步生成。"""
        cursor = self._last_result_sequence
        gap, results = reconcile_gap(
            cursor, self._ros.results_after(cursor), self._task.pending_tickets,
            getattr(self._ros, "wait_for_result", None),
        )
        if gap:
            self._events.warn("command", f"命令结果增量缺失 {gap.start}–{gap.stop - 1}，未查到的票仍待确认")
        for result in results:
            current = self._task.receive(result)
            if result.command == "stick":
                # 连续杆量通过盘面反馈。拒绝时退出发送，旧手势的回执不打断新手势。
                if (not result.success and self._stick_first_ticket is not None
                        and result.ticket >= self._stick_first_ticket):
                    self._stick_first_ticket = None
                    self.operations.stick_control.setChecked(False)
                    self.activity_banner.set_message(result.message, LogLevel.ERROR, state="error")
                continue
            if current and result.command == "navigation_mode" and result.final and not result.success:
                self._navigation_restart.clear()
            if current and result.command == "avoidance_backend" and result.final and not result.success:
                self._backend_switch_target = None
            level = LogLevel.INFO if result.success else LogLevel.ERROR if result.final else LogLevel.WARN
            # 常规航点推进由同一帧的目标、校准和避障状态显示，避免旧回执遮住实时阶段。
            advancing = result.command == "waypoints" and not result.final and result.success
            if current and not advancing:
                message = result.message
                if not result.success:
                    state = "error" if result.final else "warning"
                    if not result.final and self._task.inspecting and result.ticket == self._upstream_sequence.ticket:
                        message = operator_feedback(snapshot or self._ros.snapshot(), message, pending=True)
                else:
                    state = "busy" if not result.final or result.command == "navigation_mode" else "success"
                self.activity_banner.set_message(message, level, state=state)
            try:
                self._upstream.observe_result(result)
            except Exception as exc:
                self._events.warn("upstream", f"命令结果投影异常：{exc}")
            self._apply_task_notices(self._task.sequence_result(result), snapshot=snapshot)
            if result.command == "waypoints" and current:
                running = not result.final
                if result.final:
                    completed_current_task = self._task.finish_waypoints(result.ticket)
                    if result.success and completed_current_task:
                        self.waypoints.complete_progress(
                            result.waypoint_index, result.waypoint_count
                        )
                    elif not result.success:
                        self.waypoints.fail_progress(result.message)
                self.waypoints.set_result(
                    result.message, running=running, completed=result.final and result.success,
                )

    def _animate_indicators(self) -> None:
        """与遥测刷新解耦，最小化时不请求重绘。"""
        if not self.isVisible() or self.isMinimized():
            return
        if self.station_identity.mode != "none":
            self.station_identity.update(6, 4, 28, 24)
        for button in self._module_buttons:
            if button.isVisible() and button.tone in ("warn", "bad"):
                button.update()

    def _refresh_module_status(self, upstream, snapshot: VehicleSnapshot) -> None:
        """仅消费现成快照，文件管理与 WS 连接独立。"""
        if upstream is None:
            self.upstream_panel_button.set_status("unknown", "无法读取上位机状态")
            self.file_manager_button.set_status("unknown", "无法读取媒体目录状态")
        else:
            self.upstream_panel_button.set_status(
                connection_status(upstream), f"WS {upstream.state}\n{self._upstream_activity.tooltip(upstream)}"
            )
            if upstream.media_error is None:
                self.file_manager_button.set_status("unknown", "等待地面媒体目录")
            elif upstream.media_error:
                self.file_manager_button.set_status("bad" if upstream.media_failures >= 2 else "warn", upstream.media_error)
            else:
                self.file_manager_button.set_status("good", "地面媒体目录可读")
        status = calibration_status(snapshot) if self._environment_active else ("unknown", "尚未连接校准服务")
        self.correction_panel_button.set_status(*status)

    def _consume_video_results(self) -> None:
        """把独立视频状态与截图事件投影到上位机，不参与飞行按钮门控。"""
        if self._simulation.active:
            for capture in self._ros.take_captures():
                try:
                    self._upstream.observe_simulation_capture(capture)
                except Exception as exc:  # noqa: BLE001 - 媒体投影故障不能中断飞行页刷新。
                    self._events.warn("upstream", f"隔离抓拍投影异常 · {exc}")
            return
        video_snapshot = getattr(self._ros, "video_snapshot", None)
        observe_status = getattr(self._upstream, "observe_video_status", None)
        video = None
        if callable(video_snapshot):
            try:
                video = video_snapshot()
                if callable(observe_status):
                    observe_status(video)
            except Exception as exc:
                self._events.warn("upstream", f"视频状态投影异常：{exc}")
        self.camera_panel_button.set_status(*video_status(video if self._environment_active else None))

        results_after = getattr(self._ros, "video_capture_results_after", None)
        observe_capture = getattr(self._upstream, "observe_video_capture", None)
        if not callable(results_after) or not callable(observe_capture):
            return
        try:
            events = results_after(self._workflow.source.capture_cursor)
        except Exception as exc:
            self._events.warn("upstream", f"读取视频截图结果失败：{exc}")
            return
        for event in events:
            self._workflow.source.capture_cursor = max(
                self._workflow.source.capture_cursor,
                int(getattr(event, "event_sequence", 0)),
            )
            try:
                observe_capture(event)
            except Exception as exc:
                self._events.warn("upstream", f"截图结果投影异常：{exc}")

    @staticmethod
    def _flight_warning(snapshot: VehicleSnapshot) -> tuple[str, str]:
        """综合当前故障与机载保护模式，返回常驻短提示和完整保护原因。"""
        if not snapshot.onboard_available:
            return "", ""
        # 普通 LAND 会清除保护原因，但解除武装后快照可能仍带上一次的原因。
        landing = snapshot.armed and snapshot.active_mode is FlightMode.LAND
        holding = snapshot.armed and snapshot.active_mode is FlightMode.FAILSAFE
        cause = snapshot.failsafe_reason.strip() if landing or holding else ""
        if not snapshot.connected and not cause:
            return "", ""

        issues = []
        if cause:
            # 保护原因始终置前。仅压缩已知文案，不由字符串推断是否进入保护。
            issues.append({
                "检测到多个姿态 setpoint 发布者": "姿态发布冲突",
                "飞控状态遥测超时或连接中断": "飞控遥测中断",
                "GUID_OPTIONS bit 3 校验失效": "推力未验证",
                "本地位置或速度遥测无效/超时": "定位失效",
                "地面站控制租约超时，悬停等待期结束": "控制租约超时",
            }.get(cause, cause))
        if snapshot.setpoint_conflict:
            issues.append("姿态发布冲突")
        if not snapshot.local_position_valid:
            issues.append("定位失效" if snapshot.armed else "定位未就绪")
        elif not snapshot.navigation_ready:
            frame = "地图" if snapshot.navigation_frame == "map" else ""
            issues.append(frame + ("定位失效" if snapshot.armed else "定位未就绪"))
        if snapshot.armed and not snapshot.thrust_mode_verified:
            issues.append("推力未验证")
        if not issues and not holding:
            return "", ""

        if landing and cause:
            title = "保护降落"
        elif holding:
            title = "保护悬停"
        elif not snapshot.armed:
            title = "不可起飞"
        else:
            title = "降落" if landing else "已武装"
        if not snapshot.connected:
            issues.append("飞控离线")
        elif not snapshot.control_authority:
            issues.append("无控制权")
        # 触发保护的原因可能也是当前故障，合并重复项。
        detail = "、".join(dict.fromkeys(issues))
        return (f"{title} · {detail}" if detail else title), cause

    def _refresh_flight_header(self, snapshot: VehicleSnapshot, voltage_reason: str) -> None:
        """优先显示保护和链路问题，任务目标与表格取自同一次快照。"""
        ready = self.operations.takeoff_button.isEnabled()
        reason = self._availability.flight_reason
        warning, cause = self._flight_warning(snapshot)
        detail = ""
        target = self.workspace.target_status
        if ready:
            text, tone = "可起飞", "good"
        elif snapshot.endpoint_conflict:
            text, tone = "不可起飞 · 发布者冲突", "bad"
        elif self._shutting_down:
            text, tone = "正在退出", "neutral"
        elif not self._environment_active and not self._workflow_busy:
            text, tone = "未连接 · 暂不可起飞", "neutral"
        elif warning:
            text = warning
            tone = "bad" if snapshot.armed or snapshot.setpoint_conflict else "warn"
            reason = cause or reason
        elif not snapshot.onboard_available or not snapshot.connected:
            if self._waypoint_running or snapshot.armed:
                text = "机载连接中断" if not snapshot.onboard_available else "飞控连接中断"
                tone = "bad"
                if self._waypoint_running:
                    detail = "当前目标未知，保留上次确认的进度"
            else:
                text, tone = f"不可起飞 · {reason}", "warn"
        elif not snapshot.control_authority:
            if self._waypoint_running or snapshot.armed:
                text, tone = "无控制权", "warn"
                if self._waypoint_running:
                    detail = "保留上次确认的进度"
            else:
                text, tone = f"不可起飞 · {reason}", "warn"
        elif snapshot.vehicle_abnormal:
            text = snapshot.vehicle_abnormal_reason or "飞行器异常"
            tone = "bad"
        elif "takeoff" in self._pending_commands:
            text, tone = "等待起飞回执", "warn"
        elif snapshot.armed and snapshot.flight_strategy not in tuple(WaypointFlightStrategy):
            text, tone = f"未知机载策略 {snapshot.flight_strategy}，请核对接口版本", "warn"
        elif (snapshot.active_mode is FlightMode.WAYPOINT and snapshot.tag_search_phase in SEARCH_PHASES
              and target != "等待中"):
            text = SEARCH_PHASES[snapshot.tag_search_phase]
            tone = search_tone(snapshot.tag_search_phase)
            detail = f"航点 {snapshot.waypoint_index} / {snapshot.waypoint_count}"
            if snapshot.tag_search_id >= 0:
                detail += f" · Tag {snapshot.tag_search_id}"
        elif target:
            position = f"航点 {snapshot.waypoint_index} / {snapshot.waypoint_count}"
            if target == "等待中":
                text, tone = ("避障超时降落", "bad") if snapshot.avoidance_state == 4 else ("避障等待中", "warn")
                detail = position
                if snapshot.avoidance_state != 4:
                    detail += f" · {snapshot.avoidance_detail or '等待可行路线'}"
            elif target == "校准中":
                text, tone = "到点校准中", "active"
                tag = self.workspace.target_tag
                detail = position if tag is None else f"{position} · Tag {tag}"
            else:
                text, tone = "航点执行中", "active"
                detail = f"正在前往{position}"
        elif snapshot.armed:
            text = f"已武装 · {snapshot.active_mode.value}"
            tone = "active"
        elif snapshot.reboot_in_progress:
            text, tone = "飞控重启中", "warn"
        elif snapshot.active_mode is not FlightMode.IDLE:
            text, tone = f"未待机 · {snapshot.active_mode.value}", "warn"
        else:
            text, tone = f"不可起飞 · {reason}", "warn"
        if (snapshot.armed and snapshot.onboard_available and not snapshot.endpoint_conflict
                and snapshot.flight_strategy in tuple(WaypointFlightStrategy)
                and snapshot.flight_strategy != self.waypoints.selected_strategy() and (target or tone == "active")):
            actual = WaypointFlightStrategy(snapshot.flight_strategy).label
            detail = " · ".join(filter(None, (detail, f"策略不一致，机载为「{actual}」")))
            if tone == "active":
                tone = "warn"
        # 电压与定位等问题可能同时存在。随快照撤销低压提示，不在恢复后残留拒绝原因。
        if (voltage_reason and voltage_reason not in text and self._environment_active
                and snapshot.onboard_available and not snapshot.endpoint_conflict):
            detail = " · ".join(filter(None, (detail, voltage_reason)))
            if tone != "bad":
                tone = "warn"
        self.activity_banner.set_status(text, tone, reason, detail)

    def _update_status_badges(self, snapshot: VehicleSnapshot) -> None:
        """把权威快照压缩成四个可快速扫描的状态卡。"""
        # 未收到可信的机载快照时只列出已知链路状态，避免用空值填充详情。
        available = snapshot.onboard_available and not snapshot.endpoint_conflict
        self.aircraft_badge.setVisible(available)
        self.mode_badge.setVisible(available)
        self.control_badge.setVisible(available)
        self.navigation_label.setVisible(available or bool(self._navigation_restart.target))
        if snapshot.endpoint_conflict:
            self.link_badge.set_status("多个机载发布者", "bad")
        elif self._ros.error:
            self.link_badge.set_status("ROS ERROR", "bad", self._ros.error)
        elif snapshot.onboard_available and snapshot.control_authority:
            self.link_badge.set_status(
                "已取得控制权",
                "good",
                f"接口 {snapshot.interface_version}；租约持有者 {snapshot.lease_owner}",
            )
        elif snapshot.onboard_available:
            self.link_badge.set_status(
                "在线 · 无控制权",
                "warn",
                f"租约持有者：{snapshot.lease_owner or '无'}",
            )
        elif self._ros.ready:
            self.link_badge.set_status("等待机载", "warn")
        else:
            self.link_badge.set_status("ROS IDLE", "neutral", "首次连接操作时启动")

        if not snapshot.onboard_available:
            self.aircraft_badge.set_status("飞控未知", "neutral")
        elif not snapshot.connected:
            self.aircraft_badge.set_status("飞控离线", "neutral")
        elif snapshot.armed:
            self.aircraft_badge.set_status(
                "已武装", "bad", f"ArduPilot 模式：{snapshot.autopilot_mode or '--'}"
            )
        else:
            self.aircraft_badge.set_status(
                "未武装",
                "good",
                f"ArduPilot 模式：{snapshot.autopilot_mode or '--'}",
            )

        if not snapshot.onboard_available:
            self.mode_badge.set_status("--", "neutral", "等待机载状态")
        elif snapshot.vehicle_abnormal:
            self.mode_badge.set_status(
                "无人机状态异常",
                "bad",
                snapshot.vehicle_abnormal_reason
                or f"航点稳定判定失败 {snapshot.waypoint_arrival_failure_count} 次",
            )
        else:
            mode_tone = (
                "bad"
                if snapshot.active_mode is FlightMode.FAILSAFE
                else "accent"
                if snapshot.active_mode is not FlightMode.IDLE
                else "neutral"
            )
            self.mode_badge.set_status(
                snapshot.active_mode.value,
                mode_tone,
                snapshot.status_message or snapshot.failsafe_reason,
            )

        if snapshot.setpoint_conflict:
            self.control_badge.set_status("姿态发布冲突", "bad")
        elif snapshot.onboard_available and not snapshot.navigation_ready:
            self.control_badge.set_status(
                f"{snapshot.navigation_frame} 定位未就绪", "warn", snapshot.navigation_detail
            )
        elif snapshot.onboard_available and not snapshot.local_position_valid:
            self.control_badge.set_status("位置无效", "bad")
        elif snapshot.onboard_available and not snapshot.thrust_mode_verified:
            self.control_badge.set_status("推力未验证", "warn")
        elif snapshot.onboard_available and snapshot.controller_active:
            self.control_badge.set_status(
                "运行中",
                "good",
                f"{snapshot.control_rate_hz:.2f} Hz；最大抖动 {snapshot.max_jitter_ms:.3f} ms；"
                f"超期 {snapshot.deadline_miss_count} 次；"
                f"hover throttle {snapshot.hover_throttle:.3f}",
            )
        else:
            self.control_badge.set_status("空闲" if snapshot.onboard_available else "--", "neutral")

        names = {
            "none": "未连接",
            "simulation": "SITL 仿真",
            "hardware": "已连实机",
        }
        label = names[self._connection_mode]
        if self._simulation.active:
            label = self._simulation.label
        if self._connection_mode == "hardware":
            if not snapshot.onboard_available:
                label = "实机失联"
            elif not snapshot.connected:
                label = "已连机载"
        if self._communication_busy:
            label = "检测中"
        elif self._workflow.state.pending_mode != "none" and self._workflow_busy and not self._hardware_maintenance_active:
            label = "仿真启动中" if self._workflow.state.pending_mode == "simulation" else "实机连接中"
        elif self._cleanup_thread is not None:
            label = "清理中"
        if set_text_if_changed(self.connection_label, label):
            # QMenuBar 缓存角部尺寸，文字变化时重新分配菜单空间。
            self.menuBar().setCornerWidget(self.nav_left, Qt.Corner.TopLeftCorner)
        if self.connection_label.property("environment") != self._connection_mode:
            self._apply_environment_theme(self._connection_mode)

    def _apply_environment_theme(self, mode: str) -> None:
        """只按已建立的会话着色，重连期间保留实机色。"""
        self.station_identity.set_mode(mode)
        self.preview.canvas.set_environment(mode)

    # ---- 快捷键与对话框 ----

    def _focus_is_input(self) -> bool:
        """预览、输入、日志或按钮聚焦时不把按键解释为飞行命令。"""
        focus = QApplication.focusWidget()
        if (self.preflight.isVisible() or focus is self.preview.canvas
                or QApplication.activeModalWidget() or QApplication.activePopupWidget()):
            return True
        return isinstance(
            focus,
            (
                QLineEdit,
                QAbstractSpinBox,
                QComboBox,
                QTextEdit,
                QPlainTextEdit,
                QAbstractButton,
                QAbstractItemView,
            ),
        )

    def _shortcut_motion(self, name: str) -> None:
        """仅在非输入焦点且对应按钮可用时触发统一摇杆入口。"""
        if (
            self._active_page != "flight" or self._focus_is_input()
            or not self.operations.motion_buttons[name].isEnabled()
        ):
            return
        self.operations.trigger_motion(name)

    def _shortcut_hover(self) -> None:
        """Space 只在非输入焦点且悬停可用时生效。"""
        if self._active_page != "flight" or self._focus_is_input():
            return
        self.operations.virtual_sticks.reset()
        if self.operations.hover_button.isEnabled():
            self._hover()

    def _confirm_action(
        self, title: str, message: str, critical: bool = False,
        *, auto_execute: bool = False,
        waypoint_confirmation: _WaypointPrompt | None = None,
    ) -> bool:
        """人工操作默认取消；上位机操作改用可取消的自动倒计时。"""
        if auto_execute:
            return self._countdown_action(title, message, critical)
        dialog = self._message_box(
            title,
            message,
            QMessageBox.Icon.Critical if critical else QMessageBox.Icon.Warning,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        yes_button = dialog.button(QMessageBox.StandardButton.Yes)
        if yes_button is not None:
            yes_button.setText("确认执行")
        cancel_button = dialog.button(QMessageBox.StandardButton.Cancel)
        if cancel_button is not None:
            cancel_button.setText("取消")
        if waypoint_confirmation is not None:
            waypoint_confirmation.dialog = dialog
        return dialog.exec() == QMessageBox.StandardButton.Yes

    def _countdown_action(self, title: str, message: str, critical: bool) -> bool:
        """用 Qt 定时器等待三秒，仅超时允许执行；取消或关闭均终止。"""
        dialog = self._message_box(
            title.replace("确认", "") + " · 上位机倒计时",
            message,
            QMessageBox.Icon.Critical if critical else QMessageBox.Icon.Warning,
            QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        dialog.button(QMessageBox.StandardButton.Cancel).setText("取消")
        dialog.setInformativeText(
            f"上位机命令将在 {self._UPSTREAM_COUNTDOWN_SECONDS} 秒后自动执行。人工接管请先取消倒计时。"
        )
        countdown_label = dialog.findChild(QLabel, "qt_msgbox_informativelabel")
        deadline = time.monotonic() + self._UPSTREAM_COUNTDOWN_SECONDS
        timer = QTimer(dialog)
        timer.setInterval(self._REFRESH_INTERVAL_MS)
        countdown = admission.Countdown(self._connection_mode, deadline)

        def update_countdown() -> None:
            """显示剩余整秒；会话退出或切换时取消尚未发送的操作。"""
            snapshot = self._ros.snapshot()
            if not countdown.active(
                snapshot, mode=self._connection_mode, shutting_down=self._shutting_down,
                environment_active=self._environment_active,
            ):
                dialog.reject()
                return
            remaining = countdown.remaining(time.monotonic())
            # 直接更新 QLabel，避免 QMessageBox 重建网格覆盖自绘标题栏。
            countdown_label.setText(f"上位机命令将在 {remaining} 秒后自动执行。人工接管请先取消倒计时。")
            if remaining == 0:
                # 只有定时器返回 Yes；界面上不提供确认按钮。
                dialog.done(QMessageBox.StandardButton.Yes)

        self._upstream_countdown = dialog
        timer.timeout.connect(update_countdown)
        dialog.finished.connect(timer.stop)
        update_countdown()
        timer.start()
        try:
            return dialog.exec() == QMessageBox.StandardButton.Yes
        finally:
            timer.stop()
            if self._upstream_countdown is dialog:
                self._upstream_countdown = None
            dialog.deleteLater()

    # ---- 安全退出 ----

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802 - Qt API
        """任何主动退出都先二次确认，再后台清理环境并停止 ROS。"""
        if self._allow_close:
            self._dispose_tools()
            event.accept()
            return
        if self._shutting_down:
            event.ignore()
            return
        snapshot = self._ros.snapshot()
        flight_active = snapshot.armed or snapshot.controller_active
        title = "飞行中退出地面站" if flight_active else "退出地面站"
        if flight_active:
            message = (
                "飞行器仍处于武装或机载控制活动状态。退出会释放控制租约，"
                "机载端随后按失联策略悬停并自动降落。\n\n确认退出吗？"
            )
        else:
            message = (
                "退出将释放控制租约、终止本项目启动的本地仿真进程，"
                "并停止地面站 ROS 客户端。\n\n确认退出吗？"
            )
        if not self._confirm_action(title, message, critical=flight_active):
            event.ignore()
            return
        event.ignore()
        self._begin_shutdown()

    def request_external_shutdown(self, reason: str) -> None:
        """终端或进程管理器请求退出时跳过交互确认并执行同一清理链。"""
        self._begin_shutdown(
            source="shutdown",
            message=f"收到 {reason} 终止信号，正在安全退出地面站",
        )

    def _begin_shutdown(
        self,
        *,
        source: str = "operator",
        message: str = "操作者请求退出地面站",
    ) -> None:
        """锁定界面并启动不会阻塞 Qt 事件循环的安全退出线程。"""
        if self._shutting_down:
            return
        self._shutting_down = True
        self._cancel_waypoint_confirmation("地面站退出")
        if self._upstream_countdown is not None:
            self._upstream_countdown.reject()
        self._simulation.save()
        self.preview.shutdown()
        self._page_area.setEnabled(False)
        for view in self._page_views.values():
            if view.isWindow():
                view.setEnabled(False)
        for button in self._page_buttons.values():
            button.setEnabled(False)
        self._events.warn(source, message)
        self.activity_banner.set_message(
            "正在安全退出：释放租约、清理本地仿真并停止 ROS…",
            LogLevel.WARN, state="busy",
        )
        self._refresh()

        def worker() -> None:
            report = self._cleanup_backend_once()
            self._bridge.backend_stopped.emit(report)

        self._shutdown_thread = threading.Thread(
            target=worker, name="ground-station-qt-shutdown", daemon=True
        )
        self._shutdown_thread.start()

    def _cleanup_backend_once(self) -> CleanupReport:
        """幂等释放租约、清理本地进程并停止 ROS，供所有退出路径复用。"""
        with self._shutdown_cleanup_lock:
            if self._shutdown_report is not None:
                return self._shutdown_report
            try:
                # EnvironmentInitializer 会合并并发清理请求并设置硬超时；这里
                # 不再先 join 后二次进入清理，以免两条线程互等同一把锁。
                report = self._environment.cleanup()
                self._ros.stop()
            except Exception as exc:
                report = CleanupReport(errors=(str(exc),))
                self._events.error("shutdown", f"安全退出异常：{exc}")
            self._shutdown_report = report
            return report

    def _settle_shutdown(self) -> None:
        """Qt 线程收完停止期间送达的回执和抓拍，然后只终结仍然未决的业务。"""
        if self._shutdown_settled:
            return
        self._timer.stop()
        self._finish_task_session("地面站退出", "飞行会话已结束")
        if self._simulation.active:
            self._simulation.record_outcome()
        self._shutdown_settled = True

    def _stop_upstream_once(self) -> None:
        """允许媒体服务和网络线程在飞行终态结算之后退出。"""
        with self._shutdown_cleanup_lock:
            if self._upstream_stopped:
                return
            self._upstream_stopped = True
            try:
                self._upstream.stop(timeout=3.0)
            except Exception as exc:
                self._events.warn("upstream", f"停止上位机通讯模块失败：{exc}")

    def _on_backend_stopped(self, report: CleanupReport) -> None:
        """网络线程退出允许等待，不能阻塞接收最后一批命令的 Qt 线程。"""
        self._settle_shutdown()

        def worker() -> None:
            self._stop_upstream_once()
            self._bridge.shutdown_done.emit(report)

        self._shutdown_thread = threading.Thread(target=worker, name="ground-station-upstream-stop", daemon=True)
        self._shutdown_thread.start()

    def finalize_process_exit(self) -> CleanupReport:
        """Qt 事件循环返回前的同步兜底；正常退出时直接复用已有结果。"""
        self._dispose_tools()
        if not self._shutting_down:
            self._simulation.save()
            self.preview.shutdown()
            self._shutting_down = True
            self._events.warn(
                "shutdown", "Qt 事件循环已结束，执行地面站后端兜底清理"
            )
        report = self._cleanup_backend_once()
        self._settle_shutdown()
        self._stop_upstream_once()
        return report

    def _on_shutdown_done(self, report: CleanupReport) -> None:
        """完成最后一次日志刷新后允许 Qt 真正销毁窗口。"""
        if report.success:
            self._events.info("shutdown", "地面站安全退出完成")
        else:
            self._events.error(
                "shutdown",
                f"退出清理仍有残留：{report.remaining}，错误={report.errors}",
            )
        self.log_panel.poll()
        self._timer.stop()
        self._allow_close = True
        self.close()
