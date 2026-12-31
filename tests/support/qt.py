"""Qt 闭环共用的后端替身、窗口创建与清理；不连接实机。"""

from __future__ import annotations

import os
import time
from dataclasses import replace
from functools import partial
from pathlib import Path
from unittest.mock import Mock

# 必须在首次导入 Qt 前选择无显示服务平台，保证测试可在 CI/headless 运行。
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import (  # noqa: E402
    QEvent,
)
from PySide6.QtTest import QTest  # noqa: E402
from PySide6.QtWidgets import (  # noqa: E402
    QApplication,
)

from ground_station_core.config import (  # noqa: E402
    INTERFACE_VERSION,
)
from ground_station_core.event_log import EventLog, LogLevel  # noqa: E402
from ground_station_core.models import (  # noqa: E402
    CommandResult,
    FlightMode,
    VehicleSnapshot,
)
from ground_station_core.process_manager import CleanupReport  # noqa: E402
from ground_station_core.qt_ui.main_window import GroundStationWindow  # noqa: E402
from ground_station_core.qt_ui.preview_scene import SceneFrame
from ground_station_core.qt_ui.preview_tags import PreviewTags
from ground_station_core.qt_ui.theme import STYLE_SHEET, apply_theme  # noqa: E402
from ground_station_core.upstream.journal import RawFrameJournal  # noqa: E402
from ground_station_core.upstream.mapping import (  # noqa: E402
    COMMAND_MAPPINGS,
)
from ground_station_core.upstream.models import (  # noqa: E402
    UpstreamConnectionSnapshot,
    UpstreamStandbyPolicy,
)


class _FakeRosController:
    """只记录高层调用的 Qt 测试替身，不包含任何飞控算法。"""

    def __init__(self, events: EventLog, snapshot: VehicleSnapshot) -> None:
        self.event_log = events
        self.source_id = "qt-test"
        self.domain_id = None  # 禁止预览或校准面板按替身域建立真实订阅。
        self.connection_generation = 1
        self.ready = True
        self.error = None
        self.start_calls = 0
        self.stop_calls = 0
        self.current_snapshot = snapshot
        self.calls: list[tuple[str, object]] = []
        self.results: list[CommandResult] = []
        self._ticket = 0

    def start(self) -> None:
        """模拟已就绪客户端。"""
        self.start_calls += 1
        self.ready = True

    def stop(self) -> None:
        """模拟客户端停止。"""
        self.stop_calls += 1
        self.ready = False

    def snapshot(self) -> VehicleSnapshot:
        """返回测试设置的权威快照。"""
        return self.current_snapshot

    @property
    def client_instance(self) -> int:
        return id(self)

    @property
    def lease_generation(self) -> int:
        return self.current_snapshot.lease_generation if self.current_snapshot.control_authority else 0

    @lease_generation.setter
    def lease_generation(self, value: int) -> None:
        self.current_snapshot = replace(self.current_snapshot, lease_generation=value)

    def command_context(self) -> tuple[VehicleSnapshot, int, int, int]:
        snapshot = self.snapshot()
        grant = snapshot.lease_generation if snapshot.control_authority else 0
        return snapshot, self.client_instance, self.connection_generation, grant

    def results_after(self, sequence: int) -> list[CommandResult]:
        """返回指定序号后的测试结果。"""
        return [result for result in self.results if result.sequence > sequence]

    def _record(self, name: str, argument: object = None) -> int:
        """记录一次 GUI 到后端的高层调用。"""
        self._ticket += 1
        self.calls.append((name, argument))
        return self._ticket

    def request_takeoff(
        self, altitude: float, strategy: object = 0,
        reference_generator: object = 0, tracking_controller: object = 0,
        *, motion_guard: int = 0, confirmed_navigation: tuple[str, str] | None = None,
        confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """保留起飞四项配置，验证 GUI 与上位机均提交同一锁定选择。"""
        return self._record("takeoff", (
            altitude, strategy, reference_generator, tracking_controller, motion_guard,
        ))

    def request_land(
        self, *, confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """记录原始降落请求，连接和持权代次由传输测试核对。"""
        return self._record("land")

    def request_clear_abnormal(self, *, confirmed_generation: int, confirmed_lease_generation: int) -> int:
        """记录入库后的异常清除请求。"""
        return self._record("clear_abnormal")

    def request_hover(self, *, confirmed_generation: int, confirmed_lease_generation: int) -> int:
        return self._record("hover")

    def adjust_velocity(self, *values: float, confirmed_generation: int, confirmed_lease_generation: int) -> int:
        return self._record("motion", values)

    def send_stick(self, axes, *, start, sampled_at, confirmed_generation, confirmed_lease_generation):
        assert (confirmed_generation, confirmed_lease_generation) == (self.connection_generation, self.lease_generation)
        return self._record("stick", (axes, start))

    def request_waypoints(
        self,
        waypoints: object,
        strategy: object = 0,
        reference_generator: object = 0,
        tracking_controller: object = 0,
        photo_nos: object = (),
        *, motion_guard: int = 0, confirmed_navigation: tuple[str, str] | None = None,
        confirmed_generation: int | None = None, confirmed_lease_generation: int | None = None,
    ) -> int:
        """Record waypoint values independently of optional local frame checks."""
        return self._record(
            "waypoints",
            (
                tuple(waypoints),
                strategy,
                reference_generator,
                tracking_controller,
                tuple(photo_nos),
                motion_guard,
            ),
        )

    def publish_waypoint_preview(self, waypoints: object) -> bool:
        """记录只读预览快照，不占用飞行命令序号。"""
        self._record("waypoint_preview", tuple(waypoints))
        return self.ready

    def request_set_gp_origin(self, *origin: float) -> int:
        return self._record("set_gp_origin", origin)


class _FakeEnvironment:
    """同步完成环境流程的测试替身。"""

    def __init__(self) -> None:
        self.busy = False
        self.mode = "none"
        self.last_origin = None
        self.communication_tests = 0
        self.cleanup_calls = 0

    def initialize_hardware(self, status, done) -> bool:
        self.mode = "hardware"
        self.last_origin = None
        status(LogLevel.INFO, "实机测试连接")
        done(True, "实机测试连接完成")
        return True

    def maintain_hardware_connection(self, origin, status, done) -> bool:
        """在独立会话内确认原点，供测试模拟快速回读。"""
        self.last_origin = tuple(origin)
        done(True, "实机连接维护完成")
        return True

    def test_hardware_communication(self, status, done) -> bool:
        """同步模拟独立诊断；不改变已建立环境的 mode。"""
        self.communication_tests += 1
        status(LogLevel.INFO, "实机通讯零命令检测")
        done(True, "实机通讯链路检测通过；未发送命令")
        return True

    @staticmethod
    def cancel_hardware_communication_test() -> bool:
        """同步替身在调用返回时已经结束，因此没有可取消任务。"""
        return False

    def cleanup(self) -> CleanupReport:
        self.cleanup_calls += 1
        self.mode = "none"
        return CleanupReport()


class _PendingCommunicationEnvironment(_FakeEnvironment):
    """保持通讯检测待完成，用于验证红色终止图标和第二次点击。"""

    def __init__(self) -> None:
        super().__init__()
        self._done = None
        self.cancel_requests = 0

    def test_hardware_communication(self, status, done) -> bool:
        self.communication_tests += 1
        self.busy = True
        self._done = done
        status(LogLevel.INFO, "实机通讯检测运行中")
        return True

    def cancel_hardware_communication_test(self) -> bool:
        if not self.busy:
            return False
        self.cancel_requests += 1
        return True

    def finish_cancel(self) -> None:
        """模拟环境线程观察到取消事件并投递终态。"""
        self.busy = False
        assert self._done is not None
        self._done(False, "通讯检测已取消；未申请控制权、未发送命令")


class _FakeUpstreamService:
    """隔离 Qt 测试与真实 WebSocket 线程，并记录主窗口薄适配调用。"""

    def __init__(self) -> None:
        self.journal = RawFrameJournal()
        self.command_mappings = COMMAND_MAPPINGS
        self.standby_policy = UpstreamStandbyPolicy()
        self.calls: list[tuple[str, object]] = []
        self.low_power_return_required = False
        self.connected = False

    def start(self) -> None:
        self.calls.append(("start", None))

    def set_session_mode(self, mode: str, *, expected_station: UpstreamConnectionSnapshot | None = None) -> None:
        self.calls.append(("mode", mode))

    def stop(self, timeout: float = 3.0) -> bool:
        self.calls.append(("stop", timeout))
        return True

    def snapshot(self) -> UpstreamConnectionSnapshot:
        return UpstreamConnectionSnapshot(
            "ws://127.0.0.1:8581/ws",
            "UAV01001",
            self.connected,
            self.connected,
            "已连接" if self.connected else "已断开",
            "测试替身",
        )

    def observe_vehicle(
        self, snapshot: object, mode: str, *, can_takeoff: bool = False, session=None, sample_files=None,
    ) -> bool:
        self.calls.append(("vehicle", (snapshot, mode, can_takeoff)))
        return self.low_power_return_required

    def observe_result(self, result: object) -> None:
        self.calls.append(("result", result))

    def reset_runtime(self) -> None:
        self.calls.append(("reset", None))

    def report_inspection_failure(self, command, summary, *, interrupt):
        self.calls.append(("failure", (command.command_id, summary, interrupt)))
        return True

    def report_waypoints_staged(self, command_id: str = "", *, origin=None) -> bool:
        """Accept the optional destination used by the live service."""
        self.calls.append(("staged", None))
        return True

    def begin_mission(
        self, ticket: int, kind: str, point_indexes: tuple[int, ...],
        *, source_id: str = "", lease_generation: int = 0, aircraft_id: str = "",
        command_id: str = "", waypoints=None, origin=None, photo_nos: tuple[str, ...] = (),
    ) -> None:
        """Accept mission identity while preserving existing call assertions."""
        self.mission_waypoints = waypoints
        self.mission_photo_nos = photo_nos
        self.calls.append(("mission", (ticket, kind, point_indexes)))

    def begin_landing(self, ticket: int, command_id: str = "", *, origin=None) -> None:
        """Accept mission ownership without changing the call trace."""
        self.calls.append(("landing", ticket))

    def block_standby(self) -> None:
        self.calls.append(("standby_block", None))

    def release_standby(self) -> None:
        self.calls.append(("standby_release", None))

    def is_in_hangar(self, snapshot: VehicleSnapshot) -> bool:
        policy = self.standby_policy
        return snapshot.local_position_valid and (
            abs(snapshot.x) < policy.x_tolerance_meters
            and abs(snapshot.y) < policy.y_tolerance_meters
            and abs(snapshot.z) < policy.z_tolerance_meters
        )

    def connect(self, url: str, client_no: str) -> None:
        self.calls.append(("connect", (url, client_no)))

    def disconnect(self) -> None:
        self.calls.append(("disconnect", None))

    def restart(self, url: str, client_no: str) -> None:
        self.calls.append(("restart", (url, client_no)))

    def save_configuration(self, url: str, client_no: str) -> None:
        self.calls.append(("save", (url, client_no)))


def _application() -> QApplication:
    """复用单一 QApplication，避免 Qt 全局实例冲突。"""
    application = QApplication.instance() or QApplication([])
    # 用例复用应用实例；关闭前一用例最后一个窗口不能终止下一窗口的事件处理。
    application.setQuitOnLastWindowClosed(False)
    # 与生产入口一样只初始化一次，避免 Qt 在控件等待销毁时重建全局样式。
    if application.styleSheet() != STYLE_SHEET:
        apply_theme(application)
    return application


def _operational_snapshot(*, armed: bool) -> VehicleSnapshot:
    """返回通过全部链路门控的可控快照。"""
    return VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
        connected=True,
        armed=armed,
        on_ground=not armed,
        message_rates_configured=True,
        origin_confirmed=True,
        height_ready=True,
        home_altitude_received=True,
        pose_timeout_seconds=0.5,
        pose_age_seconds=0.012,
        velocity_age_seconds=0.015,
        guid_options=8,
        mot_thst_hover=0.32,
        minimum_takeoff_z=0.2,
        maximum_takeoff_z=20.0,
        autopilot_mode="GUIDED",
        local_position_valid=True,
        active_mode=FlightMode.HOVER if armed else FlightMode.IDLE,
        controller_active=armed,
        lease_owner="qt-test",
        lease_active=True,
        lease_generation=41,
        control_authority=True,
        thrust_mode_verified=True,
        control_rate_hz=100.0,
    )


def _window_factory(tmp_path: Path):
    """为每个用例提供独立的启动偏好，避免加载设备上的自动连接设置。"""
    return partial(GroundStationWindow, startup_preferences_path=tmp_path / "startup.json")


def _window(
    snapshot: VehicleSnapshot,
    environment: _FakeEnvironment | None = None,
    *,
    factory=None,
) -> tuple[GroundStationWindow, _FakeRosController]:
    """创建已显示但不启动真实 ROS 的测试窗口。"""
    application = _application()
    events = EventLog()
    ros = _FakeRosController(events, snapshot)
    if factory is None:
        factory = GroundStationWindow
    window = factory(
        event_log=events,
        ros_controller=ros,
        environment=environment or _FakeEnvironment(),
        upstream_service=_FakeUpstreamService(),
        auto_start=False,
    )
    window.show()
    application.processEvents()
    if application.platformName() not in {"offscreen", "minimal"}:
        # 真实桌面 expose 与焦点均由窗口管理器异步确认，快捷键测试须先就绪。
        assert QTest.qWaitForWindowExposed(window)
        window.activateWindow()
        assert QTest.qWaitForWindowActive(window)
    return window, ros


def _local_preview_sources(frame=None):
    """隔离场景只消费本地数据。测试中不得创建宿主订阅。"""
    scene = Mock(odin=None)
    scene.refresh.return_value = frame or SceneFrame()
    tags = PreviewTags()
    tags.refresh = Mock()
    return {"scene": scene, "tags": tags}


def _connect_simulation(window: GroundStationWindow) -> None:
    """只为窗口替身完成离线连接，保留当前快照和编辑内容，不进入仿真选择器。"""
    assert isinstance(window._ros, _FakeRosController)
    assert isinstance(window._environment, _FakeEnvironment)
    window._begin_environment_workflow("simulation", "正在建立离线测试连接…")
    window._on_environment_done(True, "离线仿真测试连接就绪")


def _close_window(window: GroundStationWindow) -> None:
    """测试结束时绕过生产退出流程并销毁窗口。"""
    window._timer.stop()
    window._allow_close = True
    window.close()
    window.deleteLater()
    application = QApplication.instance()
    application.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    application.processEvents()


def _wait_for(predicate) -> None:
    """等待窗口管理器异步确认，不把一次 processEvents 当作状态已完成。"""
    deadline = time.monotonic() + 5.0
    while not predicate() and time.monotonic() < deadline:
        QTest.qWait(10)
    assert predicate()
