"""完整实机连接与独立零命令通讯检测的职责边界回归。"""

from __future__ import annotations

import threading
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from ground_station_core.config import (
    HARDWARE_DISCOVERY_RANGE,
    HARDWARE_DOMAIN_ID,
    INTERFACE_VERSION,
)
from ground_station_core.environment import EnvironmentInitializer, _PreflightFailed
from ground_station_core.event_log import EventLog
from ground_station_core.models import VehicleSnapshot
from ground_station_core.process_manager import CleanupReport, ProcessSupervisor


class _TrackingSupervisor:
    """记录本地检查/清理；可配置为只要诊断触碰进程管理就失败。"""

    def __init__(self, *, forbid_process_calls: bool = False) -> None:
        self.forbid_process_calls = forbid_process_calls
        self.run_calls = 0
        self.terminate_calls = 0

    def run_checked(self, *_args, **_kwargs) -> object:
        """模拟完整连接所需的本地 ROS 包检查。"""
        self.run_calls += 1
        if self.forbid_process_calls:
            raise AssertionError("通讯检测不得执行本地/远端进程命令")
        return SimpleNamespace(returncode=0, stdout="/tmp/guided_interfaces")

    def terminate_all(self) -> CleanupReport:
        """模拟本实例显式托管的进程收尾。"""
        self.terminate_calls += 1
        if self.forbid_process_calls:
            raise AssertionError("通讯检测不得启动或停止任何进程")
        return CleanupReport()


class _BlockingSupervisor(_TrackingSupervisor):
    """让首个清理停在进程阶段，以验证第二个调用只等待同一结果。"""

    def __init__(self) -> None:
        super().__init__()
        self.entered = threading.Event()
        self.release = threading.Event()

    def terminate_all(self) -> CleanupReport:
        self.terminate_calls += 1
        self.entered.set()
        assert self.release.wait(2.0)
        return CleanupReport(managed_stopped=4)


class _DiagnosticRos:
    """生成状态接收统计，并让任何租约、维护或飞行入口立即失败。"""

    def __init__(self, snapshot: VehicleSnapshot, events: EventLog) -> None:
        self.ready = True
        self.domain_id: int | None = HARDWARE_DOMAIN_ID
        self.error = None
        self.start_calls = 0
        self.stop_calls = 0
        self.start_transports: list[tuple[int, str]] = []
        self.event_log = events
        self.current_snapshot = snapshot
        self.control_enabled = False
        self.remote_logs_enabled = False
        self._status_count = 0

    def start(self, *, domain_id: int, discovery_range: str) -> None:
        """模拟首次连接操作按需创建 ROS 客户端。"""
        self.start_calls += 1
        self.domain_id = domain_id
        self.start_transports.append((domain_id, discovery_range))
        self.ready = True

    def stop(self) -> None:
        """模拟完整断开会立即销毁当前 DDS context。"""
        self.stop_calls += 1
        self.ready = False
        self.domain_id = None

    def snapshot(self) -> VehicleSnapshot:
        """返回测试指定的权威机载快照。"""
        return self.current_snapshot

    def status_observation(self) -> tuple[int, tuple[float, ...]]:
        """模拟窗口内连续到达的十条状态及其本地接收时间。"""
        now = time.monotonic()
        self._status_count += 10
        times = tuple(now - 0.009 + index * 0.001 for index in range(10))
        return self._status_count, times

    def enable_remote_logs(self) -> None:
        """仅记录本地订阅开关，并注入一条真实来源格式的远端日志。"""
        self.remote_logs_enabled = True
        self.event_log.info("remote-rosout:onboard_control_node", "armed=false")

    def disable_remote_logs(self) -> None:
        """记录诊断结束后本地 rosout 订阅关闭。"""
        self.remote_logs_enabled = False

    @staticmethod
    def enable_control() -> None:
        raise AssertionError("通讯检测不得开启控制租约")

    @staticmethod
    def release_control(*_args, **_kwargs) -> bool:
        raise AssertionError("通讯检测不得发送租约释放请求")

    @staticmethod
    def request_set_rates() -> int:
        raise AssertionError("通讯检测不得配置消息频率")

    @staticmethod
    def request_set_gp_origin(*_origin: float) -> int:
        raise AssertionError("通讯检测不得写入 GPS 原点")

    @staticmethod
    def request_takeoff(*_args) -> int:
        raise AssertionError("通讯检测不得发送起飞指令")


class _FullConnectionRos:
    """记录完整实机连接应恢复的租约、维护与原点调用。"""

    def __init__(self, events: EventLog) -> None:
        self.ready = True
        self.domain_id = HARDWARE_DOMAIN_ID
        self.error = None
        self.event_log = events
        self.control_enabled = False
        self.remote_logs_enabled = False
        self.lease_error = ""
        self.calls: list[tuple[str, object]] = []
        self._snapshot = VehicleSnapshot(
            onboard_available=True,
            interface_version=INTERFACE_VERSION,
            connected=True,
            on_ground=True,
            height_ready=True,
            local_position_valid=True,
            control_authority=True,
            thrust_mode_verified=True,
        )

    def snapshot(self) -> VehicleSnapshot:
        """返回已经通过完整连接全部等待门的快照。"""
        return self._snapshot

    def disable_remote_logs(self) -> None:
        self.remote_logs_enabled = False
        self.calls.append(("disable_remote_logs", None))

    def enable_remote_logs(self) -> None:
        self.remote_logs_enabled = True
        self.calls.append(("enable_remote_logs", None))

    def enable_control(self) -> None:
        self.control_enabled = True
        self.calls.append(("enable_control", None))

    def release_control(self, timeout: float = 1.0) -> bool:
        self.calls.append(("release_control", timeout))
        return True

    def stop(self) -> None:
        """记录断开按钮销毁 ROS context。"""
        self.ready = False
        self.domain_id = None
        self.control_enabled = False
        self.remote_logs_enabled = False
        self.calls.append(("stop", None))

    def request_set_rates(self) -> int:
        self.calls.append(("set_rates", None))
        return 101

    def request_set_gp_origin(self, *origin: float) -> int:
        self.calls.append(("set_gp_origin", origin))
        return 102

    @staticmethod
    def wait_for_result(_ticket: int, timeout: float) -> object:
        """让维护请求立即以终态成功返回。"""
        assert timeout == 0.2
        return SimpleNamespace(success=True, message="ok")


def _connected_snapshot(*, armed: bool = False) -> VehicleSnapshot:
    """构造兼容、在线的机载状态。"""
    return VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
        connected=True,
        armed=armed,
        autopilot_mode="STABILIZE",
    )


def test_communication_workflow_only_observes_status_and_remote_logs(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Wi-Fi 检测成功时不得触碰租约、维护、飞行或进程生命周期入口。"""
    monkeypatch.setattr(
        "ground_station_core.environment._COMMUNICATION_OBSERVATION_SECONDS", 0.02
    )
    events = EventLog()
    ros = _DiagnosticRos(_connected_snapshot(), events)
    supervisor = _TrackingSupervisor(forbid_process_calls=True)
    initializer = EnvironmentInitializer(
        ros, supervisor=supervisor, event_log=events
    )
    statuses: list[str] = []

    result = initializer._communication_workflow(
        lambda _level, message: statuses.append(message)
    )

    assert not ros.remote_logs_enabled
    assert supervisor.run_calls == 0
    assert supervisor.terminate_calls == 0
    assert "通讯链路检测通过" in result
    assert "未申请控制权" in result
    assert "远端日志 1 条" in result
    assert any("全程零控制命令" in message for message in statuses)


def test_communication_workflow_starts_ros_lazily(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """打开 GUI 时可保持 DDS 空闲，首次只读检测才启动 ROS。"""
    monkeypatch.setattr(
        "ground_station_core.environment._COMMUNICATION_OBSERVATION_SECONDS", 0.02
    )
    events = EventLog()
    ros = _DiagnosticRos(_connected_snapshot(), events)
    ros.ready = False
    initializer = EnvironmentInitializer(
        ros,
        supervisor=_TrackingSupervisor(forbid_process_calls=True),
        event_log=events,
    )

    result = initializer._communication_workflow(lambda *_args: None)

    assert ros.start_calls == 1
    assert ros.start_transports == [
        (HARDWARE_DOMAIN_ID, HARDWARE_DISCOVERY_RANGE)
    ]
    assert ros.ready
    assert "通讯链路检测通过" in result


def test_repeated_maintenance_leaves_unrelated_processes_untouched() -> None:
    """连接恢复和后续维护都不查看、终止或重启外部窗口，且不得与其他工作流并发。"""
    ros = _FullConnectionRos(EventLog())
    ros._snapshot = replace(ros._snapshot, on_ground=True)
    ros.control_enabled = ros.remote_logs_enabled = True
    supervisor = Mock(spec_set=ProcessSupervisor)
    initializer = EnvironmentInitializer(ros, supervisor)
    origin = (31.0, 121.0, 10.0)
    release = threading.Event()
    foreign_worker = threading.Thread(target=release.wait)
    initializer._workflow_thread = foreign_worker
    foreign_worker.start()
    try:
        done = Mock()
        assert not initializer.maintain_hardware_connection(origin, lambda *_: None, done)
        done.assert_called_once_with(False, "已有初始化/连接流程正在执行")
        assert not ros.calls
    finally:
        release.set()
        foreign_worker.join(timeout=2.0)

    for _ in range(2):
        done = Mock()
        assert initializer.maintain_hardware_connection(origin, lambda *_: None, done)
        initializer._workflow_thread.join(timeout=2.0)
        done.assert_called_once_with(True, "实机连接维护完成；原 ROS 会话与控制租约保持")
    assert ros.calls == [("set_rates", None), ("set_gp_origin", origin)] * 2
    assert ros.ready and ros.control_enabled and ros.remote_logs_enabled
    assert not supervisor.mock_calls


def test_wrong_domain_stops_hardware_setup_before_process_access() -> None:
    """DDS 域与预期不符时，禁止继续启动实机会话。"""
    ros = _DiagnosticRos(VehicleSnapshot(), EventLog())
    ros.domain_id = HARDWARE_DOMAIN_ID + 1
    ros.start = Mock()  # 返回成功但未切换 context。
    supervisor = Mock(spec_set=ProcessSupervisor)
    initializer = EnvironmentInitializer(ros, supervisor)
    with pytest.raises(_PreflightFailed, match="ROS context domain 错误"):
        initializer._hardware_workflow(lambda *_: None)
    ros.start.assert_called_once_with(domain_id=HARDWARE_DOMAIN_ID, discovery_range=HARDWARE_DISCOVERY_RANGE)
    assert not supervisor.mock_calls


def test_session_cleanup_stops_dds_context_at_disconnect_boundary() -> None:
    """断开实机后不得在 IDLE 留下旧 domain participant。"""
    events = EventLog()
    ros = _FullConnectionRos(events)
    initializer = EnvironmentInitializer(
        ros,
        supervisor=_TrackingSupervisor(),
        event_log=events,
    )

    report = initializer.cleanup()

    assert report.success
    assert not ros.ready
    assert ros.domain_id is None
    assert ros.calls[-1] == ("stop", None)
    assert events.snapshot()[0].message == "请求断开实机连接并释放控制租约"


def test_failed_hardware_connection_stops_dds_and_clears_live_telemetry() -> None:
    """完整连接失败也必须销毁观察端，不能在 GUI IDLE 后继续刷新真机状态。"""
    events = EventLog()
    ros = _FullConnectionRos(events)
    supervisor = _TrackingSupervisor()
    initializer = EnvironmentInitializer(
        ros,
        supervisor=supervisor,
        event_log=events,
    )
    finished = threading.Event()
    results: list[tuple[bool, str]] = []

    ros._snapshot = replace(ros._snapshot, interface_version="3.8")
    assert initializer.initialize_hardware(
        lambda *_args: None,
        lambda success, message: (
            results.append((success, message)),
            finished.set(),
        ),
    )
    assert finished.wait(2.0)

    assert results and not results[0][0]
    assert "接口版本不兼容" in results[0][1]
    assert "本地 ROS 连接已断开" in results[0][1]
    assert not ros.ready
    assert ros.domain_id is None
    assert not ros.control_enabled
    assert not ros.remote_logs_enabled
    assert supervisor.terminate_calls == 1  # 仅失败收尾时释放会话。
    assert ros.calls[-1] == ("stop", None)


def test_disconnect_while_checking_packages_cannot_reenable_control():
    """依赖检查结束时已取消，不能再次开启日志订阅和租约。"""
    ros = _FullConnectionRos(EventLog())
    supervisor = _TrackingSupervisor()
    initializer = EnvironmentInitializer(ros, supervisor)
    checking = threading.Event()

    def check(command, **_kwargs):
        assert command == ["ros2", "pkg", "prefix", "guided_interfaces"]
        checking.set()
        assert initializer._cancel_event.wait(2)
        return SimpleNamespace(returncode=0)

    supervisor.run_checked = check
    done = Mock()
    assert initializer.initialize_hardware(Mock(), done)
    assert checking.wait(2)
    assert initializer.cleanup().success
    done.assert_called_once_with(False, "实机连接已取消")
    assert [name for name, _ in ros.calls] == ["disable_remote_logs", "release_control", "stop"]
    assert supervisor.terminate_calls == 1


def test_disconnect_combines_release_process_and_client_errors():
    """租约释放失败仍要停止受管进程和 DDS 客户端，各项失败保留原始原因。"""
    ros = _FullConnectionRos(EventLog())
    ros.release_control = Mock(return_value=False)
    ros.lease_error = "未收到释放回执"
    ros.stop = Mock(side_effect=RuntimeError("客户端异常"))
    supervisor = Mock(spec_set=ProcessSupervisor)
    supervisor.terminate_all.return_value = CleanupReport(managed_stopped=1, errors=("辅助进程未退出",))

    report = EnvironmentInitializer(ros, supervisor).cleanup()
    assert not report.success and report.managed_stopped == 1
    assert report.errors == ("辅助进程未退出", "未收到释放回执", "停止 ROS 客户端异常: 客户端异常")


def test_concurrent_cleanup_requests_share_one_bounded_process_cleanup() -> None:
    """终止按钮与退出同时发生时不得重复清理或互锁。"""
    events = EventLog()
    ros = _FullConnectionRos(events)
    supervisor = _BlockingSupervisor()
    initializer = EnvironmentInitializer(
        ros,
        supervisor=supervisor,
        event_log=events,
    )
    reports: list[CleanupReport] = []

    first = threading.Thread(
        target=lambda: reports.append(initializer.cleanup())
    )
    second = threading.Thread(
        target=lambda: reports.append(initializer.cleanup())
    )
    first.start()
    assert supervisor.entered.wait(1.0)
    second.start()
    time.sleep(0.05)
    supervisor.release.set()
    first.join(timeout=2.0)
    second.join(timeout=2.0)

    assert not first.is_alive()
    assert not second.is_alive()
    assert supervisor.terminate_calls == 1
    assert ros.calls.count(("stop", None)) == 1
    assert reports == [
        CleanupReport(managed_stopped=4),
        CleanupReport(managed_stopped=4),
    ]


def test_communication_failure_does_not_cleanup_or_send_release() -> None:
    """Wi-Fi 检测异常收尾同样只能关闭本地日志订阅，不能执行通用清理。"""
    events = EventLog()
    ros = _DiagnosticRos(_connected_snapshot(), events)
    supervisor = _TrackingSupervisor(forbid_process_calls=True)
    initializer = EnvironmentInitializer(
        ros, supervisor=supervisor, event_log=events
    )
    initializer._communication_workflow = lambda _status: (_ for _ in ()).throw(
        RuntimeError("synthetic link failure")
    )
    finished = threading.Event()
    result: list[tuple[bool, str]] = []

    assert initializer.test_hardware_communication(
        lambda *_args: None,
        lambda success, message: (result.append((success, message)), finished.set()),
    )
    assert finished.wait(2.0)

    assert result and not result[0][0]
    assert "未申请控制权" in result[0][1]
    assert supervisor.run_calls == 0
    assert supervisor.terminate_calls == 0


def test_communication_cancel_only_stops_observation_thread(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """用户取消 Wi-Fi 检测时只能置取消事件，不能进入通用进程/租约清理。"""
    monkeypatch.setattr(
        "ground_station_core.environment._COMMUNICATION_OBSERVATION_SECONDS", 5.0
    )
    events = EventLog()
    ros = _DiagnosticRos(_connected_snapshot(), events)
    supervisor = _TrackingSupervisor(forbid_process_calls=True)
    initializer = EnvironmentInitializer(
        ros, supervisor=supervisor, event_log=events
    )
    finished = threading.Event()
    result: list[tuple[bool, str]] = []

    assert initializer.test_hardware_communication(
        lambda *_args: None,
        lambda success, message: (result.append((success, message)), finished.set()),
    )
    deadline = time.monotonic() + 1.0
    while not ros.remote_logs_enabled and time.monotonic() < deadline:
        time.sleep(0.01)
    assert ros.remote_logs_enabled
    assert initializer.cancel_hardware_communication_test()
    assert finished.wait(2.0)

    assert result and not result[0][0]
    assert "已取消" in result[0][1]
    assert "未申请控制权" in result[0][1]
    assert not ros.remote_logs_enabled
    assert supervisor.run_calls == 0
    assert supervisor.terminate_calls == 0


def test_communication_rejects_existing_control_session_without_side_effects() -> None:
    """已有本客户端控制会话时应前置拒绝，不能假称执行零命令检测。"""
    events = EventLog()
    ros = _DiagnosticRos(_connected_snapshot(), events)
    ros.control_enabled = True
    ros.remote_logs_enabled = True
    supervisor = _TrackingSupervisor(forbid_process_calls=True)
    initializer = EnvironmentInitializer(
        ros, supervisor=supervisor, event_log=events
    )

    done = Mock()
    assert initializer.test_hardware_communication(Mock(), done)
    initializer._workflow_thread.join(timeout=2)
    assert not done.call_args.args[0] and "已有控制会话" in done.call_args.args[1]
    assert ros.remote_logs_enabled and ros.control_enabled
    assert supervisor.run_calls == 0
    assert supervisor.terminate_calls == 0


@pytest.mark.parametrize("failure", [{}, {"connected": False}, {"height_ready": False},
                                     {"local_position_valid": False}, {"thrust_mode_verified": False}])
def test_hardware_connection_keeps_control_before_flight_checks(failure) -> None:
    """持权即完成通信连接，飞行准备不足也不能清除会话或主动写原点。"""
    events = EventLog()
    ros = _FullConnectionRos(events)
    supervisor = _TrackingSupervisor()
    initializer = EnvironmentInitializer(
        ros, supervisor=supervisor, event_log=events
    )
    ros._snapshot = replace(ros._snapshot, **failure)
    result = initializer._hardware_workflow(lambda *_args: None)

    assert "连接完成" in result
    assert ros.control_enabled
    assert ros.remote_logs_enabled
    assert ("enable_control", None) in ros.calls
    assert ("set_rates", None) not in ros.calls
    assert not any(name == "set_gp_origin" for name, _ in ros.calls)
    assert supervisor.run_calls == 1
    assert supervisor.terminate_calls == 0
    assert not any(name == "release_control" for name, _ in ros.calls)


@pytest.mark.parametrize("outcome", ["success", "rates_failure", "armed_after_rates"])
def test_existing_hardware_maintenance_never_cleans_live_session(outcome) -> None:
    """已有会话维护成功、失败或期间解锁均保留租约、context 和日志。"""
    events = EventLog()
    ros = _FullConnectionRos(events)
    ros._snapshot = replace(ros._snapshot, on_ground=True)
    ros.control_enabled = True
    ros.remote_logs_enabled = True
    supervisor = _TrackingSupervisor(forbid_process_calls=True)
    initializer = EnvironmentInitializer(ros, supervisor=supervisor, event_log=events)
    original_wait = ros.wait_for_result

    def result(ticket: int, timeout: float) -> object:
        """模拟第一项维护失败或等待期间操作者解锁。"""
        if outcome == "rates_failure":
            return SimpleNamespace(success=False, message="rates failed")
        if outcome == "armed_after_rates":
            ros._snapshot = replace(ros._snapshot, armed=True)
        return original_wait(ticket, timeout)

    ros.wait_for_result = result
    finished = threading.Event()
    results = []

    def done(success: bool, message: str) -> None:
        """记录异步维护的真实终态。"""
        results.append((success, message))
        finished.set()

    assert initializer.maintain_hardware_connection((31.0, 121.0, 10.0), lambda *_args: None, done)
    assert finished.wait(timeout=2)
    initializer._workflow_thread.join(timeout=2)
    messages = {
        "success": "实机连接维护完成；原 ROS 会话与控制租约保持",
        "rates_failure": "实机连接维护失败: rates failed；保留当前会话，稍后重试",
        "armed_after_rates": ("实机连接维护失败: 等待实机会话在线、持权、未解锁且落地后再维护"
                              "；保留当前会话，稍后重试"),
    }
    assert results == [(outcome == "success", messages[outcome])]
    expected = ["set_rates", "set_gp_origin"] if outcome == "success" else ["set_rates"]
    assert [name for name, _argument in ros.calls] == expected
    assert ros.ready and ros.domain_id == HARDWARE_DOMAIN_ID
    assert ros.control_enabled and ros.remote_logs_enabled
    assert supervisor.terminate_calls == supervisor.run_calls == 0
