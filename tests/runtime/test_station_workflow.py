"""ground_station 环境工作流的同步与延迟回调基线。仅本地替身，禁用周期刷新。"""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core.process_manager import CleanupReport
from tests.support.qt import _FakeEnvironment, _close_window, _operational_snapshot, _window, _window_factory


@pytest.fixture
def station(tmp_path, monkeypatch):
    """采用可手动推进的单调时钟，不依赖真实定时器或设备状态。"""
    environment = _FakeEnvironment()
    snapshot = replace(_operational_snapshot(armed=False), on_ground=True, message_rates_configured=True)
    window, ros = _window(snapshot, environment, factory=_window_factory(tmp_path))
    window._timer.stop()
    window._auto_connect_timer.stop()
    clock = SimpleNamespace(now=1.)
    clock.monotonic = lambda: clock.now
    monkeypatch.setattr("ground_station_core.qt_ui.main_window.time", clock)
    try:
        yield window, ros, environment, clock
    finally:
        _close_window(window)


def _state(window):
    """记录可能发生嵌套刷新时的当前会话、操作、维护和重试状态。"""
    state = window._workflow.state
    return (
        state.mode, state.active, state.pending_mode, state.busy, state.maintenance,
        state.recovery_required, state.retry_at,
    )


def test_setup_exposes_old_session_until_editor_reset_then_commits(station):
    """切换环境先解除忙锁，再清空寻码选择。选框回调看到的仍是旧会话。"""
    window, ros, env, clock = station
    window._connect_hardware_workflow()
    assert _state(window) == ("hardware", True, "none", False, False, False, 6.)
    callbacks = []
    env.initialize_simulation = lambda status, done: callbacks.append(done) or True
    window._confirm_action = lambda *args, **kwargs: True
    window._initialize_simulation()
    assert _state(window) == ("hardware", True, "simulation", True, False, False, 6.)
    seen = []
    window.waypoints.tag_search.setChecked(True)
    window.waypoints.tag_search.toggled.connect(lambda *_: seen.append(_state(window)))
    clock.now = 4.
    callbacks.pop()(True, "就绪")
    assert seen == [("hardware", True, "simulation", False, False, False, 6.)]
    assert _state(window) == ("simulation", True, "none", False, False, False, 9.)
    assert not ros.calls


def test_declined_start_and_declined_maintenance_have_different_pending_modes(station):
    """保留既有差异。完整连接未排队时仅解忙锁，维护未排队还会复位待定模式。"""
    window, ros, env, clock = station
    env.initialize_hardware = lambda *_: False
    window._connect_hardware_workflow()
    assert _state(window) == ("none", False, "hardware", False, False, False, 0.)
    env.initialize_hardware = _FakeEnvironment().initialize_hardware
    window._connect_hardware_workflow()
    online = ros.current_snapshot
    ros.current_snapshot = replace(online, connected=False)
    window._refresh()
    ros.current_snapshot = online
    attempts = []

    def decline(*args):
        attempts.append(_state(window))
        return False

    env.maintain_hardware_connection = decline
    clock.now = 5.99
    window._auto_connect_hardware()
    assert not attempts
    clock.now = 6.
    window._auto_connect_hardware()
    assert attempts == [("hardware", True, "hardware", True, True, True, 11.)]
    assert _state(window) == ("hardware", True, "none", False, False, True, 11.)
    assert not ros.calls


def test_maintenance_retry_and_cleanup_preserve_connection_history(station):
    """维护失败保留现有会话与业务身份，清理保留上轮退避和掉线记录。"""
    window, ros, env, clock = station
    window._connect_hardware_workflow()
    ros.current_snapshot = replace(ros.current_snapshot, message_rates_configured=False)
    callbacks = []
    env.maintain_hardware_connection = lambda origin, status, done: callbacks.append(done) or True
    clock.now = 6.
    window._auto_connect_hardware()
    assert _state(window) == ("hardware", True, "hardware", True, True, False, 11.)
    clock.now = 8.
    callbacks.pop()(False, "维护失败")
    assert _state(window) == ("hardware", True, "none", False, False, True, 13.)
    assert not window.operations.takeoff_button.isEnabled()
    window._on_cleanup_done(CleanupReport())
    assert _state(window) == ("none", False, "none", False, False, True, 13.)
    assert not ros.calls


def test_diagnostics_do_not_reenter_connection_before_completion(station):
    """通信检测的终止请求只发一次，不与完整连接共用完成信号。"""
    window, ros, env, clock = station
    starts, stops = [], []
    env.test_hardware_communication = lambda status, done: starts.append(done) or True
    env.cancel_hardware_communication_test = lambda: stops.append(True) or True
    window._test_hardware_communication()
    assert window._communication_busy and not window._communication_cancel_pending
    window.auto_connect_checkbox.setChecked(True)
    window._auto_connect_hardware()
    assert env.last_origin is None
    window._test_hardware_communication()
    window._test_hardware_communication()
    assert stops == [True] and window._communication_cancel_pending
    starts.pop()(False, "检测停止")
    assert not window._communication_busy and not window._communication_cancel_pending
    assert _state(window) == ("none", False, "none", False, False, False, 0.)
    window._auto_connect_hardware()
    assert _state(window) == ("hardware", True, "none", False, False, False, 6.)
    assert not ros.calls


@pytest.mark.parametrize("operation", ["hardware", "maintenance", "communication"])
def test_synchronous_busy_failure_before_refused_start(station, operation):
    """环境线程忙时会先同步回报失败，再返回未排队；不得重复终结会话。"""
    window, ros, env, clock = station
    seen = []

    def refuse(*args):
        done = args[-1]
        done(False, "已有初始化/连接流程正在执行")
        seen.append(_state(window))
        return False

    if operation == "hardware":
        env.initialize_hardware = refuse
        window._connect_hardware_workflow()
        expected = ("none", False, "none", False, False, False, 6.)
    elif operation == "maintenance":
        window._connect_hardware_workflow()
        clock.now = 6.
        ros.current_snapshot = replace(ros.current_snapshot, message_rates_configured=False)
        env.maintain_hardware_connection = refuse
        window._auto_connect_hardware()
        expected = ("hardware", True, "none", False, False, True, 11.)
    else:
        env.test_hardware_communication = refuse
        window._test_hardware_communication()
        assert not window._communication_busy and not window._communication_cancel_pending
        expected = ("none", False, "none", False, False, False, 0.)
    assert seen == [expected] and _state(window) == expected
    assert window._upstream.calls.count(("reset", None)) == (1 if operation == "hardware" else 0)
    assert not ros.calls
