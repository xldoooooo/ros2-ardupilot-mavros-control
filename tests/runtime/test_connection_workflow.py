"""连接事件只消费快照、偏好和单调时钟，独立于 Qt 事件循环和 ROS。"""

import subprocess
import sys
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from ground_station_core.connection_workflow import AutomaticAction, ConnectionState, ConnectionWorkflow, SetupEffect
from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.models import VehicleSnapshot


_READY = VehicleSnapshot(
    onboard_available=True, connected=True, on_ground=True, message_rates_configured=True,
    local_position_valid=True, thrust_mode_verified=True, interface_version=INTERFACE_VERSION,
    control_authority=True, height_ready=True, origin_confirmed=True,
)


def test_workflow_can_run_without_ui_or_transport():
    subprocess.run([sys.executable, "-B", "-c", """
import sys
from ground_station_core.connection_workflow import ConnectionWorkflow
ConnectionWorkflow(clock=lambda: 0., retry_interval=5.)
assert not set(sys.modules).intersection({
    "PySide6", "rclpy", "ground_station_core.qt_ui", "ground_station_core.ros_controller",
    "ground_station_core.environment",
})
"""], cwd=Path(__file__).resolve().parents[2], check=True)


@pytest.fixture
def workflow():
    clock = SimpleNamespace(now=10.)
    return ConnectionWorkflow(clock=lambda: clock.now, retry_interval=5.), clock


def _unexpected():
    pytest.fail("不应在互锁、退避或已有会话时读取后续输入")


def test_retries_use_attempt_and_completion_clocks_and_skip_reads(workflow):
    flow, clock = workflow
    before = flow.state
    with pytest.raises(FrozenInstanceError):
        before.mode = "simulation"
    assert flow.automatic_action(read_snapshot=lambda: _READY, enabled=lambda: False) is None
    assert flow.state == before
    assert flow.automatic_action(read_snapshot=lambda: _READY, enabled=lambda: True) is AutomaticAction.CONNECT
    assert flow.state.retry_at == 15.
    flow.setup_started("hardware")
    assert flow.state.locked and flow.state.can_disconnect("hardware")
    assert flow.automatic_action(read_snapshot=_unexpected, enabled=_unexpected) is None
    clock.now = 11.
    assert list(flow.setup_finished(False)) == [SetupEffect.RESET_EDITOR, SetupEffect.SESSION_ENDED]
    assert flow.state == ConnectionState(retry_at=16.)
    clock.now = 15.99
    assert flow.automatic_action(read_snapshot=_unexpected, enabled=_unexpected) is None
    flow.preference_changed()
    assert flow.automatic_action(read_snapshot=lambda: _READY, enabled=lambda: True) is AutomaticAction.CONNECT
    assert before == ConnectionState()


def test_session_switch_waits_for_editor_before_reading_time(workflow):
    flow, clock = workflow
    flow.bind_session(active=True, mode="hardware")
    flow.setup_started("simulation")
    assert flow.state.can_disconnect("hardware") and flow.state.can_disconnect("simulation")
    effects = flow.setup_finished(True)
    assert next(effects) is SetupEffect.RESET_EDITOR
    assert not flow.state.locked and flow.state.hardware_active
    assert not flow.state.can_disconnect("simulation")
    clock.now = 13.
    assert list(effects) == []
    assert flow.state == ConnectionState(active=True, mode="simulation", retry_at=18.)
    clock.now = 19.
    assert flow.automatic_action(read_snapshot=_unexpected, enabled=_unexpected) is None


@pytest.mark.parametrize("change", [
    {"armed": True}, {"on_ground": False}, {"controller_active": True},
    {"onboard_available": False}, {"connected": False}, {"height_ready": False},
    {"origin_pending": True}, {"reboot_in_progress": True}, {"control_authority": False},
])
def test_recovery_requires_a_ready_ground_vehicle(workflow, change):
    flow, clock = workflow
    flow.bind_session(active=True, mode="hardware")
    flow.observe(replace(_READY, connected=False))
    flow.observe(_READY)
    assert flow.state.recovery_pending
    assert flow.automatic_action(read_snapshot=lambda: replace(_READY, **change), enabled=_unexpected) is None
    assert not flow.state.maintenance and flow.state.retry_at == 0.
    assert flow.automatic_action(read_snapshot=lambda: _READY, enabled=_unexpected) is AutomaticAction.MAINTAIN
    flow.setup_started("hardware")
    assert list(flow.setup_finished(False)) == [SetupEffect.MAINTENANCE_FAILED]
    assert flow.state == ConnectionState(mode="hardware", active=True, recovery_required=True, retry_at=15.)
    clock.now = 15.
    assert flow.automatic_action(read_snapshot=lambda: _READY, enabled=_unexpected) is AutomaticAction.MAINTAIN
    flow.setup_started("hardware")
    assert list(flow.setup_finished(True)) == []
    assert flow.state == ConnectionState(mode="hardware", active=True, retry_at=20.)


@pytest.mark.parametrize("field", ["message_rates_configured", "origin_confirmed"])
def test_existing_session_maintenance_is_independent_of_auto_connect(workflow, field):
    flow, _ = workflow
    flow.bind_session(active=True, mode="hardware")
    assert flow.automatic_action(read_snapshot=lambda: _READY, enabled=_unexpected) is None
    missing = replace(_READY, **{field: False})
    assert flow.automatic_action(read_snapshot=lambda: missing, enabled=_unexpected) is AutomaticAction.MAINTAIN
    flow.setup_started("hardware")
    flow.setup_declined(maintenance=True)
    assert flow.state == ConnectionState(mode="hardware", active=True, retry_at=15.)


def test_cleanup_and_passive_diagnostics_have_distinct_state(workflow):
    flow, _ = workflow
    flow.communication_started()
    assert flow.state.locked and not flow.state.busy
    assert flow.automatic_action(read_snapshot=_unexpected, enabled=_unexpected) is None
    assert not flow.communication_ended("检测失败")
    flow.communication_started()
    assert flow.communication_ended("检测已取消")
    flow.communication_started()
    flow.cancellation_requested()
    assert flow.communication_ended("已停止")
    assert flow.state == ConnectionState()
    flow.bind_session(active=True, mode="hardware")
    flow.observe(replace(_READY, onboard_available=False))
    flow.cleanup_started()
    assert flow.state.busy and flow.state.hardware_active
    flow.cleanup_finished()
    assert flow.state == ConnectionState(recovery_required=True)
    assert not flow.state.recovery_pending
