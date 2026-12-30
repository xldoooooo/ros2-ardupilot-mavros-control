"""Exercise pilot handover against the production node with isolated FCU doubles."""

import pytest
from guided_interfaces.msg import ControlStatus
from guided_interfaces.srv import AcquireControl, FlightCommand

from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings

pytestmark = pytest.mark.integration


def test_external_takeover_ends_map_timer(navigation_node):
    """Do not switch mode after yielding to external LOITER."""
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)
    h.tf_enabled = False
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_FAILSAFE_HOLD)
    h.state.mode = "LOITER"
    h.until(lambda: h.status[-1].autopilot_mode == "LOITER"
            and h.status[-1].control_mode == ControlStatus.MODE_IDLE and not h.status[-1].controller_active)
    assert not h.mode_calls
    h.spin(1.)  # Beyond the fixture's 0.6 s map HOLD deadline.
    assert h.status[-1].lease_active and h.status[-1].armed and not h.status[-1].navigation_ready
    assert h.status[-1].autopilot_mode == "LOITER" and not h.arm_calls
    assert not h.mode_calls, h.status[-1].failsafe_reason


@pytest.mark.parametrize("event", ["recovered", "lease-expired", "mode-again", "hover", "land", "guided"])
def test_overlapping_protections(navigation_node, event):
    """External control outlives both timers. Without takeover the existing LAND policy still applies."""
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)
    h.tf_enabled = False
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_FAILSAFE_HOLD)
    if event == "hover":
        assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    elif event == "land":
        assert h.command(FlightCommand.Request.COMMAND_LAND).accepted
        h.until(lambda: h.mode_calls == ["LAND"])
        h.tf_enabled = True
    else:
        h.state.mode = "LOITER"
        h.until(lambda: h.status[-1].autopilot_mode == "LOITER" and not h.status[-1].controller_active)
        if event == "lease-expired":
            h.leased = False
            lease = h.request(AcquireControl)
            lease.lease_duration_ms = 300
            assert h.call(h.lease, lease).granted
        if event == "mode-again":
            h.state.mode = "BRAKE"
        if event == "guided":
            h.state.mode = "GUIDED"
            h.until(lambda: h.status[-1].autopilot_mode == "GUIDED")
        if event in ("recovered", "guided"):
            h.tf_enabled = True
    checkpoint = len(h.attitudes)
    h.spin(1.)
    status = h.status[-1]
    outputs = len(h.attitudes) - checkpoint
    print(f"F1 {event} FCU={status.autopilot_mode} mode={status.control_mode} "
          f"lease={status.lease_active} attitudes={outputs} requests={h.mode_calls}")
    assert status.armed and not h.arm_calls and h.mode_calls in ([], ["LAND"])
    if status.autopilot_mode != "GUIDED":
        assert not status.controller_active and outputs == 0
    if event == "lease-expired":
        assert not status.lease_active
    if event in ("hover", "land"):
        assert h.mode_calls == ["LAND"]
        if event == "land":
            assert outputs == 0
    else:
        assert not h.mode_calls
        assert not status.controller_active and outputs == 0
        assert status.control_mode == ControlStatus.MODE_IDLE


@pytest.mark.parametrize("mode", ["STABILIZE", "ALT_HOLD", "RTL", "LAND"])
def test_external_mode_precedes_a_later_map_loss(navigation_node, mode):
    """A later TF failure must not start a new hold or send a fresh mode request."""
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.status[-1].controller_active and h.attitudes)
    h.state.mode = mode
    h.until(lambda: h.status[-1].autopilot_mode == mode and not h.status[-1].controller_active)
    checkpoint = len(h.attitudes)
    h.tf_enabled = False
    h.until(lambda: not h.status[-1].navigation_ready)
    h.spin(1.)
    assert h.status[-1].armed and not h.arm_calls and not h.mode_calls
    assert h.status[-1].control_mode == ControlStatus.MODE_IDLE
    assert len(h.attitudes) == checkpoint
