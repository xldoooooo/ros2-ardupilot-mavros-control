"""Check which measured values and validity flags survive stream faults and link changes."""
import math

import pytest

from tests.support.avoidance_node import avoidance_node

pytestmark = pytest.mark.integration


def test_nonfinite_measurements_replace_values_until_each_stream_recovers(avoidance_node):
    """Invalid samples remain visible in status and invalidate the combined local estimate."""
    h = avoidance_node
    h.position_x, h.velocity_x = .25, -.75
    h.until(lambda: h.status[-1].position.x == .25 and h.status[-1].velocity.x == -.75)
    assert h.status[-1].local_position_valid
    h.position_x = math.nan
    h.until(lambda: math.isnan(h.status[-1].position.x))
    assert h.status[-1].velocity.x == -.75 and not h.status[-1].local_position_valid
    h.position_x, h.velocity_x = 1.25, math.inf
    h.until(lambda: h.status[-1].position.x == 1.25 and math.isinf(h.status[-1].velocity.x))
    assert not h.status[-1].local_position_valid
    h.velocity_x = .5
    h.until(lambda: h.status[-1].velocity.x == .5)
    assert h.status[-1].local_position_valid


def test_reconnection_needs_new_ground_and_battery_observations(avoidance_node, monkeypatch):
    """Disconnect clears ground and battery evidence while local measurements continue."""
    from mavros_msgs.msg import ExtendedState
    from sensor_msgs.msg import BatteryState

    h = avoidance_node
    h.state.armed, h.height = False, 0.
    battery = h.node.create_publisher(BatteryState, h.mavros + "/battery", 10)
    h.until(lambda: h.status[-1].on_ground and battery.get_subscription_count())
    battery.publish(BatteryState(present=True, voltage=15.5, current=-3., percentage=.75))
    h.until(lambda: h.status[-1].battery_valid)
    extended = h.pubs["extended_state"].publish
    monkeypatch.setattr(h.pubs["extended_state"], "publish", lambda _: None)
    h.state.connected = False
    h.until(lambda: not h.status[-1].fcu_connected)
    h.position_x, h.velocity_x = .625, -.25
    h.until(lambda: h.status[-1].position.x == .625 and h.status[-1].velocity.x == -.25)
    assert h.status[-1].local_position_valid
    assert not h.status[-1].on_ground and not h.status[-1].battery_valid
    h.state.connected = True
    h.until(lambda: h.status[-1].fcu_connected)
    status = h.status[-1]
    assert not status.on_ground and not status.battery_valid
    assert (status.battery_voltage, status.battery_current, status.battery_percentage) == (15.5, -3., .75)
    extended(ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND))
    h.until(lambda: h.status[-1].on_ground)
    assert not h.status[-1].battery_valid
    battery.publish(BatteryState(present=True, voltage=0.))
    h.until(lambda: h.status[-1].battery_voltage == 0.)
    assert not h.status[-1].battery_valid
    battery.publish(BatteryState(present=True, voltage=15.25, current=math.nan, percentage=math.nan))
    h.until(lambda: h.status[-1].battery_voltage == 15.25)
    assert h.status[-1].battery_valid
    assert math.isnan(h.status[-1].battery_current) and math.isnan(h.status[-1].battery_percentage)
