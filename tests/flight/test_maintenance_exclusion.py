"""Exercise real ground maintenance admission with synthetic clocks, services and scripts only."""
from itertools import permutations

import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings

# Each pair must run against the installed executor, never an external MAVROS graph.
pytestmark = pytest.mark.integration


@pytest.mark.parametrize("first,second", permutations(("switch", "origin", "reboot"), 2))
def test_only_one_ground_maintenance_transaction(navigation_node, first, second):
    """Record script launches and requests, leaving the first maintenance action unsettled."""
    from geographic_msgs.msg import GeoPointStamped
    from guided_interfaces.srv import FlightCommand, SetGpsOrigin, SetNavigationMode
    from mavros_msgs.msg import TimesyncStatus
    from mavros_msgs.srv import CommandLong

    h = navigation_node
    clock = h.node.create_publisher(TimesyncStatus, h.mavros + "/timesync_status", 10)
    origin = h.node.create_client(SetGpsOrigin, h.mavros.replace("_mavros", "_onboard") + "/set_gps_origin")
    writes, commands = [], []
    sub = h.node.create_subscription(GeoPointStamped, h.mavros + "/global_position/set_gp_origin",
                                     writes.append, 10)

    def record(request, response):
        """A reboot must stop at its readback query until the preparation timeout."""
        commands.append(request.command)
        response.success = True
        return response

    def tick():
        """Publish boot-clock evidence while withholding all origin echoes."""
        clock.publish(TimesyncStatus(remote_timestamp_ns=h.node.get_clock().now().nanoseconds))

    def start(action):
        """Submit one unique ticket through the matching ROS service."""
        if action == "switch":
            request = h.request(SetNavigationMode)
            request.ttl_ms, request.mode = 3000, "map"
            return h.call(h.navigation, request)
        if action == "origin":
            request = h.request(SetGpsOrigin)
            request.origin.altitude, request.ttl_ms = 30., 3000
            return h.call(origin, request)
        return h.command(FlightCommand.Request.COMMAND_REBOOT_FCU)

    h.node.create_service(CommandLong, h.mavros + "/cmd/command", record)
    h.node.create_timer(.05, tick)
    h.until(lambda: clock.get_subscription_count() and sub.get_publisher_count()
            and h.status[-1].on_ground and h.navigation.service_is_ready() and origin.service_is_ready())
    h.spin(.25)
    result = start(first)
    assert result.accepted, result.message
    h.until(lambda: h.marker.exists() or writes or commands)
    refused = start(second)
    h.spin(.2)
    assert not refused.accepted and refused.message
    assert h.marker.exists() == (first == "switch")
    # One origin operation publishes five copies and shares the same readback query as reboot.
    assert len(writes) == (5 if first == "origin" else 0)
    assert commands == ([] if first == "switch" else [512])
    assert not h.arm_calls and not h.mode_calls


def test_switch_worker_failure_without_marker_releases_admission(navigation_node):
    """An exited, unsuccessful script without a result file must not strand the old node."""
    from guided_interfaces.srv import SetNavigationMode

    h = navigation_node
    script = h.marker.with_name("fake-navigation-switch.sh")
    script.write_text(f"#!/bin/bash\ntouch '{h.marker}'\nexit 7\n")
    h.until(lambda: h.status[-1].on_ground and h.navigation.service_is_ready())
    request = h.request(SetNavigationMode)
    request.ttl_ms, request.mode = 3000, "map"
    assert h.call(h.navigation, request).accepted
    h.until(lambda: h.marker.exists() and h.status[-1].navigation_ready
            and "定位切换失败" in h.status[-1].status_message, 2.)
    assert "7" in h.status[-1].status_message
    assert not h.failure_marker.exists() and not h.arm_calls
    request = h.request(SetNavigationMode)
    request.ttl_ms, request.mode = 3000, "odom"
    assert h.call(h.navigation, request).accepted
