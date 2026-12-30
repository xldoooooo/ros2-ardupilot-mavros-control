"""Observe arrival behavior after warnings in isolated ROS."""

import pytest
from guided_interfaces.msg import VideoCapture, Waypoint
from guided_interfaces.srv import ExecuteWaypoints, FlightCommand

from tests.support.avoidance_node import avoidance_node

pytestmark = pytest.mark.integration


@pytest.mark.parametrize("avoidance_node", [{
    "waypoint_hold_seconds": .2,
    "waypoint_arrival_failure_limit": 2,
    "waypoint_arrival_retry_interval_seconds": .15,
}], indirect=True)
@pytest.mark.parametrize("event", ["restabilize", "cancel", "unstable"])
def test_observe_arrival_after_warning(avoidance_node, event):
    """Compare recovery, cancellation and persistent drift without deciding the warning policy."""
    h = avoidance_node
    captured = []
    h.node.create_subscription(VideoCapture, "/video_service/capture", captured.append, 10)
    # Enter the waypoint slowly enough to start, but above the capture speed limit.
    h.velocity_x = .11
    h.until(lambda: h.status[-1].velocity.x == .11)
    request = h.request(ExecuteWaypoints)
    request.ttl_ms = 3000
    for x in (.1, 3.):
        point = Waypoint(is_inspection=True)
        point.position.x, point.position.z = x, h.height
        request.waypoints.append(point)
    assert h.call(h.waypoints, request).accepted
    h.until(lambda: h.status[-1].vehicle_abnormal and h.status[-1].waypoint_arrival_failure_count == 2)
    assert not captured and h.status[-1].waypoint_index == 1
    if event == "cancel":
        assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
    if event != "unstable":
        h.velocity_x = 0.
    h.spin(.75)
    status = h.status[-1]
    terminal = [r.status for r in h.results if r.sequence == request.sequence and r.final]
    print(f"arrival {event} index={status.waypoint_index} failures={status.waypoint_arrival_failure_count} "
          f"flag={status.vehicle_abnormal} photos={len(captured)} terminal={terminal}")
    assert status.vehicle_abnormal
    if event != "restabilize":
        assert not captured
