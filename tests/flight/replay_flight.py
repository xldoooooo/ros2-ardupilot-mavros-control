"""Observe flight policy and arrival behavior in isolated ROS."""

import pytest
from guided_interfaces.msg import VideoCapture, Waypoint
from guided_interfaces.srv import AcquireControl, ExecuteWaypoints, FlightCommand

from tests.support.avoidance_node import avoidance_node

pytestmark = pytest.mark.integration


@pytest.mark.parametrize("handover", [
    "renew", "released", "reacquire", "peer", "expired", "spent", "clock-step",
])
def test_a_candidate_lease_boundary_for_first_delivery(avoidance_node, handover):
    """Contrast an old first delivery with a new command after a small sender clock step."""
    h = avoidance_node
    h.leased = False

    def lease(*, release=False, source="avoidance-test"):
        """Check each explicit transition on the real node, without background heartbeats."""
        grant = h.request(AcquireControl)
        grant.source_id = source
        grant.release, grant.lease_duration_ms = release, 3000
        state = h.call(h.lease, grant)
        assert state.granted and state.owner == ("" if release else source)

    lease()
    stamp = h.node.get_clock().now().to_msg()

    def make_hover():
        """Flight tickets and lease sequences have independent counters on a real client."""
        return FlightCommand.Request(
            source_id="avoidance-test", sequence=1, command=FlightCommand.Request.COMMAND_HOVER,
            ttl_ms=1500, stamp=stamp,
        )

    command = None if handover == "clock-step" else make_hover()
    if handover == "spent":
        assert h.call(h.flight, command).accepted
    h.spin(.08)
    if handover != "renew":
        lease(release=True)
    if handover != "released":
        lease(source="peer" if handover == "peer" else "avoidance-test")
    h.spin(1.55 if handover == "expired" else .06)
    if handover == "clock-step":
        # The existing wire format cannot tell a ~140 ms clock step from a delayed request.
        command = make_hover()
    reply = h.call(h.flight, command)
    h.spin(.18)
    print("first-delivery", handover, command.sequence, reply.accepted, reply.message,
          h.status[-1].lease_owner, h.status[-1].control_mode, "attitudes", len(h.attitudes))
    # This policy candidate needs an unambiguous grant identity, not a tighter wall-clock gate.
    assert reply.accepted == (handover in ("renew", "clock-step"))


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
