"""Observe unresolved flight policy choices in isolated ROS, including the explicit F1 candidate."""

import pytest
from guided_interfaces.msg import ControlStatus, VideoCapture, Waypoint
from guided_interfaces.srv import AcquireControl, ExecuteWaypoints, FlightCommand

from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings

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


def test_f1_candidate_external_takeover_ends_map_timer(navigation_node):
    """P3 policy candidate only: do not switch mode after yielding to external LOITER."""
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
def test_f1_observe_overlapping_protections(navigation_node, event):
    """Characterize the independent map timer. Only the policy candidate specifies a new priority."""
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
    if event == "recovered":
        assert not h.mode_calls
    if event == "land":
        assert h.mode_calls == ["LAND"] and outputs == 0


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
