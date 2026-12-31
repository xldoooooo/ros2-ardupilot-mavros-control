"""Exercise path-following selection and stale position values on isolated MAVROS topics."""
# ruff: noqa: F401,F811  # pytest resolves the imported fixture by parameter name.
import time

import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import point

pytestmark = pytest.mark.integration

# Straight-flight limits in m/s and m/s², shared with the line strategy.
SPEED = .7
ACCELERATION = .35


def submit(h, strategy, generator, tracking):
    """Use the production waypoint service, including the line protocol handshake."""
    from guided_interfaces.srv import ExecuteWaypoints

    req = h.request(ExecuteWaypoints)
    req.ttl_ms = 3000
    req.flight_strategy = strategy
    if strategy == req.STRATEGY_LINE_FOLLOW:
        req.line_follow_protocol = req.LINE_FOLLOW_PROTOCOL
    req.reference_generator, req.tracking_controller = generator, tracking
    # A long horizontal leg keeps endpoint braking outside the observation window.
    req.waypoints = [point(12., calibration=False)]
    return h.call(h.waypoints, req)


def test_path_following_rejects_incompatible_methods(avoidance_node):
    """An unsupported selection must not acquire the lock or start the planner."""
    from guided_interfaces.srv import ExecuteWaypoints

    h, req = avoidance_node, ExecuteWaypoints.Request
    for strategy, tracking in [
        (req.STRATEGY_STRAIGHT, req.TRACKING_POSITION_PD_DOB),
        (req.STRATEGY_LINE_FOLLOW, req.TRACKING_POSITION_PD_DOB),
        (req.STRATEGY_AVOID, req.TRACKING_TRAJECTORY_PD_DOB),
        (req.STRATEGY_HOVER_ON_OBSTACLE, req.TRACKING_TRAJECTORY_PD_DOB),
    ]:
        refused = submit(h, strategy, req.REFERENCE_PATH_FOLLOW, tracking)
        assert not refused.accepted and "路径跟随" in refused.message
    count = len(h.status)
    h.until(lambda: len(h.status) > count)
    assert not h.status[-1].waypoint_configuration_locked and not h.requests


@pytest.mark.parametrize("avoidance_node", [{
    "straight_max_velocity_xy": SPEED,
    "straight_max_acceleration_xy": ACCELERATION,
}], indirect=True)
@pytest.mark.parametrize("strategy,fault_speed", [
    pytest.param(0, SPEED, id="straight"),
    pytest.param(3, SPEED, id="line-without-camera"),
    pytest.param(0, 0., id="straight-zero-velocity"),
])
def test_fresh_but_stuck_position(avoidance_node, monkeypatch, strategy, fault_speed):
    """Freeze along-track progress at cruise, keeping fresh pose and velocity messages."""
    from guided_interfaces.msg import ControlStatus as Status

    h = avoidance_node
    samples = h.tracking_samples()
    pose = h.pubs["local_position/pose"]
    publish = pose.publish
    last = time.monotonic()
    stuck = False

    def measure(message):
        """Integrate measured speed until the fault, then add a small lateral offset."""
        nonlocal last
        now = time.monotonic()
        if stuck:
            h.velocity_x = fault_speed
            message.pose.position.y = .1
        elif samples:
            h.position_x += (now - last) * h.velocity_x
            h.velocity_x = samples[-1].reference_velocity.x
        last = now
        message.pose.position.x = h.position_x
        message.header.stamp = h.node.get_clock().now().to_msg()
        publish(message)

    monkeypatch.setattr(pose, "publish", measure)
    generator, tracking = Status.REFERENCE_PATH_FOLLOW, Status.TRACKING_TRAJECTORY_PD_DOB
    assert submit(h, strategy, generator, tracking).accepted
    h.until(lambda: h.status[-1].control_mode == Status.MODE_WAYPOINT)
    refused = submit(h, strategy, Status.REFERENCE_JERK_LIMITED_S_CURVE, tracking)
    assert not refused.accepted and "禁止修改" in refused.message
    h.until(lambda: samples and abs(samples[-1].velocity.x - SPEED) < 1e-6, 8)
    s = h.status[-1]
    assert s.waypoint_configuration_locked and s.flight_strategy == strategy
    assert s.locked_reference_generator == s.active_reference_generator == generator
    assert s.locked_tracking_controller == s.active_tracking_controller == tracking
    if strategy == Status.STRATEGY_LINE_FOLLOW:
        assert "未配置" in s.line_follow_detail
    assert not h.requests and h.position_x > 0.

    stuck = True
    first = len(samples)
    timeout = s.pose_timeout_seconds
    h.spin(3 * timeout)
    # The offset marks the first frozen pose consumed by the controller.
    fault = [s for s in samples[first:] if s.position.y > 0. and s.velocity.x == fault_speed]
    active = [s for s in fault if s.control_mode == Status.MODE_WAYPOINT]
    assert active
    assert any(s.mapped_acceleration.y < 0. for s in active)
    assert max(abs(s.reference_position.x - s.position.x) for s in active) < 1e-6
    assert max(s.mapped_acceleration.x for s in active) <= ACCELERATION + 1e-6
    # The no-progress guard shares the pose timeout. Allow it to brake or abort.
    terminal = [r for r in h.results if r.final and r.command == "waypoints"]
    assert all(r.status in (r.STATUS_FAILED, r.STATUS_CANCELLED) for r in terminal)
    assert terminal or fault[-1].monotonic_s - fault[0].monotonic_s > 2 * timeout
    after_guard = [s for s in fault if s.monotonic_s - fault[0].monotonic_s > 1.5 * timeout]
    if after_guard:
        assert max(s.mapped_acceleration.x for s in after_guard) <= 1e-6
