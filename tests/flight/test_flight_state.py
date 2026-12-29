"""Pin the waypoint and motion state transitions of the real isolated executor."""
import pytest

from tests.support.avoidance_node import avoidance_node

pytestmark = pytest.mark.integration


@pytest.mark.parametrize("avoidance_node", [{
    "waypoint_start_failure_limit": 2, "waypoint_start_retry_interval_seconds": .1,
}], indirect=True)
def test_start_failure_latches_until_new_task_and_disarm_releases_configuration(avoidance_node):
    """A new low speed cannot restart a failed attempt. Only disarm unlocks a different profile."""
    from guided_interfaces.msg import CommandResult, ControlStatus
    from guided_interfaces.srv import FlightCommand

    h = avoidance_node
    h.velocity_x = .3
    h.until(lambda: h.status[-1].velocity.x == .3)
    assert h.execute(strategy=0, generator=2).accepted
    h.until(lambda: h.status[-1].vehicle_abnormal and len(h.results) >= 3)
    progress = [r for r in h.results if r.command == "waypoints"]
    assert [(r.waypoint_index, r.waypoint_count, r.status, r.final) for r in progress] == [
        (0, 1, CommandResult.STATUS_RUNNING, False)] * 3
    assert "1/2" in progress[1].message and "连续 2 次" in progress[2].message
    h.velocity_x = .2
    h.until(lambda: h.status[-1].velocity.x == .2)
    h.spin(.2)  # Two retry periods with the exact inclusive start speed.
    assert h.status[-1].control_mode == ControlStatus.MODE_HOVER
    assert h.status[-1].target_position.x == 0. and h.status[-1].waypoint_arrival_failure_count == 0
    assert not h.command(FlightCommand.Request.COMMAND_CLEAR_ABNORMAL).accepted
    assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
    assert not h.execute(strategy=0, generator=1).accepted
    h.state.armed = False
    h.until(lambda: not h.status[-1].armed and not h.status[-1].waypoint_configuration_locked)
    assert h.command(FlightCommand.Request.COMMAND_CLEAR_ABNORMAL).accepted
    h.state.armed = True
    h.until(lambda: h.status[-1].armed and not h.status[-1].vehicle_abnormal)
    assert h.execute(strategy=0, generator=1).accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)
    assert h.status[-1].locked_reference_generator == 1


@pytest.mark.parametrize("avoidance_node", [{
    "max_velocity_xy": .5, "max_velocity_z": .25, "max_yaw_rate": .4,
    "max_reference_error_xy": .15, "max_reference_error_z": .12,
}], indirect=True)
def test_motion_integrates_each_control_sample_and_hover_reanchors(avoidance_node):
    """Use the controller's own dt to compare every intermediate target, including the clamps."""
    from guided_interfaces.msg import ControlStatus, MotionIntent, TrackingSample
    from guided_interfaces.srv import FlightCommand
    from rclpy.qos import qos_profile_sensor_data

    h = avoidance_node
    samples = []
    h.node.create_subscription(TrackingSample, "/avoidance_executor_double_onboard/tracking_sample",
                               samples.append, qos_profile_sensor_data)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: samples and samples[-1].control_mode == ControlStatus.MODE_HOVER)

    def move(x, y, z, yaw_rate):
        h.sequence += 1
        message = MotionIntent(source_id="avoidance-test", sequence=h.sequence, ttl_ms=3000)
        message.header.stamp = h.node.get_clock().now().to_msg()
        message.velocity_delta.x, message.velocity_delta.y, message.velocity_delta.z = x, y, z
        message.yaw_rate_delta = yaw_rate
        h.motion.publish(message)

    move(3., 4., .8, 1.)
    h.until(lambda: h.status[-1].target_position.z == 1.12 and
            samples[-1].reference_position.z == 1.12)
    assert h.status[-1].target_yaw_rate == .4
    elapsed = 0.
    for previous, sample in zip(samples, samples[1:]):
        if sample.control_mode != ControlStatus.MODE_MOTION:
            continue
        assert sample.sequence == previous.sequence + 1
        elapsed += sample.dt_s
        p, v, a = sample.reference_position, sample.reference_velocity, sample.reference_acceleration
        assert (p.x, p.y, p.z) == pytest.approx((
            min(.09, .3 * elapsed), min(.12, .4 * elapsed), min(1.12, 1. + .25 * elapsed)))
        assert (v.x, v.y, v.z) == pytest.approx((.3, .4, .25))
        assert (a.x, a.y, a.z) == (0., 0., 0.)
        assert sample.reference_yaw == pytest.approx(.4 * elapsed)
    assert elapsed >= .48
    move(0., 0., -.25, -.4)
    h.until(lambda: h.status[-1].target_yaw_rate == 0. and h.status[-1].target_velocity.z == 0.)
    assert h.status[-1].target_position.z == 1.12
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_HOVER)
    assert h.status[-1].target_position == h.status[-1].position
    assert h.status[-1].target_yaw == h.status[-1].yaw
