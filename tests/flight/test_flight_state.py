"""Pin the waypoint and motion state transitions of the real isolated executor."""
import pytest

from tests.support.avoidance_node import avoidance_node

pytestmark = pytest.mark.integration


def _delay_mode_reply(h):
    """Keep independent state messages flowing until the test releases a mode response."""
    from mavros_msgs.srv import SetMode
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.task import Future

    reply, calls = Future(), []

    async def mode(request, response):
        calls.append(request.custom_mode)
        response.mode_sent = await reply
        calls.append("returned")
        return response

    h.node.create_service(SetMode, h.mavros + "/set_mode", mode, callback_group=ReentrantCallbackGroup())
    return reply, calls


def test_late_guided_refusal_cannot_close_a_replacement_waypoint(avoidance_node):
    """The old and new tasks share their source and command name, but have different tickets."""
    from guided_interfaces.msg import CommandResult, ControlStatus

    h = avoidance_node
    reply, calls = _delay_mode_reply(h)
    h.state.armed, h.state.mode = False, "STABILIZE"
    h.until(lambda: not h.status[-1].armed and h.status[-1].autopilot_mode == "STABILIZE")
    assert h.execute(strategy=0, generator=0).accepted
    h.until(lambda: calls == ["GUIDED"] and h.results and
            h.status[-1].active_command_sequence == h.results[-1].sequence)
    old = h.status[-1].active_command_sequence
    h.state.armed, h.state.mode = True, "GUIDED"
    h.until(lambda: h.status[-1].armed and h.status[-1].autopilot_mode == "GUIDED")
    assert h.execute(strategy=0, generator=0, goal_x=2.).accepted
    h.until(lambda: h.status[-1].target_position.x == 2. and h.status[-1].active_command_sequence != old)
    new = h.status[-1].active_command_sequence
    reply.set_result(False)
    h.until(lambda: calls == ["GUIDED", "returned"])
    h.position_x = 2.
    h.until(lambda: any(r.sequence == new and r.final for r in h.results))
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_HOVER)
    assert h.status[-1].active_command_sequence == new
    assert [(r.sequence, r.status, r.final) for r in h.results if r.command == "waypoints"] == [
        (old, CommandResult.STATUS_RUNNING, False), (old, CommandResult.STATUS_CANCELLED, True),
        (new, CommandResult.STATUS_RUNNING, False), (new, CommandResult.STATUS_RUNNING, False),
        (new, CommandResult.STATUS_SUCCEEDED, True)]


def test_land_retires_route_before_delivery_and_keeps_ticket_until_disarm(avoidance_node):
    """A mode reply advances LAND. These fixture streams report both disarm and touchdown."""
    from guided_interfaces.msg import CommandResult, ControlStatus
    from guided_interfaces.srv import FlightCommand

    h = avoidance_node
    reply, calls = _delay_mode_reply(h)
    assert h.execute(strategy=0).accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)
    old = h.status[-1].active_command_sequence
    land = h.request(FlightCommand)
    land.command, land.ttl_ms = land.COMMAND_LAND, 3000
    assert h.call(h.flight, land).accepted
    h.until(lambda: calls == ["LAND"] and h.results[-1].sequence == land.sequence and
            h.status[-1].active_command_sequence == land.sequence)
    pending = h.status[-1]
    assert pending.control_mode == ControlStatus.MODE_LAND and not pending.controller_active
    assert pending.waypoint_count == 0 and pending.reference_phase == ControlStatus.REFERENCE_PHASE_IDLE
    assert [(r.sequence, r.status, r.final) for r in h.results[-2:]] == [
        (old, CommandResult.STATUS_CANCELLED, True), (land.sequence, CommandResult.STATUS_RUNNING, False)]
    reply.set_result(True)
    h.until(lambda: len([r for r in h.results if r.sequence == land.sequence]) >= 2)
    assert calls == ["LAND", "returned"]
    assert h.results[-1].status == CommandResult.STATUS_RUNNING and not h.results[-1].final
    h.state.mode = "LAND"
    h.until(lambda: h.status[-1].autopilot_mode == "LAND")
    # A separate reliable event ties readback to this ticket instead of the previous State.
    h.until(lambda: any(r.sequence == land.sequence and not r.final and
                        r.message == "飞控已回读 LAND，等待落地和解除武装" for r in h.results))
    h.state.armed = False
    h.until(lambda: not h.status[-1].armed and h.results[-1].final)
    assert h.status[-1].control_mode == ControlStatus.MODE_IDLE
    assert [(r.status, r.final) for r in h.results if r.sequence == land.sequence] == [
        (CommandResult.STATUS_RUNNING, False), (CommandResult.STATUS_RUNNING, False),
        (CommandResult.STATUS_RUNNING, False),
        (CommandResult.STATUS_SUCCEEDED, True)]


@pytest.mark.parametrize("event", [
    "hover", "disconnect", "external", "guided", "no-mode", "ground-first", "boot", "mode-first", "refused",
])
def test_land_ends_once_even_if_mode_service_replies_late(avoidance_node, monkeypatch, event):
    """A new ticket, a broken session or an external takeover must invalidate old LAND replies."""
    from guided_interfaces.msg import CommandResult, ControlStatus
    from guided_interfaces.srv import FlightCommand
    from mavros_msgs.msg import ExtendedState

    h = avoidance_node
    reply, calls = _delay_mode_reply(h)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)
    request = h.request(FlightCommand)
    request.command, request.ttl_ms = request.COMMAND_LAND, 3000
    assert h.call(h.flight, request).accepted
    h.until(lambda: calls == ["LAND"] and h.status[-1].control_mode == ControlStatus.MODE_LAND)

    def finals():
        """Observe this ticket even after ownership has moved elsewhere."""
        return [r.status for r in h.results if r.sequence == request.sequence and r.final]

    expected = CommandResult.STATUS_CANCELLED
    if event == "hover":
        assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
        h.until(lambda: h.status[-1].controller_active)
    elif event == "disconnect":
        expected = CommandResult.STATUS_FAILED
        h.state.connected = h.state.armed = False
        h.until(lambda: not h.status[-1].fcu_connected)
        h.state.connected, h.state.mode = True, "LAND"
        h.until(lambda: h.status[-1].on_ground)
    elif event == "no-mode":
        # A disconnected or unrelated disarm cannot certify that LAND ran.
        expected = CommandResult.STATUS_FAILED
        h.state.armed = False
        h.until(lambda: h.status[-1].on_ground)
    else:
        h.state.mode = "LAND"
        h.until(lambda: h.status[-1].autopilot_mode == "LAND")
        # An existing or external LAND alone cannot confirm dispatch of this new ticket.
        confirmed = "飞控已回读 LAND，等待落地和解除武装"
        assert not any(r.sequence == request.sequence and r.message == confirmed for r in h.results)
        if event in ("mode-first", "refused"):
            reply.set_result(event == "mode-first")
            h.until(lambda: calls == ["LAND", "returned"])
            if event == "mode-first":
                expected = CommandResult.STATUS_SUCCEEDED
                h.until(lambda: any(r.sequence == request.sequence and not r.final and
                                    r.message == confirmed for r in h.results))
                h.state.armed = False
            else:
                expected = CommandResult.STATUS_FAILED
        elif event in ("external", "guided"):
            h.state.mode = "LOITER" if event == "external" else "GUIDED"
        elif event == "boot":
            from mavros_msgs.msg import TimesyncStatus

            # A new boot can appear online throughout and report a disarmed FCU on the ground.
            expected = CommandResult.STATUS_FAILED
            clock = h.node.create_publisher(TimesyncStatus, h.mavros + "/timesync_status", 10)
            h.until(lambda: clock.get_subscription_count())
            clock.publish(TimesyncStatus(remote_timestamp_ns=100_000_000_000))
            h.spin(.1)
            clock.publish(TimesyncStatus(remote_timestamp_ns=500_000_000))
            h.spin(.2)
            h.state.mode, h.state.armed = "STABILIZE", False
            h.until(lambda: h.status[-1].on_ground and not h.status[-1].armed)
        else:
            expected = CommandResult.STATUS_SUCCEEDED
            publish = h.pubs["extended_state"].publish
            ground = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)
            monkeypatch.setattr(h.pubs["extended_state"], "publish", lambda _: publish(ground))
            h.spin(.25)
            assert h.status[-1].armed and not finals()
            h.state.armed = False
    h.spin(.35)
    if event not in ("mode-first", "refused"):
        reply.set_result(False)
    h.until(lambda: calls == ["LAND", "returned"])
    h.spin(.35)
    assert finals() == [expected]
    if event in ("mode-first", "refused"):
        assert sum(r.sequence == request.sequence and r.message == confirmed for r in h.results) == (
            1 if event == "mode-first" else 0)
    assert h.status[-1].controller_active == (event == "hover")
    assert h.status[-1].control_mode != ControlStatus.MODE_LAND
    if event in ("external", "guided"):
        assert "接管" in h.status[-1].failsafe_reason
        assert not h.command(FlightCommand.Request.COMMAND_LAND).accepted
        assert calls == ["LAND", "returned"]


@pytest.mark.parametrize("avoidance_node", [{"land_confirmation_timeout_seconds": 10.}], indirect=True)
@pytest.mark.parametrize("delivered", [False, True])
def test_land_timeout_is_not_mode_confirmation(avoidance_node, delivered):
    """No ACK and an ACK without a mode change both retire without resuming output or retrying."""
    from guided_interfaces.msg import CommandResult, ControlStatus
    from guided_interfaces.srv import FlightCommand

    h = avoidance_node
    reply, calls = _delay_mode_reply(h)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)
    assert h.command(FlightCommand.Request.COMMAND_LAND).accepted
    h.until(lambda: calls == ["LAND"] and h.status[-1].control_mode == ControlStatus.MODE_LAND)
    stopped = len(h.attitudes)
    if delivered:
        reply.set_result(True)
        h.until(lambda: len([r for r in h.results if r.command == "land"]) == 2)
    h.until(lambda: any(r.command == "land" and r.final for r in h.results), 12.)
    if not delivered:
        reply.set_result(True)
    h.until(lambda: calls == ["LAND", "returned"])
    h.spin(.3)
    assert len(h.attitudes) == stopped and not h.status[-1].controller_active
    assert h.status[-1].autopilot_mode == "GUIDED" and h.status[-1].control_mode == ControlStatus.MODE_IDLE
    results = [r for r in h.results if r.command == "land"]
    assert len(results) == 2 + int(delivered)
    assert [r.status for r in results if r.final] == [CommandResult.STATUS_FAILED]
    assert ("已发送" in results[-1].message) == delivered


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
}], indirect=True)
def test_stick_absolute_rates_release_and_watchdog(avoidance_node):
    """Repeated deflections never add up. Neither timeout nor an explicit stop can be undone by a tail packet."""
    from guided_interfaces.msg import CommandResult, ControlStatus, StickIntent
    from guided_interfaces.srv import FlightCommand

    h = avoidance_node
    publisher = h.node.create_publisher(StickIntent, "/avoidance_executor_double_onboard/stick_intent", 5)
    h.until(lambda: publisher.get_subscription_count() == 1)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted

    def send(*, start=False, centered=False, forward=.3):
        h.sequence += 1
        message = StickIntent(source_id="avoidance-test", lease_generation=h.lease_generation,
                              sequence=h.sequence, start=start)
        message.header.stamp = h.node.get_clock().now().to_msg()
        if not centered:
            message.forward, message.left, message.up, message.yaw_left = forward, -.4, .6, -.5
        publisher.publish(message)
        h.until(lambda: any(r.sequence == message.sequence for r in h.results))
        return next(r.status for r in h.results if r.sequence == message.sequence)

    assert send(start=True, forward=1.2) == CommandResult.STATUS_REJECTED
    assert send(start=True) == send() == CommandResult.STATUS_SUCCEEDED
    accepted = h.results[-1].sequence  # Lease heartbeats advance the fixture's shared counter.
    h.until(lambda: h.status[-1].active_command_sequence == accepted)
    snapshot = h.status[-1]
    v = snapshot.target_velocity
    assert (v.x, v.y, v.z, snapshot.target_yaw_rate) == pytest.approx((.15, -.2, .15, -.2))
    assert send(centered=True) == CommandResult.STATUS_SUCCEEDED
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_HOVER)
    assert send() == CommandResult.STATUS_REJECTED
    assert send(start=True) == CommandResult.STATUS_SUCCEEDED
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_MOTION)
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_HOVER)
    assert h.status[-1].lease_active and h.status[-1].target_velocity.x == h.status[-1].target_yaw_rate == 0.
    assert send() == CommandResult.STATUS_REJECTED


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
        message = MotionIntent(lease_generation=h.lease_generation, source_id="avoidance-test", sequence=h.sequence, ttl_ms=3000)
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
