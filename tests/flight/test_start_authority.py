"""Check real service handoffs against separate control terms in a private ROS domain."""
import pytest
from guided_interfaces.msg import CommandResult, ControlStatus, MotionIntent, TrackingSample
from guided_interfaces.srv import AcquireControl, FlightCommand
from mavros_msgs.msg import TimesyncStatus
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from std_msgs.msg import Float64

from tests.support.avoidance_node import avoidance_node

# Every case runs the native executor with synthetic FCU endpoints.
pytestmark = pytest.mark.integration


def _lease(h, *, release=False, source="avoidance-test", duration=3000):
    """Read back the actual grant or release and its owner."""
    request = h.request(AcquireControl)
    request.source_id = source
    request.release, request.lease_duration_ms = release, duration
    response = h.call(h.lease, request)
    assert response.granted, response.message
    assert response.owner == ("" if release else source)


def _reboot_while_starting(h):
    """Feed both sides of a clock rollback without waiting for the start to terminate."""
    clock = h.node.create_publisher(TimesyncStatus, h.mavros + "/timesync_status", 10)
    h.until(lambda: clock.get_subscription_count())
    # The best-effort sensor subscription may miss a single sample around DDS discovery.
    for start in (90_000_000_000, 2_000_000_000):
        for sample in range(4):
            clock.publish(TimesyncStatus(remote_timestamp_ns=start + sample * 50_000_000))
            h.spin(.05)


@pytest.mark.parametrize("avoidance_node", [{"control_frequency": 20., "status_frequency": 40.}], indirect=True)
@pytest.mark.parametrize("change", ["renew", "reacquire", "peer", "hold"])
def test_motion_deltas_belong_to_one_uninterrupted_grant(avoidance_node, change):
    """Change ownership between control ticks and compare with ordinary incremental motion."""
    h = avoidance_node
    samples = []
    h.node.create_subscription(TrackingSample, "/avoidance_executor_double_onboard/tracking_sample",
                               samples.append, qos_profile_sensor_data)

    def move(source, x, y):
        """Send one delta with an independent sequence and wait for the accepted ticket."""
        h.sequence += 1
        delta = MotionIntent(lease_generation=h.lease_generation, source_id=source, sequence=h.sequence, ttl_ms=3000)
        delta.header.stamp = h.node.get_clock().now().to_msg()
        delta.velocity_delta.x, delta.velocity_delta.y = x, y
        h.motion.publish(delta)
        h.until(lambda: any(r.sequence == delta.sequence and r.source_id == source and
                            r.status == CommandResult.STATUS_SUCCEEDED for r in h.results))

    h.leased = False
    first = "avoidance-test"
    owner = "peer" if change in ("peer", "hold") else first
    _lease(h)
    move(first, .25, 0.)
    h.until(lambda: samples and samples[-1].reference_velocity.x == .25)
    if change != "renew":
        _lease(h, release=True)
    _lease(h, source=owner)
    if change != "hold":
        move(owner, 0., .25)
    h.spin(.25)
    status = h.status[-1]
    assert status.lease_active and status.lease_owner == owner
    assert status.target_velocity.x == (.25 if change == "renew" else 0.)
    assert status.target_velocity.y == (0. if change == "hold" else .25)
    if change == "hold":
        assert status.control_mode == ControlStatus.MODE_FAILSAFE_HOLD


@pytest.mark.parametrize("change", [
    "renew", "reacquire", "peer", "expiry", "unavailable", "reconnected", "rebooted",
])
def test_guided_reply_cannot_borrow_a_later_grant(avoidance_node, change):
    """Same-source renewal is continuous. A fresh grant cannot validate the old ticket."""
    h = avoidance_node
    gate, calls = Future(), []

    async def guided(request, response):
        """Do not alter the FCU before the delayed mode reply."""
        calls.append(request.custom_mode)
        await gate
        response.mode_sent = True
        return response

    def deny_arm(request, response):
        """Record every request at the fake FCU, including rejected ones."""
        calls.append(("arm", request.value))
        response.success = False
        return response

    h.node.create_service(SetMode, h.mavros + "/set_mode", guided, callback_group=ReentrantCallbackGroup())
    h.node.create_service(CommandBool, h.mavros + "/cmd/arming", deny_arm)
    h.leased = h.state.armed = False
    h.state.mode = "STABILIZE"
    h.until(lambda: not h.status[-1].armed and h.status[-1].autopilot_mode == "STABILIZE")
    _lease(h, duration=600 if change == "expiry" else 3000)
    assert h.execute(strategy=ControlStatus.STRATEGY_STRAIGHT).accepted
    h.until(lambda: calls == ["GUIDED"] and h.results and not h.results[-1].final)
    ticket = h.results[-1].sequence
    if change == "expiry":
        h.until(lambda: not h.status[-1].lease_active)
    elif change in ("reacquire", "peer"):
        _lease(h, release=True)
    elif change in ("unavailable", "reconnected"):
        h.state.connected = False
        h.until(lambda: not h.status[-1].fcu_connected)
        if change == "reconnected":
            h.state.connected = True
            h.until(lambda: h.status[-1].fcu_connected and h.status[-1].thrust_mode_verified)
    elif change == "rebooted":
        # MAVROS can stay connected while the underlying FCU boot clock resets.
        _reboot_while_starting(h)
        h.until(lambda: h.status[-1].thrust_mode_verified)
    _lease(h, source="peer" if change == "peer" else "avoidance-test")
    gate.set_result(True)
    h.state.mode = "GUIDED"
    h.until(lambda: h.status[-1].autopilot_mode == "GUIDED")
    h.spin(.5)
    assert calls == (["GUIDED", ("arm", True)] if change == "renew" else ["GUIDED"])
    finals = [r for r in h.results if r.sequence == ticket and r.final]
    assert len(finals) == 1
    if change == "rebooted":
        assert "飞控会话中断" in finals[0].message
    assert finals[0].status in (CommandResult.STATUS_CANCELLED, CommandResult.STATUS_FAILED)
    assert h.status[-1].waypoint_count == 0 and not h.status[-1].waypoint_configuration_locked


@pytest.mark.parametrize("change", ["reacquire", "armed-reconnect", "armed-reboot", "armed-takeover"])
def test_release_during_arm_cannot_start_climb_after_reacquisition(avoidance_node, change):
    """Delay an arming callback across ownership or a session change with an armed readback."""
    h = avoidance_node
    gate, calls = Future(), []
    alt = h.node.create_publisher(Float64, h.mavros + "/global_position/rel_alt", 10)
    h.node.create_timer(.025, lambda: alt.publish(Float64(data=0.0)))

    async def arm(request, response):
        """Hold the arming response while continuing telemetry."""
        calls.append(("arm", request.value))
        await gate
        response.success = True
        return response

    def climb(request, response):
        """Any call here would spend the expired grant."""
        calls.append(("climb", request.altitude))
        response.success = False
        return response

    h.node.create_service(CommandBool, h.mavros + "/cmd/arming", arm, callback_group=ReentrantCallbackGroup())
    h.node.create_service(CommandTOL, h.mavros + "/cmd/takeoff", climb)
    h.state.armed, h.height = False, 0.
    h.until(lambda: h.status[-1].on_ground and not h.status[-1].armed and alt.get_subscription_count())
    h.spin(.1)
    takeoff = h.request(FlightCommand)
    takeoff.command, takeoff.value, takeoff.ttl_ms = takeoff.COMMAND_TAKEOFF, 1., 3000
    assert h.call(h.flight, takeoff).accepted
    h.until(lambda: calls == [("arm", True)])
    if change == "reacquire":
        h.leased = False
        _lease(h, release=True)
        _lease(h)
    else:
        h.state.armed = True
        h.until(lambda: h.status[-1].armed)
        if change == "armed-takeover":
            h.state.mode = "LOITER"
            h.until(lambda: h.status[-1].autopilot_mode == "LOITER")
            h.state.mode = "GUIDED"
            h.until(lambda: h.status[-1].autopilot_mode == "GUIDED")
        elif change == "armed-reconnect":
            h.state.connected = False
            h.until(lambda: not h.status[-1].fcu_connected and h.status[-1].armed)
            h.state.connected = True
        else:
            _reboot_while_starting(h)
        h.until(lambda: h.status[-1].fcu_connected and h.status[-1].thrust_mode_verified)
    gate.set_result(True)
    h.state.armed = True
    h.until(lambda: h.status[-1].armed and h.status[-1].lease_active)
    h.spin(.5)
    assert calls == [("arm", True)]
    if change == "armed-reboot":
        assert any(r.sequence == takeoff.sequence and r.final and "飞控会话中断" in r.message for r in h.results)
    assert [r.status for r in h.results if r.sequence == takeoff.sequence and r.final] == [
        CommandResult.STATUS_CANCELLED]


def test_reboot_preparation_cannot_borrow_a_new_grant(avoidance_node):
    """Allow the preflight query, then change lease before sending the actual reboot request."""
    from mavros_msgs.srv import CommandLong

    h = avoidance_node
    h.state.armed = h.leased = False
    commands = []
    clock = h.node.create_publisher(TimesyncStatus, h.mavros + "/timesync_status", 10)

    def command(request, response):
        """Record every command on the fictitious MAVROS endpoint."""
        commands.append(request.command)
        response.success = True
        return response

    def tick():
        """Feed a continuous FCU clock without supplying the pending origin."""
        clock.publish(TimesyncStatus(remote_timestamp_ns=h.node.get_clock().now().nanoseconds))

    h.node.create_service(CommandLong, h.mavros + "/cmd/command", command)
    h.node.create_timer(.05, tick)
    h.until(lambda: clock.get_subscription_count() and h.status[-1].on_ground)
    h.spin(.25)
    _lease(h, duration=5000)
    reboot = h.request(FlightCommand)
    reboot.command, reboot.ttl_ms = reboot.COMMAND_REBOOT_FCU, 3000
    assert h.call(h.flight, reboot).accepted
    h.until(lambda: 512 in commands)  # MAV_CMD_REQUEST_MESSAGE only.
    _lease(h, release=True)
    _lease(h, duration=5000)
    h.spin(3.3)  # Beyond the preparation timeout.
    assert 246 not in commands  # MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN.
    assert not h.status[-1].reboot_in_progress and h.status[-1].lease_active
    assert [r.status for r in h.results if r.sequence == reboot.sequence and r.final] == [
        CommandResult.STATUS_FAILED]
