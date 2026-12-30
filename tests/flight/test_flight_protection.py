"""Exercise A/B and F2–F6 with isolated ROS peers and the native flight executor."""
import time

import pytest
from guided_interfaces.msg import CommandResult, ControlStatus
from guided_interfaces.srv import AcquireControl, FlightCommand
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from std_msgs.msg import String

from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings
from tests.support.publish_delay import publish_delay_library

pytestmark = pytest.mark.integration


def _record_modes(h, *, sent=True, gate=None):
    """Hold a single response if requested, without pausing telemetry or changing FCU mode."""
    calls = []

    async def mode(request, response):
        calls.append(request.custom_mode)
        if gate is not None:
            await gate
        response.mode_sent = sent
        return response

    h.node.create_service(SetMode, h.mavros + "/set_mode", mode, callback_group=ReentrantCallbackGroup())
    return calls


def _results(h, source, sequence, command):
    """Keep progress and terminal events for just one accepted command."""
    return [r for r in h.results if (r.source_id, r.sequence, r.command) == (source, sequence, command)]


@pytest.mark.parametrize("release", [False, True], ids=["retained", "released"])
def test_a_delayed_guided_reply_requires_current_lease(avoidance_node, release):
    """After a confirmed release, an old GUIDED reply must not start a new arming request."""
    h = avoidance_node
    reply = Future()
    modes = _record_modes(h, gate=reply)
    arms = []

    def deny_arm(request, response):
        arms.append(request.value)
        response.success = False
        return response

    h.node.create_service(CommandBool, h.mavros + "/cmd/arming", deny_arm)
    h.state.armed, h.state.mode = False, "STABILIZE"
    h.until(lambda: h.status[-1].on_ground and not h.status[-1].armed
            and h.status[-1].autopilot_mode == "STABILIZE" and h.status[-1].lease_active)
    assert h.execute(strategy=ControlStatus.STRATEGY_STRAIGHT).accepted
    h.until(lambda: modes == ["GUIDED"])
    if release:
        h.leased = False
        request = h.request(AcquireControl)
        request.release, request.lease_duration_ms = True, 3000
        assert h.call(h.lease, request).granted
        h.until(lambda: not h.status[-1].lease_active and not h.status[-1].lease_owner)
    assert not arms
    reply.set_result(None)
    h.state.mode = "GUIDED"
    h.until(lambda: h.status[-1].autopilot_mode == "GUIDED")
    h.spin(.5)
    assert h.status[-1].lease_active == (not release)
    assert arms == ([] if release else [True])


@pytest.mark.parametrize("outcome", ["missing", "rejected", "landed", "disconnected"])
def test_b_land_needs_fcu_evidence(avoidance_node, monkeypatch, outcome):
    """Distinguish refusal, delivery, confirmed touchdown and disconnected disarm."""
    h = avoidance_node
    if outcome == "missing":
        assert h.node.count_services(h.mavros + "/set_mode") == 0
    else:
        modes = _record_modes(h, sent=outcome != "rejected")
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.status[-1].controller_active and h.attitudes)
    request = h.request(FlightCommand)
    request.command, request.ttl_ms = request.COMMAND_LAND, 3000
    assert h.call(h.flight, request).accepted

    def results():
        return _results(h, request.source_id, request.sequence, "land")

    if outcome in ("missing", "rejected"):
        h.until(lambda: any(r.final for r in results()))
        if outcome == "rejected":
            assert modes == ["LAND"]
        assert [r.status for r in results() if r.final] == [CommandResult.STATUS_FAILED]
        before = len(h.attitudes)
        h.spin(.7)
        status = h.status[-1]
        assert status.fcu_connected and status.autopilot_mode == "GUIDED" and status.armed
        # Only check stale LAND reporting. Output recovery/retry policy still needs review.
        assert status.control_mode != ControlStatus.MODE_LAND, (
            f"{status.autopilot_mode=}, {status.controller_active=}, "
            f"attitudes={len(h.attitudes) - before}, {results()[-1].message}")
        return

    # Request and delivery progress are separate. Wait for both before injecting disarm.
    h.until(lambda: modes == ["LAND"] and len(results()) >= 2)
    assert all(not r.final and r.status == CommandResult.STATUS_RUNNING for r in results())
    assert h.status[-1].armed and not h.status[-1].on_ground
    if outcome == "landed":
        h.state.mode = "LAND"
        h.until(lambda: h.status[-1].autopilot_mode == "LAND")
    else:
        # The common double otherwise manufactures a ground indication on every disarm.
        monkeypatch.setattr(h.pubs["extended_state"], "publish", lambda _: None)
        h.state.connected = False
    h.state.armed = False
    h.until(lambda: not h.status[-1].armed and h.status[-1].fcu_connected == (outcome == "landed"))
    h.spin(.5)
    assert h.status[-1].on_ground == (outcome == "landed")
    finals = [r.status for r in results() if r.final]
    if outcome == "landed":
        assert finals == [CommandResult.STATUS_SUCCEEDED]
    else:
        assert CommandResult.STATUS_SUCCEEDED not in finals


def test_f2_incomplete_navigation_must_not_replace_identity(navigation_node):
    """Missing localization and TF age must not promote an unlocalized map to ready odom."""
    h = navigation_node
    h.localized = False
    h.nav_enabled = True
    h.until(lambda: h.status[-1].navigation_frame == "map" and h.status[-1].navigation_map
            and not h.status[-1].navigation_ready)
    h.nav_enabled = False
    previous_map = h.status[-1].navigation_map
    before = len(h.status)
    h.nav_status_pub.publish(String(data='{"mode":"odom","session_id":"changed","map_path":""}'))
    h.spin(.5)
    observed = {(s.navigation_frame, s.navigation_map, s.navigation_ready) for s in h.status[before:]}
    assert observed == {("map", previous_map, False)}


@pytest.mark.parametrize("change", ["cancel", "mode", "disarm"])
def test_f3_interrupted_waypoint_gets_one_terminal_result(avoidance_node, change):
    """An interrupted running ticket must be closed by a single non-success result."""
    h = avoidance_node
    assert h.execute(strategy=ControlStatus.STRATEGY_STRAIGHT).accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)
    source, ticket = h.status[-1].lease_owner, h.status[-1].active_command_sequence

    def results():
        return _results(h, source, ticket, "waypoints")

    h.until(lambda: any(not r.final and r.status == CommandResult.STATUS_RUNNING for r in results()))
    if change == "mode":
        h.state.mode = "LOITER"
    elif change == "disarm":
        h.state.armed = False
    else:
        assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
    h.until(lambda: h.status[-1].waypoint_count == 0)
    h.spin(1.2)
    assert h.status[-1].armed == (change != "disarm")
    assert h.status[-1].autopilot_mode == ("LOITER" if change == "mode" else "GUIDED")
    assert h.status[-1].controller_active == (change == "cancel")
    finals = [r.status for r in results() if r.final]
    assert len(finals) == 1, [(r.sequence, r.message) for r in results()]
    assert finals[0] in (CommandResult.STATUS_CANCELLED, CommandResult.STATUS_FAILED)


@pytest.mark.parametrize("delay_ms", [450, 2300, None], ids=["short", "long", "state-loss"])
def test_f4_status_stall_vs_real_state_loss(delay_ms, publish_delay_library, tmp_path, monkeypatch, request):
    """Probe FCU State independently of the native node blocked in status publication."""
    trigger = tmp_path / "trigger"
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    if delay_ms is not None:
        monkeypatch.setenv("LD_PRELOAD", str(publish_delay_library))
        monkeypatch.setenv("ONBOARD_TEST_TRIGGER", str(trigger))
        monkeypatch.setenv("ONBOARD_TEST_TOPIC", "/avoidance_executor_double_onboard/status")
        monkeypatch.setenv("ONBOARD_TEST_DELAY_MS", str(delay_ms))
    h = request.getfixturevalue("avoidance_node")
    modes = _record_modes(h)
    times = []
    h.node.create_subscription(State, h.mavros + "/state", lambda _: times.append(time.monotonic_ns()), 10)
    assert h.execute(strategy=ControlStatus.STRATEGY_STRAIGHT).accepted
    h.until(lambda: h.status[-1].controller_active and h.attitudes and times)
    if delay_ms is None:
        # Stop State alone. The pose, velocity, and lease publishers keep running.
        monkeypatch.setattr(h.pubs["state"], "publish", lambda _: None)
        h.until(lambda: modes and not h.status[-1].fcu_connected)
        assert modes == ["LAND"]
        assert h.status[-1].local_position_valid and h.status[-1].lease_active
        assert h.status[-1].failsafe_reason == "飞控状态遥测超时或连接中断"
        return

    trigger.touch()
    h.until(lambda: trigger.with_suffix(".entered").exists())
    status_count = len(h.status)
    before = len(h.attitudes)
    h.until(lambda: trigger.with_suffix(".returned").exists())
    outputs = len(h.attitudes) - before
    h.spin(.65)  # Drain the pre-stall status and observe fresh post-stall publications.
    assert len(h.status) >= status_count + 2
    start, end = (int(trigger.with_suffix(s).read_text()) for s in (".entered", ".returned"))
    samples = [t for t in times if start <= t <= end]
    boundaries = [start, *samples, end]
    gap_ms = max(b - a for a, b in zip(boundaries, boundaries[1:])) / 1e6
    status = h.status[-1]
    print(f"F4 {delay_ms} ms: State count={len(samples)}, max gap={gap_ms:.2f} ms, "
          f"attitudes={outputs}, modes={modes}, reason={status.failsafe_reason!r}")
    log, = (tmp_path / "ros").glob("onboard-control-diagnostics-*.log")

    def state_samples():
        """Use the native callback's monotonic entry, independently of wall-clock offsets."""
        return [dict(field.split("=", 1) for field in line.split()[1:])
                for line in log.read_text().splitlines() if "stream=state " in line]

    h.until(lambda: "slow_operation=status_publish" in log.read_text() and state_samples(), 3.)
    observed = min(state_samples(), key=lambda s: abs(int(s["entered_steady_ns"]) - end))
    print(f"status_publish={start}..{end}, state={observed}")
    assert end - start >= delay_ms * 1_000_000
    assert len(samples) >= 2 and gap_ms < 2000  # Native State timeout, distinct from pose timeout.
    assert outputs > 0 and status.local_position_valid and status.lease_active
    assert not modes and status.controller_active, status.failsafe_reason
    assert start <= int(observed["entered_steady_ns"]) <= end


@pytest.mark.parametrize("case", ["land", "conflict", "loss", "outage"])
def test_f4_land_during_status_stall(case, publish_delay_library, tmp_path, request, monkeypatch):
    """Measure wire handover latency and end-of-stall ordering under identical input schedules."""
    trigger = tmp_path / "trigger"
    monkeypatch.setenv("LD_PRELOAD", str(publish_delay_library))
    monkeypatch.setenv("ONBOARD_TEST_TRIGGER", str(trigger))
    monkeypatch.setenv("ONBOARD_TEST_TOPIC", "/avoidance_executor_double_onboard/status")
    delay_ms = 2300  # Longer than the State timeout and multiple status maintenance periods.
    monkeypatch.setenv("ONBOARD_TEST_DELAY_MS", str(delay_ms))
    h = request.getfixturevalue("avoidance_node")
    modes = _record_modes(h)
    assert h.execute(strategy=0).accepted
    h.until(lambda: h.status[-1].controller_active and h.attitudes)
    trigger.touch()
    entered, returned = trigger.with_suffix(".entered"), trigger.with_suffix(".returned")
    h.until(entered.exists)
    start = time.monotonic_ns()
    begin = len(h.attitudes)
    if case == "land":
        response = h.command(FlightCommand.Request.COMMAND_LAND)
        assert response.accepted, response.message
    elif case == "conflict":
        # Repeated graph checks must still see a second setpoint writer during the blocked send.
        from mavros_msgs.msg import AttitudeTarget

        rival = h.node.create_publisher(AttitudeTarget, h.mavros + "/setpoint_raw/attitude", 1)
    else:
        with monkeypatch.context() as pause:
            silent = ["state"]
            if case == "outage":
                silent.extend(["extended_state", "local_position/pose", "local_position/velocity_local"])
            for name in silent:
                pause.setattr(h.pubs[name], "publish", lambda _: None)
            # Cross the two-second State or half-second pose timeout before restoring the streams.
            h.spin(2.38 if case == "loss" else 1.25)
    h.until(lambda: returned.exists() and modes)
    if case == "conflict":
        h.node.destroy_publisher(rival)
    h.spin(.5)
    sent = int(trigger.with_suffix(".land_sent").read_text())
    starts = [s.header.stamp.sec * 10**9 + s.header.stamp.nanosec for s in h.status]
    gaps = [(b - a) / 1e6 for a, b in zip(starts, starts[1:])]
    print("F4", case, "land_ms", round((sent - start) / 1e6, 2), "status_gap_ms", round(max(gaps), 3),
          "attitudes", len(h.attitudes) - begin, "modes", modes, "last", h.status[-1].failsafe_reason,
          "before_status_return", sent < int(returned.read_text()),
          "late_output", trigger.with_suffix(".late_attitude").exists())
    assert modes == ["LAND"]
    assert min(gaps) > 0 and not trigger.with_suffix(".late_attitude").exists()
    # Source timestamps skip superseded frames instead of replaying the blocked interval.
    assert max(gaps) > delay_ms / 2 and not h.status[-1].controller_active
    if case == "conflict":
        assert h.status[-1].failsafe_reason == "检测到多个姿态 setpoint 发布者"
    if case == "loss":
        assert h.status[-1].failsafe_reason == "飞控状态遥测超时或连接中断"
    if case == "outage":
        assert h.status[-1].local_position_valid
        assert h.status[-1].failsafe_reason == "本地位置或速度遥测无效/超时"
    assert sent < int(returned.read_text())


@pytest.mark.parametrize("release", [False, True], ids=["expired", "released"])
def test_f5_overdue_heartbeat_cannot_renew_lease(avoidance_node, release):
    """Compare an overdue heartbeat after expiry with explicit release."""
    from guided_interfaces.msg import ControlHeartbeat

    h = avoidance_node
    h.state.armed, h.leased = False, False
    h.until(lambda: h.status[-1].on_ground and not h.status[-1].armed
            and h.heartbeat.get_subscription_count())
    request = h.request(AcquireControl)
    request.sequence, request.lease_duration_ms = 100, 1500
    assert h.call(h.lease, request).granted
    h.until(lambda: h.status[-1].lease_active and h.status[-1].lease_remaining_ms <= 1500)
    if release:
        request.release, request.sequence = True, 102
        assert h.call(h.lease, request).granted
    delayed = ControlHeartbeat(source_id=request.source_id, sequence=request.sequence + 1,
                               lease_generation=request.lease_generation, lease_duration_ms=1500)
    delayed.header.stamp = h.node.get_clock().now().to_msg()
    h.until(lambda: not h.status[-1].lease_active)
    h.spin(.25)
    assert not h.status[-1].lease_active
    h.heartbeat.publish(delayed)
    start = len(h.status)
    h.until(lambda: len(h.status) >= start + 3)
    assert not h.status[-1].lease_active, (h.status[-1].lease_owner, h.status[-1].lease_remaining_ms)


@pytest.mark.parametrize("interrupt", [False, True], ids=["continuous", "ground-gap"])
def test_f6_recovery_needs_continuous_ground_evidence(avoidance_node, monkeypatch, interrupt):
    """Observe an external boot-clock rollback while only the landing indication changes."""
    from geographic_msgs.msg import GeoPointStamped
    from mavros_msgs.msg import ExtendedState, TimesyncStatus
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time

    h = avoidance_node
    h.state.armed, h.height = False, 0.
    ground = ExtendedState(landed_state=1)
    publish_ground = h.pubs["extended_state"].publish
    monkeypatch.setattr(h.pubs["extended_state"], "publish", lambda _: publish_ground(ground))
    clock = h.node.create_publisher(TimesyncStatus, h.mavros + "/timesync_status", 10)
    origin = h.node.create_publisher(GeoPointStamped, h.mavros + "/global_position/gp_origin",
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    boot = 100_000_000_000

    def tick():
        nonlocal boot
        boot += 50_000_000
        clock.publish(TimesyncStatus(remote_timestamp_ns=boot))
        origin.publish(GeoPointStamped())

    h.node.create_timer(.05, tick)
    h.until(lambda: clock.get_subscription_count() and origin.get_subscription_count()
            and not h.status[-1].armed and h.status[-1].on_ground)
    h.spin(.3)
    resumed = h.node.get_clock().now()
    boot = 500_000_000
    h.until(lambda: h.status[-1].reboot_in_progress)
    h.until(lambda: h.status[-1].on_ground and h.status[-1].thrust_mode_verified
            and h.status[-1].message_rates_configured)
    blocked = h.command(255)
    assert not blocked.accepted and blocked.message == "飞控重启/恢复进行中，禁止飞行和原点命令"
    h.spin(1.2)
    assert h.status[-1].reboot_in_progress
    if interrupt:
        ground.landed_state = 0
        h.until(lambda: not h.status[-1].on_ground)
        h.spin(2.5)
        assert h.status[-1].reboot_in_progress
        resumed = h.node.get_clock().now()
        ground.landed_state = 1
    h.until(lambda: not h.status[-1].reboot_in_progress)
    assert h.status[-1].on_ground and not h.status[-1].armed
    assert "控制链路成功恢复" in h.status[-1].status_message
    elapsed = (Time.from_msg(h.status[-1].header.stamp) - resumed).nanoseconds
    assert elapsed >= 2_000_000_000, f"Recovery completed after {elapsed / 1e9:.3f} s"
