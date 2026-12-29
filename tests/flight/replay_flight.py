"""Explicit legacy A/B and F1–F4 replays against fictitious ROS peers only.

Run with --tests in the isolated environment. Unresolved contracts fail visibly.
"""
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
    assert end - start >= delay_ms * 1_000_000
    assert len(samples) >= 2 and gap_ms < 2000  # Native State timeout, distinct from pose timeout.
    assert outputs > 0 and status.local_position_valid and status.lease_active
    assert not modes and status.controller_active, status.failsafe_reason
