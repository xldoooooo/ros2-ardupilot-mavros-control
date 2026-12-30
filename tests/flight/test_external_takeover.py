"""Exercise pilot handover against the production node with isolated FCU doubles."""

import pytest
from guided_interfaces.msg import CommandResult, ControlStatus, MotionIntent
from guided_interfaces.srv import AcquireControl, FlightCommand

from ground_station_core.upstream.inspection import failure_summary, interruption_reason, operator_feedback
from ground_station_core.vehicle_telemetry import VehicleTelemetry
from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings

pytestmark = pytest.mark.integration


@pytest.mark.parametrize("avoidance_node", [{}, {"initially_connected": False}], indirect=True)
def test_airborne_restart_allows_explicit_control_after_online_guided(avoidance_node):
    """Require the first online FCU report, without inferring a takeover from a restart."""
    h = avoidance_node
    h.until(lambda: h.status[-1].armed and h.status[-1].autopilot_mode == "GUIDED")
    if not h.state.connected:
        # Cached armed GUIDED before the first connection cannot initiate an airborne hold.
        response = h.command(FlightCommand.Request.COMMAND_CANCEL)
        assert not response.accepted and "在线" in response.message
        assert not h.attitudes and not h.status[-1].controller_active
        h.state.connected = True
        h.until(lambda: h.status[-1].fcu_connected and h.status[-1].thrust_mode_verified)
    assert not h.attitudes
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)


@pytest.mark.parametrize("avoidance_node", [{"initially_connected": False}], indirect=True)
def test_offline_origin_without_a_deferred_ground_check_cannot_write(avoidance_node):
    """An immediate write must not share the guarded origin's cold-start exception."""
    from geographic_msgs.msg import GeoPointStamped
    from guided_interfaces.srv import SetGpsOrigin

    h = avoidance_node
    writes = []
    sink = h.node.create_subscription(GeoPointStamped, h.mavros + "/global_position/set_gp_origin",
                                      writes.append, 10)
    client = h.node.create_client(SetGpsOrigin, h.flight.srv_name.rsplit("/", 1)[0] + "/set_gps_origin")
    h.state.armed = False
    h.until(lambda: not h.status[-1].armed and client.service_is_ready() and sink.get_publisher_count())
    assert not h.status[-1].fcu_connected and h.status[-1].origin_height_tolerance_m == 0.
    request = h.request(SetGpsOrigin)
    request.ttl_ms = 3000
    request.origin.latitude, request.origin.longitude = 30., 120.
    response = h.call(client, request)
    assert not response.accepted and "在线" in response.message
    h.spin(.2)
    assert not writes and not h.status[-1].origin_pending


@pytest.mark.parametrize("avoidance_node", [{"initially_connected": False}], indirect=True)
@pytest.mark.parametrize("first", ["state", "map"])
def test_airborne_boot_observes_map_without_initiating_flight(navigation_node, monkeypatch, first):
    """A cold GUIDED observer must not brake or request LAND while map and parameters arrive."""
    h = navigation_node
    h.tf_enabled = False
    with monkeypatch.context() as pause:
        pause.setattr(h.pubs["param/event"], "publish", lambda _: None)
        if first == "map":
            h.nav_enabled = True
            h.until(lambda: h.status[-1].navigation_frame == "map")
        h.state.armed = h.state.connected = True
        h.until(lambda: h.status[-1].fcu_connected and h.status[-1].armed)
        h.nav_enabled = True
        h.until(lambda: h.status[-1].navigation_frame == "map")
        h.spin(.8)  # Exceed the fixture's map protection timeout, before any command.
        status = h.status[-1]
        assert not status.thrust_mode_verified and not status.navigation_ready
        assert not h.mode_calls and not h.arm_calls and not h.attitudes, status.failsafe_reason
        assert status.control_mode == ControlStatus.MODE_IDLE and not status.controller_active
        assert not h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.tf_enabled = True
    h.map_ready()
    h.until(lambda: h.status[-1].thrust_mode_verified)
    assert not h.mode_calls and not h.attitudes and not h.status[-1].failsafe_reason
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)
    # Once the process actually controls the aircraft, the normal map protection must apply.
    h.tf_enabled = False
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_FAILSAFE_HOLD)
    h.until(lambda: "LAND" in h.mode_calls)
    assert h.mode_calls == ["LAND"] and not h.arm_calls


@pytest.mark.parametrize("avoidance_node", [{"initially_connected": False}], indirect=True)
def test_late_first_map_cannot_replace_an_engaged_local_hover(navigation_node):
    """The airborne startup exception ends when the first command starts in local coordinates."""
    h = navigation_node
    h.state.armed = h.state.connected = True
    h.until(lambda: h.status[-1].armed and h.status[-1].thrust_mode_verified)
    assert h.status[-1].navigation_frame == "odom"
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)
    h.nav_enabled = True
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_FAILSAFE_HOLD)
    assert not h.status[-1].navigation_ready
    assert "飞行中禁止改变" in h.status[-1].navigation_detail
    h.until(lambda: "LAND" in h.mode_calls)


@pytest.mark.parametrize("avoidance_node", [{"initially_connected": False}], indirect=True)
def test_refused_land_cannot_restore_airborne_startup_frame_discovery(navigation_node, monkeypatch):
    """Returning to IDLE after a failed LAND must keep the local frame used for hover."""
    from mavros_msgs.srv import SetMode

    h = navigation_node
    h.state.armed = h.state.connected = True
    h.until(lambda: h.status[-1].armed and h.status[-1].thrust_mode_verified)
    assert h.status[-1].navigation_frame == "odom"
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)

    def refuse(request, response):
        h.mode_calls.append(request.custom_mode)
        response.mode_sent = False
        return response

    monkeypatch.setattr(next(s for s in h.node.services if s.srv_type is SetMode), "callback", refuse)
    assert h.command(FlightCommand.Request.COMMAND_LAND).accepted
    h.until(lambda: any(r.command == "land" and r.final and r.status == CommandResult.STATUS_FAILED
                        for r in h.results) and h.status[-1].control_mode == ControlStatus.MODE_IDLE)
    assert h.status[-1].armed and h.status[-1].autopilot_mode == "GUIDED"
    h.nav_enabled = True
    h.until(lambda: h.status[-1].navigation_frame == "map")
    h.spin(.3)
    assert not h.status[-1].navigation_ready
    assert "飞行中禁止改变" in h.status[-1].navigation_detail
    assert not h.execute_navigation().accepted and h.mode_calls == ["LAND"]


def test_external_takeover_ends_map_timer(navigation_node):
    """Do not switch mode after yielding to external LOITER."""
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
    telemetry = VehicleTelemetry("avoidance-test", h.client_instance)
    telemetry.update(h.status[-1])
    snapshot = telemetry.snapshot()
    assert interruption_reason(snapshot, "waypoints") == ("外部接管", snapshot.failsafe_reason)
    assert "请核对人工接管" in operator_feedback(snapshot, "")


@pytest.mark.parametrize("event", ["recovered", "lease-expired", "mode-again", "hover", "land", "guided"])
def test_overlapping_protections(navigation_node, event):
    """External control outlives both timers. Without takeover the existing LAND policy still applies."""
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
    if event in ("hover", "land"):
        assert h.mode_calls == ["LAND"]
        if event == "land":
            assert outputs == 0
    else:
        assert not h.mode_calls
        assert not status.controller_active and outputs == 0
        assert status.control_mode == ControlStatus.MODE_IDLE


@pytest.mark.parametrize("mode", ["STABILIZE", "ALT_HOLD", "RTL", "LAND"])
def test_external_mode_precedes_a_later_map_loss(navigation_node, mode):
    """A later TF failure must not start a new hold or send a fresh mode request."""
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.status[-1].controller_active and h.attitudes)
    h.state.mode = mode
    h.until(lambda: h.status[-1].autopilot_mode == mode and not h.status[-1].controller_active)
    checkpoint = len(h.attitudes)
    h.tf_enabled = False
    h.until(lambda: not h.status[-1].navigation_ready)
    h.spin(1.)
    assert h.status[-1].armed and not h.arm_calls and not h.mode_calls
    assert h.status[-1].control_mode == ControlStatus.MODE_IDLE
    assert len(h.attitudes) == checkpoint
    assert [failure_summary(r.message, "waypoints") for r in h.results
            if r.command == "waypoints" and r.final] == ["外部接管"]


@pytest.mark.parametrize("avoidance_node", [{"link_loss_land_timeout_seconds": .8}], indirect=True)
def test_external_mode_ends_running_link_hold(navigation_node):
    """Even returning to GUIDED cannot revive a pending link-loss LAND."""
    h = navigation_node
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.leased = False
    h.until(lambda: not h.status[-1].lease_active
            and h.status[-1].control_mode == ControlStatus.MODE_FAILSAFE_HOLD)
    h.state.mode = "ALT_HOLD"
    h.until(lambda: h.status[-1].autopilot_mode == "ALT_HOLD" and not h.status[-1].controller_active)
    checkpoint = len(h.attitudes)
    h.state.mode = "GUIDED"
    h.until(lambda: h.status[-1].autopilot_mode == "GUIDED")
    h.spin(1.)
    assert not h.mode_calls and not h.arm_calls and len(h.attitudes) == checkpoint
    assert "接管" in h.status[-1].failsafe_reason


@pytest.mark.parametrize("restart_client", [False, True])
def test_external_control_requires_connected_disarm(navigation_node, restart_client):
    """Neither the link's offline defaults nor an active lease end pilot control."""
    h = navigation_node
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)
    h.state.mode = "LOITER"
    h.until(lambda: h.status[-1].autopilot_mode == "LOITER" and not h.status[-1].controller_active)
    checkpoint = len(h.attitudes)
    h.state.connected = h.state.armed = False
    h.until(lambda: not h.status[-1].fcu_connected and not h.status[-1].armed)
    h.state.mode = "GUIDED"
    h.state.connected = h.state.armed = True
    h.until(lambda: h.status[-1].fcu_connected and h.status[-1].armed
            and h.status[-1].thrust_mode_verified)
    assert h.status[-1].lease_active
    if restart_client:
        # A new station grant is not a new sortie, even across a simultaneous FCU reconnect.
        old = h.lease_generation
        h.leased = False
        release = h.request(AcquireControl)
        release.release, release.lease_duration_ms = True, 3000
        assert h.call(h.lease, release).granted
        h.client_instance += 1
        acquire = h.request(AcquireControl)
        acquire.lease_duration_ms = 3000
        assert h.call(h.lease, acquire).granted
        assert h.lease_generation != old
        h.leased = True
        h.until(lambda: h.status[-1].lease_active and h.status[-1].lease_generation == h.lease_generation
                and h.status[-1].lease_client_instance == h.client_instance)
    for command in (FlightCommand.Request.COMMAND_HOVER, FlightCommand.Request.COMMAND_CANCEL,
                    FlightCommand.Request.COMMAND_LAND, FlightCommand.Request.COMMAND_TAKEOFF):
        response = h.command(command)
        assert not response.accepted and "接管" in response.message
    response = h.execute_navigation()
    assert not response.accepted and "接管" in response.message
    h.sequence += 1
    motion = MotionIntent(source_id="avoidance-test", sequence=h.sequence, ttl_ms=3000,
                          lease_generation=h.lease_generation)
    motion.header.stamp = h.node.get_clock().now().to_msg()
    motion.velocity_delta.x = .1
    h.motion.publish(motion)
    h.until(lambda: any(r.sequence == motion.sequence and r.command == "motion" and
                        r.status == CommandResult.STATUS_REJECTED and "接管" in r.message for r in h.results))
    h.spin(.3)
    assert not h.mode_calls and not h.arm_calls and len(h.attitudes) == checkpoint
    assert not h.status[-1].controller_active and "接管" in h.status[-1].failsafe_reason

    # The first confirmed disarm can follow the offline default without another falling edge.
    h.state.connected = h.state.armed = False
    h.until(lambda: not h.status[-1].fcu_connected and not h.status[-1].armed)
    h.state.connected = True
    h.until(lambda: h.status[-1].fcu_connected and h.status[-1].on_ground
            and h.status[-1].thrust_mode_verified)
    assert not h.status[-1].failsafe_reason
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: len(h.attitudes) > checkpoint)


@pytest.mark.parametrize("replacement", ["cancel", "repeat"])
def test_leaving_observed_land_after_a_ticket_change(navigation_node, monkeypatch, replacement):
    """A pilot can exit an observed LAND between two States even after its ticket was replaced."""
    h = navigation_node
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.command(FlightCommand.Request.COMMAND_LAND).accepted
    h.until(lambda: h.mode_calls == ["LAND"])
    h.state.mode = "LAND"
    h.until(lambda: h.status[-1].autopilot_mode == "LAND")
    # A mission cannot silently ask the FCU to leave an observed landing.
    assert not h.execute_navigation().accepted
    assert not h.command(FlightCommand.Request.COMMAND_TAKEOFF).accepted
    assert h.mode_calls == ["LAND"]
    with monkeypatch.context() as pause:
        pause.setattr(h.pubs["state"], "publish", lambda _: None)
        h.spin(.1)
        command = FlightCommand.Request
        assert h.command(command.COMMAND_CANCEL if replacement == "cancel" else command.COMMAND_LAND).accepted
        if replacement == "repeat":
            h.until(lambda: h.mode_calls == ["LAND", "LAND"])
        h.state.mode = "GUIDED"
    h.until(lambda: h.status[-1].autopilot_mode == "GUIDED")
    assert not h.command(command.COMMAND_HOVER).accepted
    assert not h.command(command.COMMAND_LAND).accepted
    assert "接管" in h.status[-1].failsafe_reason and not h.attitudes
    assert h.mode_calls == ["LAND"] * (1 if replacement == "cancel" else 2)


@pytest.mark.parametrize("takeover", [True, False])
def test_takeover_retires_pending_land_and_inhibits_latched_retries(navigation_node, monkeypatch, takeover):
    """The fixture ACKs LAND without changing mode. No retry may cross handover."""
    h = navigation_node
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    h.policy = "blocked"
    assert h.execute().accepted
    h.until(lambda: h.mode_calls == ["LAND"] and h.status[-1].control_mode == ControlStatus.MODE_LAND)
    ticket = h.status[-1].active_command_sequence
    if takeover:
        h.state.mode = "LOITER"
        h.until(lambda: h.status[-1].autopilot_mode == "LOITER")
        h.state.mode = "GUIDED"
        h.spin(1.5)
        assert h.mode_calls == ["LAND"] and not h.arm_calls
        assert h.status[-1].control_mode == ControlStatus.MODE_IDLE
        assert [r.status for r in h.results if r.sequence == ticket and r.command == "failsafe_land"
                and r.final] == [CommandResult.STATUS_CANCELLED]

    # Disarm releases the pilot latch. Missing touchdown evidence must still block a new mission,
    # but an old LAND retry cannot follow a manual re-arm into another sortie.
    monkeypatch.setattr(h.pubs["extended_state"], "publish", lambda _: None)
    h.state.armed = False
    h.until(lambda: not h.status[-1].armed)
    assert not h.status[-1].on_ground
    if takeover:
        assert not h.status[-1].failsafe_reason
    else:
        h.until(lambda: any(r.sequence == ticket and r.final and r.status == CommandResult.STATUS_FAILED
                            for r in h.results))
    assert h.status[-1].avoidance_state == ControlStatus.AVOIDANCE_LAND
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert not h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.spin(1.2)
    assert h.mode_calls == ["LAND"] and not h.arm_calls


@pytest.mark.parametrize("change", ["driver", "transform", "strategy"])
def test_default_offline_state_does_not_end_the_sortie(navigation_node, change):
    """MAVROS resets its State on disconnect. Only an online disarm releases sortie locks."""
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.status[-1].waypoint_configuration_locked)
    h.state.connected = h.state.armed = False
    h.state.mode = ""
    h.until(lambda: not h.status[-1].fcu_connected)
    if change == "driver":
        h.driver_session = "new-device"
    elif change == "transform":
        h.translation[0] += 3.
    h.spin(.25)
    h.state.connected = h.state.armed = True
    h.state.mode = "GUIDED"
    h.until(lambda: h.status[-1].armed and h.status[-1].thrust_mode_verified)
    assert h.status[-1].waypoint_configuration_locked
    assert h.status[-1].navigation_ready == (change == "strategy")
    if change == "strategy":
        assert not h.execute_navigation(strategy=2).accepted
    else:
        assert not h.execute_navigation().accepted
    h.state.armed = False
    h.until(lambda: h.status[-1].on_ground and h.status[-1].navigation_ready and
            not h.status[-1].waypoint_configuration_locked)
