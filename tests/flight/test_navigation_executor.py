"""Exercise real map execution using localhost DDS and fictitious MAVROS services only."""

import math

import pytest

pytestmark = pytest.mark.integration

from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings


@pytest.mark.parametrize("strategy", [0, 1, 2, 3])
def test_map_endpoint_and_ordinary_relocalization(navigation_node, strategy):
    """All strategies use rotated map XYZ; small corrections preserve readiness and goals."""
    from guided_interfaces.msg import ControlStatus

    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    if strategy == 3:
        rejected = h.execute_navigation(strategy, calibration=True)
        assert not rejected.accepted and "校准点仅支持" in rejected.message
    assert h.execute_navigation(strategy).accepted
    if strategy in (0, 3):
        h.until(lambda: h.status[-1].target_position.x > 3.99)
        before = h.status[-1]
        assert (before.target_position.x, before.target_position.y,
                before.target_position.z) == pytest.approx((4., 0., 1.2))
        h.until(lambda: abs(h.status[-1].target_yaw - (math.pi / 2 - .5)) < 1.e-6)
    else:
        h.until(lambda: any(request.mode != request.CANCEL for _, request in h.requests))
        old = next(request for _, request in h.requests if request.mode != request.CANCEL)
        assert (old.goal.x, old.goal.y, old.goal.z) == pytest.approx((4., 0., 1.2))
        h.until(lambda: h.status[-1].avoidance_state == ControlStatus.AVOIDANCE_EXECUTING
                and h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)
        if strategy == 1:
            h.until(lambda: any(path.poses for path in h.paths))
            assert next(path for path in reversed(h.paths) if path.poses).header.frame_id == "fcu_local"
    checkpoint = len(h.status)
    initial_reference_x = h.status[-1].target_position.x
    h.translation[0] += .12
    if strategy in (0, 3):
        h.until(lambda: h.status[-1].target_position.x > 4.115)
        assert h.status[-1].target_position.x == pytest.approx(4.12, abs=.005)
    else:
        h.until(lambda: any(request.request_id != old.request_id and request.mode != request.CANCEL
                            and abs(request.goal.x - 4.12) < .005 for _, request in h.requests))
        relevant = [request for _, request in h.requests]
        replacement = next(index for index, request in enumerate(relevant)
                           if request.mode != request.CANCEL and request.request_id != old.request_id
                           and abs(request.goal.x - 4.12) < .005)
        assert relevant[replacement].task_revision != old.task_revision
        if strategy == 1:
            cancel = next(index for index, request in enumerate(relevant)
                          if request.mode == request.CANCEL and request.request_id == old.request_id)
            assert cancel < replacement
        else:
            # Several normal map corrections must not repeatedly restart a cleared line segment.
            h.spin(.25)
            for correction in (2, 3):
                h.translation[0] += .12
                expected_x = 4. + correction * .12
                h.until(lambda: any(abs(request.goal.x - expected_x) < .005
                                    for _, request in h.requests))
                h.spin(.25)
            assert all(status.avoidance_state == ControlStatus.AVOIDANCE_EXECUTING
                       for status in h.status[checkpoint:])
            assert h.status[-1].target_position.x > initial_reference_x + .05
    assert all(status.navigation_ready for status in h.status[checkpoint:])
    assert not h.arm_calls


@pytest.mark.parametrize("avoidance_node", [{"avoidance_result_timeout_seconds": .8}], indirect=True)
def test_reprojected_line_waits_for_its_own_permission(navigation_node):
    """A fresh reply for the previous endpoint cannot release a new lateral map correction."""
    from guided_interfaces.msg import AvoidanceRequest, ControlStatus
    from rclpy.time import Time

    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation(ControlStatus.STRATEGY_HOVER_ON_OBSTACLE).accepted
    h.until(lambda: h.status[-1].avoidance_state == ControlStatus.AVOIDANCE_EXECUTING and
            h.status[-1].target_velocity.x > 0.)
    old = next(r for _, r in reversed(h.requests) if r.mode == AvoidanceRequest.CHECK_LINE)
    ticket = h.status[-1].active_command_sequence
    h.policy = "silent"
    h.translation[1] += .2
    h.until(lambda: any(r.task_revision != old.task_revision and r.mode == AvoidanceRequest.CHECK_LINE
                        for _, r in h.requests))
    pending = h.requests[-1][1]
    assert pending.request_id != old.request_id and pending.goal.y == pytest.approx(.2)
    stale = h.result(old)
    h.reply.publish(stale)
    before = len(h.status)
    # Observe a full 0.2 s map blend, within the normal 0.8 s CHECK_LINE deadline.
    sent = Time.from_msg(stale.header.stamp)
    h.until(lambda: len(h.status) >= before + 2 and
            (Time.from_msg(h.status[-1].header.stamp) - sent).nanoseconds > 200_000_000)
    assert all(s.avoidance_state == ControlStatus.AVOIDANCE_EXECUTING and
               s.target_position.y == pytest.approx(0., abs=1.e-6) for s in h.status[before:])
    assert h.status[-1].target_position.x > h.status[before].target_position.x
    h.reply.publish(h.result(pending))
    h.until(lambda: h.status[-1].target_position.y == pytest.approx(.2))
    assert h.status[-1].active_command_sequence == ticket
    assert h.status[-1].avoidance_state == ControlStatus.AVOIDANCE_EXECUTING


def test_rejected_local_return_preserves_running_map_task(navigation_node):
    """A partial local upload cannot change the active map ticket or its next TF update."""
    from guided_interfaces.msg import CommandResult, Waypoint
    from guided_interfaces.srv import ExecuteWaypoints

    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: abs(h.status[-1].target_yaw - (math.pi / 2 - .5)) < 1.e-6)
    task = h.status[-1].active_command_sequence

    def local_return(*heights):
        """Keep the first point valid so the next point can reject the whole request."""
        request = h.request(ExecuteWaypoints)
        request.ttl_ms = 3000
        request.tracking_controller = request.TRACKING_TRAJECTORY_PD_DOB
        request.coordinate_frame = "map"
        request.local_coordinates = True
        for z in (1.2, *heights):
            waypoint = Waypoint(yaw=-.5)
            waypoint.position.x, waypoint.position.z = 4., z
            request.waypoints.append(waypoint)
        return h.call(h.waypoints, request)

    checkpoint = len(h.status)
    for z in (math.nextafter(.1, -math.inf), math.nextafter(50., math.inf), math.nan):
        response = local_return(z)
        assert not response.accepted
        assert response.message == "航点包含非法数值，转换后的本地 Z 必须在 [0.1, 50] 米范围内"
    h.translation[0] += .12
    h.until(lambda: abs(h.status[-1].target_position.x - 4.12) < 1.e-6)
    assert all(s.active_command_sequence == task and s.waypoint_count == 1
               and s.controller_active and s.navigation_ready for s in h.status[checkpoint:])
    assert not any(r.sequence == task and r.final for r in h.results)

    # Both local Z limits are inclusive. Only the accepted replacement cancels the map ticket.
    assert local_return(.1, 50.).accepted
    h.until(lambda: h.status[-1].waypoint_count == 3 and abs(h.status[-1].target_yaw + .5) < 1.e-6)
    h.until(lambda: any(r.sequence == task and r.final for r in h.results))
    transform_x = h.status[-1].task_to_local.translation.x
    h.translation[0] += .12
    h.until(lambda: h.status[-1].task_to_local.translation.x > transform_x + .11)
    status = h.status[-1]
    assert status.active_command_sequence != task and status.navigation_ready
    assert (status.target_position.x, status.target_position.y,
            status.target_position.z, status.target_yaw) == pytest.approx((4., 0., 1.2, -.5))
    assert [r.status for r in h.results if r.sequence == task and r.final] == [CommandResult.STATUS_CANCELLED]
    assert not h.arm_calls and not h.mode_calls


@pytest.mark.parametrize("avoidance_node", [{"control_frequency": 20., "status_frequency": 100.}],
                         indirect=True)
@pytest.mark.parametrize("input_stream", ["tf", "extnav"])
def test_updated_transform_precedes_replacement_validation(navigation_node, input_stream):
    """A changed local Z rejects a map replacement both before and after the next control tick."""
    from guided_interfaces.msg import Waypoint
    from guided_interfaces.srv import ExecuteWaypoints

    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.status[-1].target_position.x > 3.99 and h.attitudes)
    task = h.status[-1].active_command_sequence

    def replacement():
        """Old local Z is 0.2 m. The new transform puts this point at 0 m."""
        request = h.request(ExecuteWaypoints)
        request.ttl_ms, request.tracking_controller = 3000, request.TRACKING_TRAJECTORY_PD_DOB
        request.coordinate_frame = "map"
        point = Waypoint()
        point.position.x, point.position.y, point.position.z = 1002., -2000., 7.
        request.waypoints.append(point)
        return h.call(h.waypoints, request)

    count = len(h.attitudes)
    h.until(lambda: len(h.attitudes) > count)
    if input_stream == "tf":
        h.translation[2] -= .2
    else:
        h.origin_z -= .2
    h.emit_navigation()
    h.spin(.015)  # Leave room in the 50 ms control interval for a service call.
    before = replacement()
    h.until(lambda: abs(h.status[-1].task_to_local.translation.z + 7.) < 1.e-6)
    h.until(lambda: len(h.attitudes) > count + 1)
    after = replacement()
    assert not before.accepted and not after.accepted
    assert "本地 Z" in before.message and before.message == after.message
    assert h.status[-1].active_command_sequence == task and h.status[-1].controller_active
    assert not any(r.final and r.sequence == task for r in h.results)


def test_unlocalized_map_rejects_takeoff_and_local_return(navigation_node):
    """Neither initial map waypoints nor explicitly local return bypass localization."""
    from guided_interfaces.srv import FlightCommand
    h = navigation_node
    h.localized = False
    h.nav_enabled = True
    h.until(lambda: h.status[-1].navigation_frame == "map")
    assert not h.status[-1].navigation_ready
    assert not h.execute_navigation().accepted
    assert not h.execute_navigation(local=True).accepted
    request = h.request(FlightCommand)
    request.ttl_ms, request.value = 3000, 1.
    request.command = request.COMMAND_TAKEOFF
    assert not h.call(h.flight, request).accepted
    h.spin(.2)
    assert not h.arm_calls
    h.localized = True
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation(local=True).accepted
    h.until(lambda: h.status[-1].target_position.x > 3.99)
    assert (h.status[-1].target_position.x, h.status[-1].target_position.y,
            h.status[-1].target_position.z) == pytest.approx((4., 0., 1.2))
    h.until(lambda: abs(h.status[-1].target_yaw + .5) < 1.e-6)


def test_map_jump_is_measured_at_vehicle_and_checks_rotation_separately(navigation_node):
    """Changing the distant map origin may leave the vehicle fixed, even under excessive yaw."""
    h = navigation_node

    def rotate_about_vehicle(degrees):
        # Map (1000, 0) stays at the vehicle, including the fixture's extnav offset.
        angle = math.radians(degrees)
        h.translation = [-.06 - 1000. * math.cos(angle), .03 - 1000. * math.sin(angle), -.05]
        h.rotation = (0., 0., math.sin(angle / 2), math.cos(angle / 2))

    rotate_about_vehicle(0.)
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    rotate_about_vehicle(30.)
    h.until(lambda: h.status[-1].task_to_local.rotation.z == pytest.approx(h.rotation[2]))
    assert h.status[-1].navigation_ready
    assert h.status[-1].task_position.x == pytest.approx(1000.)
    rotate_about_vehicle(90.)  # 60 degrees from the last accepted transform, above 45 degrees.
    reason = "Odin 重定位修正跳变超过配置范围，请落地后重新确认定位"
    h.until(lambda: h.status[-1].navigation_detail == reason)
    assert not h.status[-1].navigation_ready
    refusal = h.execute_navigation()
    assert not refusal.accepted and refusal.message == "拒绝航点任务：" + reason
    assert not h.arm_calls


@pytest.mark.parametrize("fault", ["jump", "timeout", "session", "recovered", "invalid_then_jump"])
def test_navigation_fault_holds_then_lands_and_rejects_airborne_switch(navigation_node, fault):
    """Observe the actual HOLD mode and fake LAND request after invalidating navigation."""
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import SetNavigationMode
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    request = h.request(SetNavigationMode)
    request.ttl_ms, request.mode = 3000, "odom"
    assert not h.call(h.navigation, request).accepted
    h.spin(.1)
    assert not h.marker.exists()
    checkpoint = len(h.status)
    if fault == "jump":
        h.translation[0] += 3.
    elif fault in ("timeout", "recovered"):
        h.tf_enabled = False
    elif fault == "invalid_then_jump":
        h.rotation = (0., 0., 0., 0.)
    else:
        h.driver_session = "replacement-session"
    h.until(lambda: any(status.control_mode == ControlStatus.MODE_FAILSAFE_HOLD
                        for status in h.status[checkpoint:]))
    assert not h.status[-1].navigation_ready
    if fault == "recovered":
        h.tf_enabled = True
        h.until(lambda: h.status[-1].navigation_ready
                and h.status[-1].control_mode == ControlStatus.MODE_HOVER)
        h.spin(.8)  # Beyond the previous navigation HOLD deadline.
        assert "LAND" not in h.mode_calls
        assert h.status[-1].control_mode == ControlStatus.MODE_HOVER
        assert h.execute_navigation().accepted
        h.tf_enabled = False
    elif fault == "jump":
        h.translation[0] -= 3.
    elif fault == "session":
        h.driver_session = "navigation-test-session"
    elif fault == "invalid_then_jump":
        h.translation[0] += 3.
        h.rotation = (0., 0., math.sin(math.pi / 4), math.cos(math.pi / 4))
    h.until(lambda: "LAND" in h.mode_calls)
    assert any(status.control_mode == ControlStatus.MODE_FAILSAFE_HOLD
               for status in h.status[checkpoint:])
    assert not h.arm_calls


@pytest.mark.parametrize("avoidance_node", [{"link_loss_land_timeout_seconds": .8}], indirect=True)
def test_recovered_lease_starts_a_new_outage_hold(navigation_node):
    """Recovered heartbeats reset the deadline; a later sustained outage still requests LAND."""
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import FlightCommand

    h = navigation_node
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.leased = False
    h.until(lambda: not h.status[-1].lease_active
            and h.status[-1].control_mode == ControlStatus.MODE_FAILSAFE_HOLD)
    h.leased = True
    h.until(lambda: h.status[-1].lease_active)
    assert h.status[-1].lease_generation != h.lease_generation
    h.lease_generation = h.status[-1].lease_generation
    h.spin(1.)  # Recovery outlasts the first outage's original LAND deadline.
    assert "LAND" not in h.mode_calls
    h.leased = False
    h.until(lambda: not h.status[-1].lease_active)
    h.spin(.2)
    assert "LAND" not in h.mode_calls
    h.until(lambda: "LAND" in h.mode_calls)


def test_odom_without_driver_preserves_local_waypoints(navigation_node):
    """Legacy odom needs no Odin navigation status and keeps its existing local endpoint."""
    h = navigation_node
    assert h.status[-1].navigation_frame == "odom"
    assert h.status[-1].navigation_ready
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.status[-1].target_position.x > 3.99)
    assert (h.status[-1].target_position.x, h.status[-1].target_position.y,
            h.status[-1].target_position.z) == pytest.approx((4., 0., 1.2))
    h.until(lambda: abs(h.status[-1].target_yaw + .5) < 1.e-6)


@pytest.mark.parametrize("target", ["map", "odom"])
def test_ground_navigation_switch_failure_restores_readiness(navigation_node, target):
    """A worker's atomic failure marker clears pending state and permits a later retry."""
    from guided_interfaces.srv import SetNavigationMode

    h = navigation_node
    h.until(lambda: h.status[-1].on_ground and h.navigation.service_is_ready())
    request = h.request(SetNavigationMode)
    request.ttl_ms, request.mode = 3000, target
    assert h.call(h.navigation, request).accepted
    h.until(lambda: h.marker.exists() and not h.status[-1].navigation_ready)
    pending = h.failure_marker.with_suffix(".pending")
    pending.write_text("synthetic worker restart failure\n")
    pending.replace(h.failure_marker)
    h.until(lambda: h.status[-1].navigation_ready
            and "定位切换失败" in h.status[-1].status_message)
    assert "synthetic worker restart failure" in h.status[-1].status_message
    assert h.status[-1].navigation_frame == "odom"
    request = h.request(SetNavigationMode)
    request.ttl_ms, request.mode = 3000, target
    assert h.call(h.navigation, request).accepted
    assert not h.failure_marker.exists()
    assert not h.arm_calls
