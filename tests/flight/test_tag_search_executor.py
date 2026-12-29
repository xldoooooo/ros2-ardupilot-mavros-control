"""Exercise real request gating, frame fences, search, single capture and takeover on localhost."""
from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest
import yaml

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node, point

pytestmark = pytest.mark.integration

# Deliberately shorter than the business arrival radius. Keep the existing hold check.
PARAMS = dict(waypoint_hold_seconds=.1, tag_search_limit_m=.22,
              tag_search_forward_clearance_m=.22, tag_search_observe_seconds=.35,
              tag_search_camera_start_seconds=.8)


def _uav003_search_parameters():
    """Use the deployed profile so an invalid limit cannot silently disable search."""
    path = Path(__file__).resolve().parents[2] / "config/aircraft/uav003/control.yaml"
    params = yaml.safe_load(path.read_text(encoding="utf-8"))["/**"]["ros__parameters"]
    return {key: value for key, value in params.items() if key.startswith("tag_search_")}


def submit(h, x=1., protocol=1, strategy=0):
    """Send a normal inspection+calibration request, never a synthetic search waypoint."""
    from guided_interfaces.srv import ExecuteWaypoints
    req = h.request(ExecuteWaypoints)
    req.ttl_ms, req.coordinate_frame = 3000, "odom"
    req.flight_strategy, req.tracking_controller = strategy, 1
    req.reference_generator = 2 if strategy == 2 else 0
    if strategy == req.STRATEGY_LINE_FOLLOW:
        req.line_follow_protocol = req.LINE_FOLLOW_PROTOCOL
    req.tag_search_protocol = protocol
    req.waypoints = [point(x, tag=1, inspection=True)]
    return h.call(h.waypoints, req)


@pytest.fixture
def camera(calibration_node):
    """Publish timestamped results on the actual watch lease. The controller matches raw."""
    from correction_interfaces.msg import TagObservation, TagWatch
    from rclpy.qos import qos_profile_sensor_data

    h = calibration_node
    h.extnav.horizontal_reference_mode = h.extnav.final_sample_reference_mode = "local_identity_origin"
    h.calibration.tag_search_protocol = 1
    h.visible, h.images, h.token, h.wrong_id = False, True, "", False
    h.watch_requests = []
    pub = h.node.create_publisher(TagObservation, "/correction_service/tag_observation",
                                  qos_profile_sensor_data)

    def watch(request):
        h.token = request.token
        h.watch_requests.append(request)

    def frame():
        if h.images and h.token:
            obs = TagObservation(tag_id=2 if h.wrong_id else 1, token=h.token, visible=h.visible)
            stamp = h.node.get_clock().now().nanoseconds - 20_000_000
            obs.header.stamp.sec, obs.header.stamp.nanosec = divmod(stamp, 10**9)
            pub.publish(obs)

    sub = h.node.create_subscription(TagWatch, "/correction_service/tag_watch", watch,
                                     qos_profile_sensor_data)
    timer = h.node.create_timer(.06, frame)
    h.spin(.15)
    yield h
    h.node.destroy_timer(timer)
    h.node.destroy_subscription(sub)
    h.node.destroy_publisher(pub)


@pytest.fixture
def confirmed_line(tmp_path, monkeypatch):
    """The line double supplies an independent anchor without opening a device."""
    monkeypatch.setenv("PATH", str(Path(sys.executable).parent) + os.pathsep + os.environ["PATH"])
    monkeypatch.setenv("TEST_LINE_DIR", str(tmp_path))
    (tmp_path / "mode").write_text("confirmed")
    return tmp_path / "events"


@pytest.mark.parametrize("avoidance_node", [dict(PARAMS, line_follow_worker=str(
    Path(__file__).resolve().parents[1] / "support/line_worker.py"))], indirect=True)
@pytest.mark.parametrize("searching", [False, True], ids=["enroute", "search"])
def test_line_guard_hovers_in_the_failing_tick(confirmed_line, camera, searching):
    """Both line callers must stop before any further arrival, sampling or motion."""
    from guided_interfaces.msg import ControlStatus, TrackingSample, CommandResult
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time

    h = camera
    samples = []
    h.node.create_subscription(TrackingSample, "/avoidance_executor_double_onboard/tracking_sample",
                               samples.append, qos_profile_sensor_data)
    assert submit(h, x=2., strategy=3).accepted
    h.until(lambda: abs(h.status[-1].target_position.y - .20) < .001, 6.)
    assert h.status[-1].tag_search_phase == "enroute"
    if searching:
        h.position_x, h.position_y = 2., .2
        h.until(lambda: h.status[-1].tag_search_phase == "forward" and
                h.status[-1].target_position.x > 2.01, 6.)
    # Move the mapped line beyond its envelope, keeping raw and the Tag lease valid.
    h.extnav.lever_arm_y_m = 2.
    h.until(lambda: any(r.final and r.command == "waypoints" for r in h.results))
    failure, = [r for r in h.results if r.final and r.command == "waypoints"]
    assert failure.status == CommandResult.STATUS_FAILED
    assert failure.message == "巡线保护，停止任务并悬停：巡线参考超出验证范围"
    h.until(lambda: h.status[-1].tag_search_phase == "failed" and not h.token
            and "close" in confirmed_line.read_text() and samples
            and samples[-1].control_mode == ControlStatus.MODE_HOVER)
    # Order by producer time, since command results and tracking use separate topics.
    stamp = Time.from_msg(failure.header.stamp)
    tick = next(i for i, s in enumerate(samples) if Time.from_msg(s.header.stamp) >= stamp)
    assert tick > 0
    before, after = samples[tick-1:tick+1]
    assert before.control_mode == ControlStatus.MODE_WAYPOINT and before.calibration_active == searching
    assert after.sequence == before.sequence + 1 and after.control_mode == ControlStatus.MODE_HOVER
    assert after.reference_position == after.position and not after.calibration_active
    assert not h.land_calls and not h.clears and not h.starts and not h.status[-1].line_follow_detail
    assert len(h.captures) == int(searching)


@pytest.mark.parametrize("avoidance_node", [_uav003_search_parameters()], indirect=True)
def test_uav003_last_point_searches_back_one_metre(camera):
    """Follow the straight reference to the last stop, then provide a fresh Tag."""
    h = camera
    assert submit(h, x=6.06).accepted
    h.until(lambda: h.status[-1].tag_search_phase == "enroute")
    h.position_x = 6.06
    h.until(lambda: h.status[-1].tag_search_phase == "backward")

    def follow_reference():
        h.position_x = h.status[-1].target_position.x
        return h.status[-1].tag_search_phase == "recheck"

    h.until(follow_reference, seconds=15)
    assert h.position_x == pytest.approx(5.06)
    assert not h.starts and not any(s.tag_search_phase == "forward" for s in h.status)
    h.visible = True
    h.until(lambda: bool(h.starts))
    assert h.starts[0].expected_tag_id == 1 and not h.land_calls


@pytest.mark.parametrize("avoidance_node", [PARAMS], indirect=True)
def test_gate_and_zero_length_visible(camera):
    """A zero-length visit needs no direction if the current ID is already visible."""
    h = camera
    assert not submit(h, protocol=2).accepted
    h.calibration.tag_search_protocol = 0
    h.spin(.12)
    assert not submit(h).accepted
    h.calibration.tag_search_protocol = 1
    h.visible = True
    h.spin(.15)
    assert submit(h, x=0.).accepted
    h.until(lambda: bool(h.starts))
    assert len(h.captures) == 1 and h.starts[0].expected_tag_id == 1
    assert not h.land_calls and not any(s.tag_search_phase in ("forward", "backward") for s in h.status)


@pytest.mark.parametrize("avoidance_node", [PARAMS], indirect=True)
@pytest.mark.parametrize("enroute", [False, True])
def test_observe_before_motion_and_recheck_new_frames(camera, enroute):
    """Seeing a moving Tag cannot suppress the arrival action or authorize sampling."""
    from guided_interfaces.msg import ControlStatus

    h = camera
    h.visible = enroute
    assert submit(h).accepted
    h.until(lambda: h.status[-1].tag_search_phase == "enroute" and bool(h.token)
            and h.status[-1].tag_search_seen == enroute)
    assert h.status[-1].target_position.x == 1. and not h.status[-1].calibration_active
    assert h.status[-1].locked_reference_generator == h.status[-1].active_reference_generator == (
        ControlStatus.REFERENCE_STEP_POSITION)
    assert not h.starts and not h.captures and not h.clears
    h.visible = False
    h.position_x = 1.
    h.until(lambda: h.status[-1].tag_search_phase == "observe")
    assert h.status[-1].calibration_active and h.status[-1].tag_search_seen == enroute
    direction = -1 if enroute else 1
    phase = "backward" if enroute else "forward"
    h.until(lambda: h.status[-1].tag_search_phase == phase and
            direction * (h.status[-1].target_position.x - 1.) > .02)
    assert h.status[-1].locked_reference_generator == ControlStatus.REFERENCE_STEP_POSITION
    assert h.status[-1].active_reference_generator == ControlStatus.REFERENCE_TRAPEZOIDAL_PROFILE
    assert not h.clears and not h.starts and len(h.captures) == 1
    # Follow the generated reference with a measured, stationary end pose.
    h.visible = True
    h.until(lambda: h.status[-1].tag_search_phase == "braking")
    h.visible = False
    h.until(lambda: h.status[-1].reference_phase == h.status[-1].REFERENCE_PHASE_COMPLETE)
    h.position_x = h.status[-1].target_position.x
    h.until(lambda: h.status[-1].tag_search_phase == "recheck")
    assert not h.starts and direction * (h.position_x - 1.) > .02
    h.visible = True
    h.until(lambda: bool(h.starts))
    h.until(lambda: not h.token)
    assert len(h.starts) == len(h.captures) == len(h.clears) == 1
    assert h.status[-1].waypoint_index == h.status[-1].waypoint_count == 1
    assert h.status[-1].locked_reference_generator == 0
    h.until(lambda: h.status[-1].tag_search_phase == "sampling")
    assert h.status[-1].active_reference_generator == ControlStatus.REFERENCE_STEP_POSITION
    assert h.status[-1].target_position.x == pytest.approx(h.position_x)
    # apply=True is pending from job creation, before any image has been processed.
    h.calibration.application_state = h.calibration.APPLICATION_PENDING
    h.spin(.25)
    assert "采样已收敛" not in h.status[-1].tag_search_detail
    h.calibration.state = h.calibration.STATE_CONVERGED
    h.calibration.converged = True
    h.until(lambda: "等待应用对账" in h.status[-1].tag_search_detail)
    h.calibration.state = h.calibration.STATE_APPLYING
    h.until(lambda: "正在应用修正" in h.status[-1].tag_search_detail)
    assert not any(r.command == "waypoints" and r.final for r in h.results)
    h.finish_calibration()
    h.until(lambda: h.status[-1].tag_search_phase == "fusion")
    h.external_x = h.position_x
    h.until(lambda: any(r.command == "waypoints" and r.final for r in h.results))
    assert len(h.captures) == 1 and not h.land_calls


@pytest.mark.parametrize("avoidance_node", [PARAMS], indirect=True)
@pytest.mark.parametrize("fault", ["missing", "other_id", "direction", "session", "raw_speed", "takeover"])
def test_no_blind_movement_or_resurrection(camera, fault):
    """No fresh frames, invalid geometry or an operator takes precedence over a watch."""
    from guided_interfaces.srv import FlightCommand
    h = camera
    h.images = fault != "missing"
    h.visible = h.wrong_id = fault == "other_id"
    assert submit(h, x=0. if fault == "direction" else 1.).accepted
    if fault != "direction":
        h.position_x = 1.
    h.until(lambda: h.status[-1].tag_search_phase == "observe")
    if fault in ("session", "raw_speed", "takeover"):
        h.until(lambda: h.status[-1].tag_search_phase == "forward")
        if fault == "session":
            h.extnav.odin_session_id = "new-session"
        elif fault == "raw_speed":
            h.raw_body_velocity = (float("nan"), 0., 0.)
        else:
            token = h.token
            assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
            h.until(lambda: not h.token)
            h.token, h.visible = token, True
            h.spin(.35)
            assert not h.land_calls and h.status[-1].tag_search_phase == "idle"
    else:
        assert not any(s.tag_search_phase in ("forward", "backward") for s in h.status)
    if fault != "takeover":
        h.until(lambda: "LAND" in h.land_calls and h.status[-1].tag_search_phase == "failed")
        assert h.status[-1].tag_search_detail
    assert not h.starts and not h.clears


@pytest.mark.parametrize("avoidance_node", [PARAMS], indirect=True)
def test_unknown_application_never_restarts_search(camera):
    """Losing visibility after a formal job cannot turn an unknown apply into a new FIRST."""
    h = camera
    h.visible = True
    assert submit(h, x=0.).accepted
    h.until(lambda: h.starts and not h.token)
    h.visible = False
    h.calibration.application_state = h.calibration.APPLICATION_UNKNOWN
    h.calibration.last_error = "应用结果未知"
    h.until(lambda: "LAND" in h.land_calls and h.status[-1].tag_search_phase == "failed")
    assert h.status[-1].tag_search_detail.endswith("应用结果未知")
    assert len(h.captures) == len(h.starts) == len(h.clears) == 1
    assert not h.token


@pytest.mark.parametrize("avoidance_node", [PARAMS], indirect=True)
def test_search_obstacle_checks_temporary_target(camera):
    """A clear business leg supplies no clearance for the extra search leg."""
    h = camera
    assert submit(h, x=.15, strategy=2).accepted
    h.position_x = .15
    h.until(lambda: h.status[-1].tag_search_phase == "observe")
    h.policy = "blocked"
    h.until(lambda: any(req.goal.x == pytest.approx(.25) and req.waypoint_index == 1 for _, req in h.requests))
    h.until(lambda: "LAND" in h.land_calls)
    assert not h.starts and len(h.captures) == 1
    assert all(s.target_position.x <= .151 for s in h.status if s.calibration_active)


@pytest.mark.parametrize("avoidance_node", [PARAMS], indirect=True)
def test_search_resumes_the_temporary_goal_without_a_second_capture(camera):
    """Resume the interrupted search without starting a new business leg or visit."""
    from guided_interfaces.msg import CommandResult, ControlStatus

    h = camera
    assert submit(h, x=.15, strategy=2).accepted
    h.position_x = .15
    h.until(lambda: h.status[-1].tag_search_phase == "observe")
    h.policy = "blocked"

    def checks():
        return [req for _, req in h.requests if req.mode == req.CHECK_LINE and req.goal.x == pytest.approx(.25)]

    h.until(lambda: len(checks()) >= 2)
    h.until(lambda: h.status[-1].tag_search_phase == "forward" and
            h.status[-1].avoidance_state != ControlStatus.AVOIDANCE_EXECUTING)
    assert all(req.waypoint_index == 1 for req in checks())
    assert h.status[-1].target_position.x == pytest.approx(.15, abs=.001)
    assert len(h.captures) == 1 and not h.land_calls and not h.starts

    h.policy = "clear"
    h.until(lambda: h.status[-1].tag_search_phase == "forward" and
            h.status[-1].avoidance_state == ControlStatus.AVOIDANCE_EXECUTING and
            h.status[-1].target_position.x > .17)
    status = h.status[-1]
    assert status.active_reference_generator == status.locked_reference_generator == (
        ControlStatus.REFERENCE_TRAPEZOIDAL_PROFILE)
    h.until(lambda: h.status[-1].reference_phase == ControlStatus.REFERENCE_PHASE_COMPLETE)
    h.position_x = h.status[-1].target_position.x
    assert h.position_x == pytest.approx(.25)
    h.until(lambda: h.status[-1].tag_search_phase == "recheck")
    assert not h.starts
    h.visible = True
    h.until(lambda: h.starts and not h.token)
    h.external_x = h.position_x
    h.finish_calibration()
    h.until(lambda: any(r.command == "waypoints" and r.final for r in h.results) and
            h.status[-1].control_mode == ControlStatus.MODE_HOVER)
    result, = [r for r in h.results if r.command == "waypoints" and r.final]
    assert result.status == CommandResult.STATUS_SUCCEEDED
    assert h.status[-1].waypoint_index == h.status[-1].waypoint_count == 1
    assert len(h.captures) == len(h.starts) == len(h.clears) == 1 and not h.land_calls
