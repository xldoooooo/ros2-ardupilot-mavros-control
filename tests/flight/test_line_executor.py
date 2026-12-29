"""Exercise the production executor on localhost without a camera or a vehicle."""
# ruff: noqa: F401,F811  # pytest resolves the two imported fixtures by parameter name.
import json
import os
import sys
import time
from pathlib import Path

import pytest

from tests.support.avoidance_node import avoidance_node, _issued_acceleration, tracking_ages
from tests.support.calibration_node import calibration_node, execute, point
from tests.support.navigation_node import navigation_node, navigation_process_settings

pytestmark = pytest.mark.integration
DOUBLE = Path(__file__).resolve().parents[1] / "support" / "line_worker.py"
WORKER = {"line_follow_worker": str(DOUBLE), "waypoint_hold_seconds": .12}


@pytest.fixture(autouse=True)
def worker_files(tmp_path, monkeypatch):
    """The double uses this fixture's project interpreter and private traces."""
    monkeypatch.setenv("PATH", str(Path(sys.executable).parent) + os.pathsep + os.environ["PATH"])
    monkeypatch.setenv("PYTHONPATH", str(DOUBLE.parents[2]), prepend=os.pathsep)
    monkeypatch.setenv("TEST_LINE_DIR", str(tmp_path))
    (tmp_path / "mode").write_text("ok")
    (tmp_path / "events").touch()
    return tmp_path


def submit(h, points, *, generator=0, tracking=1, protocol=1, local=False):
    """Use a real generated request and the real executor's authoritative checks."""
    from guided_interfaces.srv import ExecuteWaypoints
    req = h.request(ExecuteWaypoints)
    req.ttl_ms, req.coordinate_frame, req.local_coordinates = 3000, "odom", local
    req.flight_strategy = req.STRATEGY_LINE_FOLLOW
    req.line_follow_protocol = protocol
    req.reference_generator, req.tracking_controller = generator, tracking
    req.waypoints = points
    return h.call(h.waypoints, req)


def basis(h):
    """Publish explicit uncorrected status, independent of the Tag service."""
    h.extnav.horizontal_reference_mode = h.extnav.final_sample_reference_mode = "local_identity_origin"
    h.spin(.1)


@pytest.mark.parametrize("avoidance_node", [WORKER], indirect=True)
def test_line_raw_clock_and_extnav_basis_are_independent_of_search_speed(calibration_node, monkeypatch):
    """Same-epoch stale raw is unusable. Device time still needs a matching extnav sample."""
    from builtin_interfaces.msg import Time

    h = calibration_node
    raw = next(pub for pub in h.node.publishers if pub.topic_name == "/odin1/odometry_highfreq")
    publish = raw.publish
    offset = 0

    def shift_header(message):
        # Other streams share the original timestamp object in the fixture.
        stamp = message.header.stamp
        message.header.stamp = Time(sec=stamp.sec - offset, nanosec=stamp.nanosec)
        publish(message)

    monkeypatch.setattr(raw, "publish", shift_header)
    h.raw_body_velocity = (float("nan"), 0., 0.)  # Tag requires this velocity. Line geometry does not.
    basis(h)
    assert submit(h, [point(3., calibration=False)]).accepted
    h.until(lambda: h.status[-1].target_position.y > .04)
    offset = 2  # Beyond the pose deadline but within the same clock epoch.
    waiting = "等待连续 raw 与有效 extnav 基准"
    h.until(lambda: waiting in h.status[-1].line_follow_detail)
    offset = 20  # Different epoch, so callback arrival supplies freshness.
    h.until(lambda: "巡线观测" in h.status[-1].line_follow_detail)
    h.extnav.final_sample_revision += 1
    h.until(lambda: waiting in h.status[-1].line_follow_detail)
    h.extnav.revision = h.extnav.final_sample_revision
    h.until(lambda: "巡线观测" in h.status[-1].line_follow_detail)
    assert not h.land_calls and not any(r.final for r in h.results)


@pytest.mark.parametrize("avoidance_node", [{"line_follow_worker": str(DOUBLE.with_suffix(".missing"))}],
                         indirect=True)
def test_missing_program_keeps_original_waypoint(avoidance_node):
    """An absent optional executable is distinct from a protocol mismatch."""
    from guided_interfaces.msg import CommandResult
    h = avoidance_node
    assert submit(h, [point(.8, calibration=False)]).accepted
    h.until(lambda: "未安装或启动失败" in h.status[-1].line_follow_detail)
    assert h.status[-1].target_position.y == 0.
    h.position_x = .8
    h.until(lambda: any(r.final and r.command == "waypoints" and
                        r.status == CommandResult.STATUS_SUCCEEDED for r in h.results))
    h.until(lambda: not h.status[-1].line_follow_detail)


@pytest.mark.parametrize("avoidance_node", [WORKER], indirect=True)
def test_synthetic_vision_proposal_round_trips_through_controller(calibration_node, worker_files):
    """Adoption echoes the raw fit, while the estimator commits its own full proposal."""
    from guided_interfaces.srv import FlightCommand
    from tests.support.line_geometry import state

    h = calibration_node
    basis(h)
    (worker_files / "mode").write_text("vision")
    assert submit(h, [point(3., calibration=False)]).accepted
    events = worker_files / "events"
    h.until(lambda: "echo" in events.read_text())
    initial, proposal, seed, history = json.loads((worker_files / "echo").read_text())
    assert json.loads(initial).keys() == state(0).keys()
    assert initial == json.dumps(json.loads(initial), sort_keys=True, separators=(",", ":"))
    assert history == proposal
    assert "tape_width_m" not in seed
    assert proposal == {**seed, "tape_width_m": .025}
    assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
    h.until(lambda: "close" in events.read_text())
    assert not h.land_calls


@pytest.mark.parametrize("avoidance_node", [dict(WORKER, waypoint_tolerance=.10)], indirect=True)
def test_mapped_arrival_and_final_hold_share_the_same_target(calibration_node, worker_files):
    """Reaching the unmapped waypoint alone must not finish a confirmed offset task."""
    from guided_interfaces.msg import CommandResult
    h = calibration_node
    basis(h)
    (worker_files / "mode").write_text("confirmed")
    assert submit(h, [point(2., calibration=False)]).accepted
    h.until(lambda: abs(h.status[-1].target_position.y - .20) < .001, 6.)
    (worker_files / "mode").write_text("empty")
    h.position_x = 2.
    h.spin(.6)
    assert not any(r.final and r.command == "waypoints" for r in h.results)
    h.position_y = .20
    h.until(lambda: any(r.final and r.command == "waypoints" and
                        r.status == CommandResult.STATUS_SUCCEEDED for r in h.results))
    h.until(lambda: not h.status[-1].line_follow_detail)
    assert h.status[-1].target_position.y == pytest.approx(.20, abs=.001)
    assert not h.land_calls


@pytest.mark.parametrize("avoidance_node", [dict(WORKER, waypoint_tolerance=.01)], indirect=True)
def test_map_line_reaches_the_accepted_leg_only_inside_the_live_target(
        navigation_node, worker_files, monkeypatch):
    """A 2.5 mm lateral wobble must settle. A live 20 mm longitudinal miss must still block."""
    import numpy as np
    from guided_interfaces.msg import CommandResult
    from nav_msgs.msg import Odometry

    h = navigation_node
    # The double supplies a confirmed raw Y=.20 tape. Its map origin is (.06, -.03, .05).
    tape_y = .17
    pose = h.pubs["local_position/pose"]
    publish_pose = pose.publish
    extnav = next(pub for pub in h.node.publishers if pub.topic_name == "/extnav/correction_status")
    publish_extnav = extnav.publish
    raw = h.node.create_publisher(Odometry, "/odin1/odometry_highfreq", 10)

    def measured(message):
        """Supply both measurements of the same synthetic motion, in their own frames."""
        message.pose.position.y = tape_y
        publish_pose(message)
        odom = Odometry()
        odom.header.stamp = h.node.get_clock().now().to_msg()
        odom.header.frame_id, odom.child_frame_id = "odom", "fcu"
        p = odom.pose.pose.position
        p.x, p.y, p.z = h.position_x - .06, tape_y + .03, h.height - .05
        odom.pose.pose.orientation.w = 1.
        raw.publish(odom)

    def identity(message):
        """Specify the raw horizontal mode required independently by the line consumer."""
        message.horizontal_reference_mode = message.final_sample_reference_mode
        publish_extnav(message)

    monkeypatch.setattr(pose, "publish", measured)
    monkeypatch.setattr(extnav, "publish", identity)
    (worker_files / "mode").write_text("confirmed")
    h.height = 1.2
    h.translation[1] += tape_y
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation(strategy=3).accepted
    h.until(lambda: "巡线观测" in h.status[-1].line_follow_detail)
    first_output = len(h.attitudes)
    samples = h.tracking_samples()
    misses = h.status[-1].deadline_miss_count
    h.translation[0] += .02
    origin = h.translation[1]
    start = time.monotonic()

    def advance():
        """Keep the live transform moving through the end of the original reference."""
        elapsed = time.monotonic() - start
        h.translation[1] = origin + (.0025 if int(elapsed * 2) % 2 else 0.)
        h.position_x = min(4., elapsed)
        h.velocity_x = 1. if h.position_x < 4. else 0.
        h.spin(.02)

    while time.monotonic() - start < 5.:
        advance()
    assert not any(r.final and r.command == "waypoints" for r in h.results)
    h.translation[0] -= .02
    restored = time.monotonic()
    while time.monotonic() - restored < 2. and not any(
            r.final and r.command == "waypoints" for r in h.results):
        advance()
    stamps = [m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
              for m in h.attitudes[first_output:]]
    assert len(stamps) > 1
    gaps = np.diff(stamps) * 1.e-6
    print("line map recovery_s", time.monotonic() - restored, "outputs", len(stamps),
          "p50,p95,p99,max_ms", np.percentile(gaps, [50, 95, 99, 100]),
          "deadline_delta", h.status[-1].deadline_miss_count - misses, tracking_ages(samples))
    assert [r.status for r in h.results if r.final and r.command == "waypoints"] == [
        CommandResult.STATUS_SUCCEEDED]
    assert not h.mode_calls


@pytest.mark.parametrize("avoidance_node", [dict(WORKER, waypoint_tolerance=.10)], indirect=True)
def test_closed_loop_reaches_the_tape_after_losing_pixels(calibration_node, worker_files, monkeypatch):
    """Feed actuator outputs back through an ideal point mass. No vehicle or camera is used."""
    import numpy as np
    from guided_interfaces.msg import CommandResult

    h = calibration_node
    basis(h)
    (worker_files / "mode").write_text("moving")
    velocity = np.zeros(3)
    position = np.array([0., 0., h.height])
    pub = h.pubs["local_position/velocity_local"]
    publish = pub.publish

    def measured(message):
        """Report the lateral velocity omitted by the original straight-line harness."""
        message.twist.linear.y = velocity[1]
        publish(message)

    monkeypatch.setattr(pub, "publish", measured)
    first = processed = len(h.attitudes)
    samples = h.tracking_samples()
    misses = h.status[-1].deadline_miss_count
    dt = .01  # Fixed 100 Hz ideal attitude response. Measure DDS timing separately.
    assert submit(h, [point(3.2, calibration=False)], generator=2).accepted
    deadline = time.monotonic() + 15.
    while time.monotonic() < deadline and not any(r.final and r.command == "waypoints" for r in h.results):
        h.spin(.005)
        for message in h.attitudes[processed:]:
            acceleration = np.asarray(_issued_acceleration(message))
            position += dt * velocity + .5 * dt**2 * acceleration
            velocity += dt * acceleration
            processed += 1
        h.position_x, h.position_y, h.height = map(float, position)
        h.velocity_x, h.velocity_z = float(velocity[0]), float(velocity[2])
        h.raw_xy = (h.position_x, h.position_y)
    events = (worker_files / "events").read_text()
    errors = [np.hypot(s.target_position.x - s.position.x, s.target_position.y - s.position.y)
              for s in h.status if s.line_follow_detail]
    gaps = np.diff([m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                    for m in h.attitudes[first:]]) * 1.e-6
    assert errors and gaps.size
    print("feedback", events, "position", position, "speed", np.linalg.norm(velocity),
          "horizontal RMS,peak", np.sqrt(np.mean(np.square(errors))), max(errors),
          "outputs", len(gaps) + 1, "p50,p95,p99,max_ms", np.percentile(gaps, [50, 95, 99, 100]),
          "deadline_delta", h.status[-1].deadline_miss_count - misses, tracking_ages(samples))
    assert [r.status for r in h.results if r.final and r.command == "waypoints"] == [
        CommandResult.STATUS_SUCCEEDED]
    assert "anchor" in events and "blind" in events and events.index("anchor") < events.index("blind")
    assert np.linalg.norm(position - [3.2, .15, 1.]) < .10
    assert not h.land_calls


@pytest.mark.parametrize("avoidance_node", [WORKER], indirect=True)
def test_mode_takeover_releases_active_camera(calibration_node, worker_files):
    """An independent flight-mode takeover retires a live worker and its correction."""
    h = calibration_node
    basis(h)
    assert submit(h, [point(2., calibration=False)]).accepted
    h.until(lambda: h.status[-1].target_position.y > .04)
    h.state.mode = "STABILIZE"
    h.until(lambda: not h.status[-1].line_follow_detail)
    h.until(lambda: "close" in (worker_files / "events").read_text())
    assert not h.starts and not h.land_calls


@pytest.mark.parametrize("generator", range(4))
@pytest.mark.parametrize("tracking", range(2))
def test_without_optional_module(avoidance_node, generator, tracking):
    """All original straight pairings work with no visual package or service installed."""
    from guided_interfaces.srv import FlightCommand
    h = avoidance_node
    pts = [point(2., calibration=False)]
    assert h.status[-1].line_follow_protocol == 1
    for protocol in (0, 2):
        response = submit(h, pts, generator=generator, tracking=tracking, protocol=protocol)
        assert not response.accepted and "协议" in response.message
    assert submit(h, pts, generator=generator, tracking=tracking, local=True).accepted
    h.until(lambda: "未配置" in h.status[-1].line_follow_detail)
    s = h.status[-1]
    assert s.flight_strategy == 3 and s.locked_reference_generator == generator
    assert s.waypoint_configuration_locked and s.locked_tracking_controller == tracking
    assert (s.active_reference_generator, s.active_tracking_controller) == (generator, tracking)
    assert not execute(h, pts).accepted  # Cannot change strategy with a live flight lock.
    assert not h.requests and h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
    h.until(lambda: not h.status[-1].line_follow_detail)


@pytest.mark.parametrize("avoidance_node", [WORKER], indirect=True)
def test_worker_missing_planner_cancel_and_replacement(calibration_node, worker_files):
    """No unselected starts, no planner dependency, and no stale task on rapid restart."""
    from guided_interfaces.srv import FlightCommand
    h = calibration_node
    events = worker_files / "events"
    h.last_bridge_heartbeat = time.monotonic() + 20.
    basis(h)
    h.until(lambda: not h.status[-1].avoidance_ready)
    assert not events.read_text()
    pts = [point(3., calibration=False)]
    assert submit(h, pts).accepted
    h.until(lambda: h.status[-1].target_position.y > .08)
    assert not h.requests
    (worker_files / "mode").write_text("empty")
    assert submit(h, pts).accepted
    h.until(lambda: events.read_text().count("open") == 2 and "无黑线" in h.status[-1].line_follow_detail)
    assert [s.split()[0] for s in events.read_text().splitlines()] == ["open", "close", "open"]
    assert h.status[-1].target_position.y == 0.
    assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
    h.until(lambda: events.read_text().count("close") == 2)
    assert not h.land_calls


@pytest.mark.parametrize("avoidance_node", [WORKER], indirect=True)
@pytest.mark.parametrize("fault,why", [("late", "过期"), ("repeat", "乱序"), ("crash", "退出"),
                                       ("bad_json", "格式错误"), ("bad_shape", "格式错误"),
                                       ("boundary", "boundary"), ("oversize", "停滞"),
                                       ("config", "标定无效"), ("stall", "停滞")])
def test_faults_do_not_block_executor(calibration_node, worker_files, fault, why):
    """Slow, invalid or failed optional vision does not prevent movement or cancel."""
    from guided_interfaces.srv import FlightCommand
    h = calibration_node
    basis(h)
    (worker_files / "mode").write_text(fault)
    assert submit(h, [point(3., calibration=False)]).accepted
    h.until(lambda: why in h.status[-1].line_follow_detail)
    assert abs(h.status[-1].target_position.x - 3.) < .001
    if fault != "repeat":  # The double can produce one fresh frame before repeating it.
        assert h.status[-1].target_position.y == 0.
    assert not h.land_calls and h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: not h.status[-1].line_follow_detail)
    pid = int((worker_files / "events").read_text().split()[1])
    h.until(lambda: not Path(f"/proc/{pid}").exists())


@pytest.mark.parametrize("avoidance_node", [WORKER], indirect=True)
def test_stuck_line_reader_does_not_gate_calibration(calibration_node, worker_files):
    """Only the shared camera owns the device. A stalled line reader cannot gate Tag."""
    h = calibration_node
    basis(h)
    events = worker_files / "events"
    assert submit(h, [point(2.), point(5., calibration=False)]).accepted
    h.until(lambda: h.status[-1].target_position.y > .06)
    (worker_files / "mode").write_text("stuck_owner")
    h.until(lambda: "stuck" in events.read_text())
    process = Path("/proc") / events.read_text().split()[1]
    h.position_x = h.external_x = 2.
    h.until(lambda: bool(h.starts), 7.)
    assert process.exists() and h.calibration.automatic_owner and not h.land_calls
    from guided_interfaces.srv import FlightCommand
    assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
    h.until(lambda: not process.exists())
    assert "close" not in events.read_text()


@pytest.mark.parametrize("avoidance_node", [WORKER], indirect=True)
def test_fusion_does_not_resume_while_the_hover_frame_is_moving(calibration_node, worker_files):
    """The EKF may be correcting its origin even when both velocity messages say zero."""
    h = calibration_node
    basis(h)
    assert submit(h, [point(2.), point(5., calibration=False)]).accepted
    h.until(lambda: h.status[-1].target_position.y > .06)
    h.position_x = h.external_x = 2.
    h.until(lambda: bool(h.starts), 7.)
    h.extnav.correction_y_m = -.20
    h.extnav.horizontal_reference_mode = h.extnav.final_sample_reference_mode = "tag_world_xy_local_z"
    h.finish_calibration()
    # Inside the original position tolerance, but a shift of 8 cm per hold window.
    for i in range(1, 11):
        h.position_y = -.02 * i
        h.spin(.03)
    assert h.status[-1].calibration_active
    events = worker_files / "events"
    assert events.read_text().count("open") == 1
    h.until(lambda: not h.status[-1].calibration_active)
    assert events.read_text().count("open") == 1
    assert not h.land_calls


@pytest.mark.parametrize("avoidance_node", [dict(WORKER, line_follow_preload=True)], indirect=True)
@pytest.mark.parametrize("finish", ["resume", "lost", "last", "cancel", "cancel_at_fusion", "session", "failure"])
def test_reader_survives_calibration_through_fusion(calibration_node, worker_files, finish):
    """Observe shared-reader identity, inspection, fusion gating and retained raw geometry."""
    from guided_interfaces.srv import FlightCommand
    h = calibration_node
    basis(h)
    events = worker_files / "events"
    pts = [point(2., inspection=True)]
    if finish != "last":
        pts.append(point(5., calibration=False))
    assert not submit(h, pts, local=True).accepted
    assert submit(h, pts).accepted
    h.until(lambda: h.status[-1].target_position.y > .06)
    h.position_x = h.external_x = 2.
    h.until(lambda: bool(h.starts), 7)
    assert len(h.captures) == 1 and h.calibration.automatic_owner
    assert [s.split()[0] for s in events.read_text().splitlines()] == ["open"]
    assert Path("/proc/" + events.read_text().split()[1]).exists()
    assert abs(h.status[-1].target_position.y) < .001
    if finish in ("session", "failure"):
        if finish == "session":
            h.extnav.odin_session_id = "new"
        else:
            h.calibration.state = h.calibration.STATE_FAILED
            h.calibration.last_error = "camera busy"
        h.until(lambda: bool(h.land_calls))
        assert events.read_text().count("open") == 1
        return
    if finish == "cancel":
        assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
        h.finish_calibration()
        h.spin(.4)
        assert not h.status[-1].line_follow_detail and events.read_text().count("open") == 1
        return
    # A changed pose deliberately prevents fusion despite a matching final sample and ACK.
    h.external_x = 2.7
    h.extnav.correction_y_m = -.15
    h.extnav.horizontal_reference_mode = h.extnav.final_sample_reference_mode = "tag_world_xy_local_z"
    h.finish_calibration()
    h.spin(.45)
    assert h.status[-1].calibration_active and events.read_text().count("open") == 1
    started = worker_files / "started"
    assert len(started.read_text().splitlines()) == 1
    if finish == "cancel_at_fusion":
        pid = int(started.read_text().splitlines()[-1])
        assert h.command(FlightCommand.Request.COMMAND_CANCEL).accepted
        h.until(lambda: not Path(f"/proc/{pid}").exists())
        assert events.read_text().count("open") == 1
        return
    (worker_files / "mode").write_text("config" if finish == "lost" else "empty")
    h.calibration.automatic_owner_releasing = True
    h.position_x = h.external_x
    h.until(lambda: not h.status[-1].calibration_active)
    h.spin(.2)
    assert events.read_text().count("open") == 1
    assert abs(h.status[-1].target_position.y) < .001
    h.calibration.automatic_owner_releasing = False
    if finish == "last":
        h.spin(.3)
        assert not h.status[-1].line_follow_detail and events.read_text().count("open") == 1
        return
    h.until(lambda: ("标定无效" if finish == "lost" else "无黑线") in h.status[-1].line_follow_detail)
    h.until(lambda: abs(h.status[-1].target_position.y - .05) < .002)
    assert abs(h.status[-1].target_position.x - 5.) < .001
    assert not h.land_calls and len(h.captures) == 1
    assert len(started.read_text().splitlines()) == 1
    if finish == "resume":
        (worker_files / "mode").write_text("ok")
        h.until(lambda: "巡线观测" in h.status[-1].line_follow_detail)
        assert abs(h.status[-1].target_position.y - .05) < .003
