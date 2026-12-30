"""Exercise slow DDS calls, fresh inputs, and LAND ordering in the unchanged flight state machine."""
import re
import subprocess
import time

import pytest

pytestmark = pytest.mark.integration

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node, execute, point
from tests.support.navigation_node import navigation_node, navigation_process_settings
from tests.support.publish_delay import publish_delay_library


@pytest.fixture
def output_node(publish_delay_library, tmp_path, monkeypatch, request):
    """Set child-only injection parameters before constructing the existing ROS fixtures."""
    monkeypatch.setenv("LD_PRELOAD", str(publish_delay_library))
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros"))
    monkeypatch.setenv("ONBOARD_TEST_TRIGGER", str(tmp_path / "trigger"))
    monkeypatch.setenv("ONBOARD_TEST_TOPIC", "/avoidance_executor_double_mavros/setpoint_raw/attitude")
    monkeypatch.setenv("ONBOARD_TEST_DELAY_MS", "450")
    # getfixturevalue ensures the child inherits the hook before its launch.
    return request.getfixturevalue("calibration_node")


def log_path(tmp_path):
    """Locate the single native node's independent diagnostic sink."""
    path, = (tmp_path / "ros").glob("onboard-control-diagnostics-*.log")
    return path


def stage_times(text, field):
    """Read the last completed output's documented four-stage timing tuple."""
    line = [line for line in text.splitlines() if line.startswith("[CONTROL_OUTPUT]")][-1]
    return [float(v) for v in re.search(field + r"=\(([^)]+)\)", line)[1].split(",")]


@pytest.fixture
def slow_notice(publish_delay_library, tmp_path, monkeypatch, request):
    """Trace the fictitious child's outgoing calls, including those on other threads."""
    topic, duration, *mode = request.param
    trigger = tmp_path / "trigger"
    monkeypatch.setenv("LD_PRELOAD", str(publish_delay_library))
    monkeypatch.setenv("ONBOARD_TEST_TRIGGER", str(trigger))
    target = topic if topic == "/tf_static" else "/avoidance_executor_double_" + topic
    monkeypatch.setenv("ONBOARD_TEST_TOPIC", target)
    monkeypatch.setenv("ONBOARD_TEST_DELAY_MS", str(duration))
    if mode:
        monkeypatch.setenv("ONBOARD_TEST_DELAY_MODE", mode[0])
    monkeypatch.setenv("ONBOARD_TEST_TRACE_SENDS", "1")
    return trigger, topic, duration


def _sends(trigger):
    """Read RCL completion times, independent of delivery order between topics."""
    rows = trigger.with_suffix(".sends").read_text().splitlines()
    out = []
    for line in rows:
        stamp, topic, rc = line.split()
        assert rc == "0", line
        out.append((int(stamp), topic.removeprefix("/avoidance_executor_double_")))
    return out


def _assert_attitude_spacing(trigger, delayed, duration):
    """A 200 ms stall spans 20 ticks. Allow scheduling jitter, never a long output hole."""
    begin, end = (int(trigger.with_suffix(s).read_text()) for s in (".entered", ".returned"))
    sends = _sends(trigger)
    attitudes = [t for t, topic in sends if topic.endswith("/attitude") and begin < t < end]
    bounds = [begin, *attitudes, end]
    gap = max(b - a for a, b in zip(bounds, bounds[1:])) / 1.e6
    print(f"{delayed}: {len(attitudes)} attitudes during {duration} ms, longest gap {gap:.3f} ms")
    assert end - begin >= duration * 1_000_000
    assert len(attitudes) >= 16  # At least 80% of the expected 100 Hz stream.
    assert gap < 40.  # A missing run of four 10 ms periods is a regression.
    return sends


@pytest.mark.parametrize("slow_notice", [
    ("onboard/avoidance_path", 8000, "gate"), ("onboard/command_result", 15000, "gate"),
], indirect=True)
def test_backlog_delivers_every_ticket_to_the_real_ground_connection(slow_notice, avoidance_node, monkeypatch):
    """Verify actual DDS receipt after a burst, including a failed LAND surrounded by other tickets."""
    from ground_station_core import ros_connection
    from ground_station_core.command_results import CommandResults
    from ground_station_core.event_log import EventLog
    from ground_station_core.models import CommandRequest
    from guided_interfaces.srv import FlightCommand

    h = avoidance_node
    trigger, delayed, _ = slow_notice
    prefix = h.mavros.removesuffix("_mavros") + "_onboard"
    monkeypatch.setattr(ros_connection, "INTERFACE_PREFIX", prefix)
    monkeypatch.setattr(ros_connection, "STATUS_TOPIC", prefix + "/status")
    events = EventLog()
    results = CommandResults(events)
    connection = ros_connection.RosConnection(events)
    expected = []
    source = "avoidance-test"

    def issue(name):
        request = h.request(FlightCommand)
        request.ttl_ms = 3000
        request.command = request.COMMAND_LAND if name == "land" else request.COMMAND_CONFIGURE_RATES
        results.submitted(
            CommandRequest(request.sequence, name, lease_generation=request.lease_generation), source)
        assert h.call(h.flight, request).accepted
        return request.sequence

    try:
        connection.open(
            h.node.context.get_domain_id(), hardware=False, source_id=source,
            telemetry=ros_connection.VehicleTelemetry(source, h.client_instance), video=ros_connection.VideoTelemetry(),
            backend=ros_connection.BackendTelemetry(), results=results, after_status=lambda *_: None,
        )
        h.until(lambda: h.status[-1].message_rates_configured
                and h.node.count_subscribers(prefix + "/command_result") >= 2
                and connection.status_publishers() == 1)
        warmup = issue("set_rates")
        deadline = time.monotonic() + 2.
        while not results.wait_for_result(warmup, timeout=0) and time.monotonic() < deadline:
            connection.spin_once(lambda: False, None)
        cursor = results.wait_for_result(warmup, timeout=0).sequence
        trigger.touch()
        if delayed == "onboard/avoidance_path":
            h.until(trigger.with_suffix(".entered").exists)
        # The larger burst fills all but the eight terminal slots reserved for LAND.
        for index in range(125 if delayed == "onboard/avoidance_path" else 503):
            name = "land" if index == 30 else "set_rates"
            ticket = issue(name)
            if name == "land":
                # The fixture intentionally has no SetMode service.
                expected.append((ticket, name, False, True))
                land = ticket
            expected.append((ticket, name, True, name != "land"))
        if delayed == "onboard/command_result":
            # Exhaust all remaining slots with real LAND failures. Only their progress
            # updates may be refused, and every refusal must be visible before release.
            for _ in range(8):
                expected.append((issue("land"), "land", True, False))
            h.until(lambda: "机载通知发布失败累计 8 次" in h.status[-1].status_message)
            assert len(expected) == 512
        assert trigger.with_suffix(".entered").exists() and not trigger.with_suffix(".returned").exists()
        trigger.with_suffix(".release").touch()
        h.until(trigger.with_suffix(".returned").exists)
        h.until(lambda: sum(topic == "onboard/command_result" for _, topic in _sends(trigger)) == len(expected))
        h.spin(.14)  # The ground worker has not polled yet, even though every RCL send succeeded.
        deadline = time.monotonic() + 2.
        while len(results.results_after(cursor)) < len(expected) and time.monotonic() < deadline:
            connection.spin_once(lambda: False, None)
        observed = [(r.ticket, r.command, r.final, r.success) for r in results.results_after(cursor)]
        print(f"{delayed}: real ground received {len(observed)}/{len(expected)} results")
        assert results.wait_for_result(land, timeout=0) is not None
        assert observed == expected
    finally:
        trigger.with_suffix(".release").touch()
        connection.close()


@pytest.mark.parametrize("avoidance_node", [{
    "video_prefix": "/avoidance_executor_double_video", "waypoint_hold_seconds": 0.,
}], indirect=True)
@pytest.mark.parametrize("slow_notice", [
    ("onboard/avoidance_path", 8000, "gate"), ("onboard/command_result", 8000, "gate"),
], indirect=True)
def test_slow_display_or_result_cannot_move_a_capture_to_the_next_flight(slow_notice, avoidance_node):
    """Two flights each capture two distinct points before the other publisher is released."""
    from guided_interfaces.msg import VideoCapture, VideoControl, Waypoint
    from guided_interfaces.srv import ExecuteWaypoints
    from rclpy.qos import DurabilityPolicy, QoSProfile

    h = avoidance_node
    trigger, delayed, _ = slow_notice
    captures, states, expected = [], [], []
    prefix = "/avoidance_executor_double_video"
    capture = h.node.create_subscription(VideoCapture, prefix + "/capture", captures.append, 10)
    h.node.create_subscription(VideoControl, prefix + "/control", states.append,
                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    h.until(lambda: capture.get_publisher_count() == 1 and states and states[-1].enabled)
    trigger.touch()
    try:
        if delayed == "onboard/avoidance_path":
            h.until(trigger.with_suffix(".entered").exists)
        for flight in range(2):
            if flight:
                h.state.armed = False
                h.until(lambda: not h.status[-1].armed and not states[-1].enabled)
                h.state.armed = True
                h.until(lambda: h.status[-1].armed and states[-1].enabled)
            request = h.request(ExecuteWaypoints)
            request.ttl_ms = 3000
            for number in (1, 2):
                photo = f"{flight + 1}{number}"
                wp = Waypoint(is_inspection=True, has_photo_no=True, photo_no=photo)
                wp.position.z = h.height
                request.waypoints.append(wp)
                expected.append((request.sequence, number, photo))
            assert h.call(h.waypoints, request).accepted
            h.until(lambda: len(captures) == len(expected), 2.)
            assert [(c.mission_sequence, c.waypoint_index, c.photo_no) for c in captures] == expected
        assert trigger.with_suffix(".entered").exists() and not trigger.with_suffix(".returned").exists()
        assert [s.enabled for s in states] == [True, False, True]
        assert captures[1].sequence < states[1].sequence < states[2].sequence < captures[2].sequence
        assert [topic for _, topic in _sends(trigger) if topic.startswith("video/")] == [
            "video/capture", "video/capture", "video/control", "video/control", "video/capture", "video/capture"]
    finally:
        trigger.with_suffix(".release").touch()


@pytest.mark.parametrize("avoidance_node", [{"video_prefix": "/avoidance_executor_double_video"}], indirect=True)
@pytest.mark.parametrize("slow_notice", [
    ("video/capture", 200), ("onboard/command_result", 200),
    ("onboard/avoidance_path", 200), ("video/control", 200),
], indirect=True)
def test_reliable_stall_keeps_attitudes_and_arrival_order(slow_notice, calibration_node):
    """The same arrival must issue its capture, clear and terminal exactly once, even on a slow write."""
    from guided_interfaces.msg import CommandResult, VideoCapture
    from mavros_msgs.msg import ExtendedState

    trigger, delayed, duration = slow_notice
    h = calibration_node
    sub = h.node.create_subscription(VideoCapture, "/avoidance_executor_double_video/capture",
                                     h.captures.append, 10)
    try:
        h.until(lambda: sub.get_publisher_count() == 1)
        assert execute(h, [point(calibration=False, inspection=True)]).accepted
        h.until(lambda: any(r.command == "waypoints" and r.waypoint_index == 1 for r in h.results))
        trigger.touch()
        if delayed == "video/control":
            # One ground edge requests a recording stop. The next synthetic sample resumes recording.
            h.pubs["extended_state"].publish(ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND))
        h.until(lambda: trigger.with_suffix(".returned").exists() and h.captures
                and any(r.final and r.command == "waypoints" for r in h.results))
        final, = (r for r in h.results if r.command == "waypoints" and r.final)
        capture, = h.captures
        assert final.status == CommandResult.STATUS_SUCCEEDED and not h.land_calls
        assert (capture.source_id, capture.mission_sequence, capture.waypoint_index) == (
            final.source_id, final.sequence, 1)
        sends = _assert_attitude_spacing(trigger, delayed, duration)
        notices = [topic for _, topic in sends if topic in
                   ("video/capture", "onboard/avoidance_path", "onboard/command_result", "video/control")]
        start = notices.index("video/capture")
        assert notices[start:start+3] == ["video/capture", "onboard/avoidance_path", "onboard/command_result"]
        assert notices.count("video/capture") == notices.count("onboard/command_result") == 1
        if delayed == "video/control":
            assert notices.count("video/control") == 2
    finally:
        h.node.destroy_subscription(sub)


@pytest.mark.parametrize("avoidance_node", [{"video_prefix": "/avoidance_executor_double_video"}], indirect=True)
@pytest.mark.parametrize("slow_notice", [("video/capture", 0, "capture_error")], indirect=True)
def test_failed_capture_is_visible_and_does_not_strand_the_next_ticket(slow_notice, calibration_node):
    """Return an actual RCL error for capture 1, then verify capture 2 and the mission result."""
    from guided_interfaces.msg import CommandResult, VideoCapture

    trigger, _, _ = slow_notice
    h = calibration_node
    sub = h.node.create_subscription(VideoCapture, "/avoidance_executor_double_video/capture",
                                     h.captures.append, 10)
    try:
        h.until(lambda: sub.get_publisher_count() == 1)
        trigger.touch()
        assert execute(h, [point(calibration=False, inspection=True) for _ in range(2)]).accepted
        h.until(lambda: h.captures and any(r.command == "waypoints" and r.final for r in h.results)
                and "机载通知发布失败累计 1 次" in h.status[-1].status_message)
        final, = (r for r in h.results if r.command == "waypoints" and r.final)
        capture, = h.captures
        assert final.status == CommandResult.STATUS_SUCCEEDED and not h.land_calls
        assert capture.waypoint_index == 2 and capture.mission_sequence == final.sequence
        assert "Flight output failed: capture ticket=" in (trigger.parent / "avoidance-onboard.log").read_text()
        codes = [int(line.split()[-1]) for line in trigger.with_suffix(".sends").read_text().splitlines()
                 if "/avoidance_executor_double_video/capture" in line]
        assert len(codes) == 2 and codes[0] != 0 and codes[1] == 0
    finally:
        h.node.destroy_subscription(sub)


@pytest.mark.parametrize("slow_notice", [("/tf_static", 200)], indirect=True)
def test_map_display_keeps_the_last_single_origin_update(slow_notice, navigation_node):
    """Hold a local preview transform and send one final updated origin, without a refresh."""
    trigger, delayed, duration = slow_notice
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.attitudes and h.status[-1].controller_active)
    trigger.touch()
    h.until(trigger.with_suffix(".entered").exists)
    h.origin_z = .058
    h.emit_navigation()
    h.nav_enabled = False
    h.until(trigger.with_suffix(".returned").exists)
    h.until(lambda: h.display_transforms[-1].transforms[0].transform.translation.z == -.058)
    assert h.status[-1].navigation_ready and not h.mode_calls
    _assert_attitude_spacing(trigger, delayed, duration)


@pytest.mark.parametrize("avoidance_node", [{"video_prefix": "/avoidance_executor_double_video"}], indirect=True)
@pytest.mark.parametrize("slow_notice", [("video/capture", 8000, "gate")], indirect=True)
@pytest.mark.parametrize("land", [True, False], ids=["negative-land-ack", "capture-timeout"])
def test_stuck_capture_does_not_strand_results(slow_notice, calibration_node, monkeypatch, land):
    """A blocked final capture must not hide a LAND rejection behind the old waypoint result."""
    from guided_interfaces.msg import CommandResult, ControlStatus, VideoCapture
    from guided_interfaces.srv import AcquireControl, FlightCommand
    from mavros_msgs.srv import SetMode

    h = calibration_node
    trigger, _, _ = slow_notice
    service = next(s for s in h.node.services if s.srv_type is SetMode)

    def refuse(request, response):
        h.land_calls.append(request.custom_mode)
        response.mode_sent = False
        return response

    monkeypatch.setattr(service, "callback", refuse)
    original_grant = h.lease_generation
    sub = h.node.create_subscription(VideoCapture, "/avoidance_executor_double_video/capture",
                                     h.captures.append, 10)
    try:
        h.until(lambda: sub.get_publisher_count() == 1)
        assert execute(h, [point(calibration=False, inspection=True)]).accepted
        h.until(lambda: any(r.command == "waypoints" and r.waypoint_index == 1 for r in h.results))
        before = len(h.results)
        trigger.touch()
        h.until(trigger.with_suffix(".entered").exists)
        h.until(lambda: h.status[-1].reference_phase == ControlStatus.REFERENCE_PHASE_COMPLETE)
        assert len(h.results) == before
        expected = [("waypoints", CommandResult.STATUS_SUCCEEDED, True)]
        if land:
            assert h.command(FlightCommand.Request.COMMAND_LAND).accepted
            h.until(lambda: h.land_calls, .5)
            assert h.land_calls == ["LAND"]
            expected += [("land", CommandResult.STATUS_RUNNING, False), ("land", CommandResult.STATUS_FAILED, True)]
        # LAND breaks the existing head-of-line wait immediately, before the ordinary timeout.
        h.until(lambda: len(h.results) >= before + len(expected), .5 if land else 2.)
        assert [(r.command, r.status, r.final) for r in h.results[before:]] == expected
        h.until(lambda: "抓拍发布延迟，通知先行累计 1 次" in h.status[-1].status_message)
        assert not trigger.with_suffix(".returned").exists() and not h.captures
        assert not trigger.with_suffix(".late_attitude").exists()
        assert original_grant and all(r.lease_generation == original_grant for r in h.results[before:])
        # A same-name replacement must not acquire the photograph still in flight.
        h.leased = False
        release = h.request(AcquireControl)
        release.release, release.lease_duration_ms = True, 3000
        assert h.call(h.lease, release).granted
        h.client_instance += 1
        acquire = h.request(AcquireControl)
        acquire.lease_duration_ms = 3000
        assert h.call(h.lease, acquire).granted and h.lease_generation != original_grant
        h.leased = True
        h.until(lambda: h.status[-1].lease_generation == h.lease_generation)
        trigger.with_suffix(".release").touch()
        h.until(lambda: h.captures)
        capture, = h.captures
        assert (capture.mission_sequence, capture.waypoint_index) == (h.results[before].sequence, 1)
        assert (capture.source_id, capture.lease_generation) == (acquire.source_id, original_grant)
    finally:
        trigger.with_suffix(".release").touch()
        h.node.destroy_subscription(sub)


@pytest.mark.parametrize("slow_notice", [("onboard/command_result", 600)], indirect=True)
def test_land_does_not_wait_for_cancel_result(slow_notice, calibration_node):
    """Hold the cancelled ticket's result while checking actual LAND submission and no later output."""
    from guided_interfaces.msg import CommandResult, ControlStatus
    from guided_interfaces.srv import FlightCommand

    trigger, _, _ = slow_notice
    h = calibration_node
    assert h.execute(strategy=ControlStatus.STRATEGY_STRAIGHT).accepted
    h.until(lambda: h.attitudes and any(r.command == "waypoints" and r.waypoint_index == 1
                                      for r in h.results))
    before = len(h.results)
    trigger.touch()
    assert h.command(FlightCommand.Request.COMMAND_LAND).accepted
    h.until(lambda: trigger.with_suffix(".returned").exists() and len(h.results) >= before + 3)
    assert h.land_calls == ["LAND"]
    assert [(r.command, r.status, r.final) for r in h.results[before:]] == [
        ("waypoints", CommandResult.STATUS_CANCELLED, True),
        ("land", CommandResult.STATUS_RUNNING, False),
        ("land", CommandResult.STATUS_RUNNING, False),
    ]
    sent = int(trigger.with_suffix(".land_sent").read_text())
    assert sent < int(trigger.with_suffix(".returned").read_text())
    assert not trigger.with_suffix(".late_attitude").exists()


@pytest.mark.parametrize("slow_notice", [("onboard/avoidance_path", 1750)], indirect=True)
def test_latched_land_retries_during_path_refresh(slow_notice, calibration_node):
    """A display update in the retry timer must not delay the next safety request."""
    from guided_interfaces.msg import ControlStatus

    trigger, _, _ = slow_notice
    h = calibration_node
    h.policy = "blocked"
    assert h.execute().accepted
    h.until(lambda: h.land_calls)
    assert h.land_calls == ["LAND"]
    trigger.touch()
    # The synthetic flight controller acknowledges but stays in GUIDED.
    h.until(lambda: len(h.land_calls) >= 2)
    assert h.land_calls[:2] == ["LAND", "LAND"]
    assert h.status[-1].avoidance_state == ControlStatus.AVOIDANCE_LAND
    retry = int(trigger.with_suffix(".land_sent").read_text())
    h.until(trigger.with_suffix(".returned").exists)
    assert int(trigger.with_suffix(".entered").read_text()) < retry < int(
        trigger.with_suffix(".returned").read_text())
    assert not trigger.with_suffix(".late_attitude").exists()


@pytest.mark.parametrize("avoidance_node", [{"video_prefix": "/avoidance_executor_double_video"}], indirect=True)
@pytest.mark.parametrize("slow_notice", [("video/capture", 600)], indirect=True)
def test_shutdown_drains_accepted_outputs_before_context_shutdown(slow_notice, calibration_node):
    """SIGTERM must not invalidate the publisher between a pending capture and terminal result."""
    trigger, _, _ = slow_notice
    h = calibration_node
    assert execute(h, [point(calibration=False, inspection=True)]).accepted
    h.until(lambda: any(r.command == "waypoints" and r.waypoint_index == 1 for r in h.results))
    trigger.touch()
    h.until(trigger.with_suffix(".entered").exists)
    assert not trigger.with_suffix(".returned").exists()
    h.process.terminate()
    assert h.process.wait(timeout=10) == 0
    assert trigger.with_suffix(".returned").exists()
    sent = [topic for _, topic in _sends(trigger) if topic in
            ("video/capture", "onboard/avoidance_path", "onboard/command_result")]
    assert sent[sent.index("video/capture"):] == [
        "video/capture", "onboard/avoidance_path", "onboard/command_result"]


@pytest.mark.parametrize("delay_mode", ["sleep", "busy"])
def test_attitude_delay_keeps_inputs_fresh(publish_delay_library, tmp_path, monkeypatch, request, delay_mode):
    """A stalled real publish must not fabricate telemetry loss; CPU evidence separates wait/work."""
    monkeypatch.setenv("ONBOARD_TEST_DELAY_MODE", delay_mode)
    h = request.getfixturevalue("output_node")
    assert execute(h, [point()]).accepted
    h.until(lambda: bool(h.starts))
    (tmp_path / "trigger").touch()
    h.until(lambda: (tmp_path / "trigger.returned").exists())
    log = log_path(tmp_path)
    h.until(lambda: "[CONTROL_OUTPUT]" in log.read_text(), 3.)
    h.spin(.2)
    text = log.read_text()
    assert not h.land_calls and "[TELEMETRY_FAULT]" not in text
    assert h.status[-1].local_position_valid
    assert stage_times(text, "wall_ms")[2] >= 440.
    cpu = stage_times(text, "cpu_ms")[2]
    if delay_mode == "sleep":
        assert cpu < 80.
    else:
        assert cpu > 100.
    assert "voluntary_switches=" in text and "involuntary_switches=" in text
    timing = [line for line in text.splitlines() if line.startswith("[CONTROL_TIMING]")][-1]
    assert 0. <= float(re.search(r"pose_age_ms=([\d.]+)", timing)[1]) < 100.
    assert 0. <= float(re.search(r"velocity_age_ms=([\d.]+)", timing)[1]) < 100.


def test_tracking_publish_delay_keeps_control_running(publish_delay_library, tmp_path, monkeypatch, request):
    """A slow opt-in diagnostic publish cannot hold either flight lock or stop setpoints."""
    from guided_interfaces.msg import TrackingSample
    from guided_interfaces.srv import FlightCommand
    from rclpy.qos import qos_profile_sensor_data

    monkeypatch.setenv("LD_PRELOAD", str(publish_delay_library))
    monkeypatch.setenv("ONBOARD_TEST_TRIGGER", str(tmp_path / "trigger"))
    monkeypatch.setenv("ONBOARD_TEST_TOPIC", "/avoidance_executor_double_onboard/tracking_sample")
    monkeypatch.setenv("ONBOARD_TEST_DELAY_MS", "600")
    h = request.getfixturevalue("calibration_node")
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    samples = []
    subscription = h.node.create_subscription(
        TrackingSample, h.mavros.replace("_mavros", "_onboard") + "/tracking_sample",
        samples.append, qos_profile_sensor_data)
    try:
        h.until(lambda: len(samples) > 5)
        before = len(h.attitudes)
        (tmp_path / "trigger").touch()
        h.spin(.5)
        assert len(h.attitudes) > before + 20
        h.until(lambda: (tmp_path / "trigger.returned").exists())
        assert h.status[-1].controller_active and not h.land_calls
        h.until(lambda: samples[-1].sequence > samples[0].sequence + 40)
    finally:
        h.node.destroy_subscription(subscription)


def test_land_waits_for_inflight_output_without_blocking_inputs(publish_delay_library, tmp_path, monkeypatch, request):
    """LAND follows the started publish, while the independent input group keeps receiving."""
    from guided_interfaces.srv import FlightCommand

    # Override the child launch environment after output_node's defaults are prepared.
    original = subprocess.Popen

    def launch(args, **kwargs):
        """Set a long but bounded injection for the native controller only."""
        kwargs["env"]["ONBOARD_TEST_DELAY_MS"] = "1400"
        return original(args, **kwargs)

    monkeypatch.setattr(subprocess, "Popen", launch)
    h = request.getfixturevalue("output_node")
    assert execute(h, [point()]).accepted
    h.until(lambda: bool(h.starts))
    (tmp_path / "trigger").touch()
    h.until(lambda: (tmp_path / "trigger.entered").exists())
    command = h.request(FlightCommand)
    command.command, command.ttl_ms = command.COMMAND_LAND, 3000
    future = h.flight.call_async(command)
    h.spin(.15)
    assert not future.done() and not h.land_calls
    log = log_path(tmp_path)
    h.until(lambda: "[PUBLISH_INFLIGHT]" in log.read_text(), 2.)
    line = next(line for line in log.read_text().splitlines() if line.startswith("[PUBLISH_INFLIGHT]"))
    ages = [float(v) for v in re.search(r"input_age_ms=\(([^)]+)\)", line)[1].split(",")]
    assert all(0. <= age < 100. for age in ages)
    h.until(future.done)
    assert future.result().accepted and (tmp_path / "trigger.returned").exists()
    h.until(lambda: h.land_calls == ["LAND"])
    assert int((tmp_path / "trigger.returned").read_text()) <= int((tmp_path / "trigger.land_sent").read_text())
    assert not (tmp_path / "trigger.late_attitude").exists()
    h.spin(.2)
    count = len(h.attitudes)
    h.spin(.3)
    assert len(h.attitudes) == count
    assert not (tmp_path / "trigger.late_attitude").exists()
    assert "[TELEMETRY_FAULT]" not in log.read_text()


def test_status_observes_repeated_publisher_conflict_before_land(calibration_node):
    """A silent extra publisher must be observed repeatedly before the protection takes effect."""
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import FlightCommand
    from mavros_msgs.msg import AttitudeTarget

    h = calibration_node
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_HOVER and h.attitudes)
    assert not h.status[-1].setpoint_conflict
    checkpoint = len(h.status)
    rival = h.node.create_publisher(AttitudeTarget, h.mavros + "/setpoint_raw/attitude", 1)
    try:
        h.until(lambda: h.status[-1].setpoint_conflict)
        # Discovery may add earlier clear samples. A single observation cannot trip the guard.
        observed = h.status[checkpoint:]
        assert len(observed) >= 3
        assert all(not s.setpoint_conflict and s.controller_active for s in observed[:-1])
        assert observed[-1].controller_active and observed[-1].control_mode == ControlStatus.MODE_HOVER
        h.until(lambda: h.land_calls and h.status[-1].control_mode == ControlStatus.MODE_LAND)
    finally:
        h.node.destroy_publisher(rival)
    h.until(lambda: not h.status[-1].setpoint_conflict)
    assert h.land_calls == ["LAND"]
    assert h.status[-1].failsafe_reason == "检测到多个姿态 setpoint 发布者"
    assert not h.status[-1].controller_active


def test_status_delay_leaves_control_running(publish_delay_library, tmp_path, monkeypatch, request):
    """The ten-Hz status publisher must hold neither flight lock during DDS work."""
    original = subprocess.Popen

    def launch(args, **kwargs):
        """Select only the fictitious status topic for this child."""
        kwargs["env"]["ONBOARD_TEST_TOPIC"] = "/avoidance_executor_double_onboard/status"
        return original(args, **kwargs)

    monkeypatch.setattr(subprocess, "Popen", launch)
    h = request.getfixturevalue("output_node")
    assert execute(h, [point()]).accepted
    h.until(lambda: bool(h.starts))
    times = []
    from mavros_msgs.msg import AttitudeTarget
    from rclpy.qos import qos_profile_sensor_data
    subscription = h.node.create_subscription(AttitudeTarget, h.mavros + "/setpoint_raw/attitude",
                                               lambda _: times.append(time.monotonic()), qos_profile_sensor_data)
    h.spin(.2)
    (tmp_path / "trigger").touch()
    h.until(lambda: (tmp_path / "trigger.returned").exists())
    log = log_path(tmp_path)
    h.until(lambda: "slow_operation=status_publish" in log.read_text(), 3.)
    assert max(b-a for a, b in zip(times, times[1:])) < .1
    assert not h.land_calls and "[TELEMETRY_FAULT]" not in log.read_text()
    h.node.destroy_subscription(subscription)
