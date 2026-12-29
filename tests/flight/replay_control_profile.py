"""Explicit P2 control timing probes. Only use the isolated native-node fixture."""

from math import ceil

import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node, execute, point
from tests.support.navigation_node import navigation_node, navigation_process_settings
from tests.support.publish_delay import publish_delay_library

pytestmark = pytest.mark.integration


def gaps(h, begin, misses):
    """Report ROS source-stamp gaps separately from the native deadline counter."""
    stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in h.attitudes[begin:]]
    intervals = sorted((b - a) / 1.e6 for a, b in zip(stamps, stamps[1:]))
    assert intervals and intervals[0] > 0.
    values = [intervals[ceil(p * len(intervals)) - 1] for p in (.50, .95, .99, 1.)]
    return (f"outputs={len(stamps)} gap_ms(p50,p95,p99,max)="
            f"{','.join(format(n, '.3f') for n in values)} "
            f"deadline_delta={h.status[-1].deadline_miss_count - misses}")


@pytest.mark.parametrize("moving", [False, True])
@pytest.mark.parametrize("length", [4, 128])
@pytest.mark.parametrize("size", [1, 32, 256])
def test_map_output_spacing(navigation_node, size, length, moving):
    """Vary the number and cost of waypoint copies while staying on the same first leg."""
    from guided_interfaces.msg import Waypoint
    from guided_interfaces.srv import ExecuteWaypoints

    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    req = h.request(ExecuteWaypoints)
    req.ttl_ms, req.coordinate_frame, req.tracking_controller = 3000, "map", 1
    points = []
    for index in range(size):
        wp = Waypoint(yaw=-.5, is_inspection=True, has_photo_no=True, photo_no=str(index).zfill(length))
        wp.position.x, wp.position.y, wp.position.z = 1002. + .01 * index, -2000., 8.
        points.append(wp)
    req.waypoints = points
    response = h.call(h.waypoints, req)
    assert response.accepted, response.message
    h.until(lambda: h.status[-1].target_position.x > 3.99 and len(h.attitudes) >= 10)
    begin, misses = len(h.attitudes), h.status[-1].deadline_miss_count
    base = h.translation[0]
    for step in range(30):
        if moving:
            h.translation[0] = base + .004 * (step + 1)
        h.spin(.06)
    assert h.status[-1].navigation_ready and h.status[-1].controller_active
    assert not h.mode_calls and not h.arm_calls
    assert h.status[-1].target_position.x == pytest.approx(4.12 if moving else 4., abs=.02)
    print(f"map points={size} digits={length} moving={moving} {gaps(h, begin, misses)}")


@pytest.fixture
def delay(publish_delay_library, tmp_path, monkeypatch, request):
    """Use only the fictitious node's reliable result or capture publisher."""
    trigger = tmp_path / "trigger"
    monkeypatch.setenv("LD_PRELOAD", str(publish_delay_library))
    monkeypatch.setenv("ONBOARD_TEST_TRIGGER", str(trigger))
    monkeypatch.setenv("ONBOARD_TEST_TOPIC", "/avoidance_executor_double_" + request.param)
    monkeypatch.setenv("ONBOARD_TEST_DELAY_MS", "200")
    return request.param, trigger


@pytest.mark.parametrize("delay", ["video/capture", "onboard/command_result"], indirect=True)
@pytest.mark.parametrize("avoidance_node", [{"video_prefix": "/avoidance_executor_double_video"}], indirect=True)
def test_reliable_publication_spacing(delay, calibration_node):
    """Delay only the final waypoint transition, retaining exactly one capture and one success."""
    from guided_interfaces.msg import CommandResult, VideoCapture

    topic, trigger = delay
    h = calibration_node
    sub = h.node.create_subscription(VideoCapture, "/avoidance_executor_double_video/capture",
                                     h.captures.append, 10)
    try:
        h.until(lambda: sub.get_publisher_count() == 1)
        assert execute(h, [point(calibration=False, inspection=True)]).accepted
        h.until(lambda: any(r.command == "waypoints" and r.waypoint_index == 1 for r in h.results))
        begin, misses = len(h.attitudes), h.status[-1].deadline_miss_count
        trigger.touch()
        h.until(lambda: trigger.with_suffix(".returned").exists())
        h.until(lambda: h.captures and any(r.final and r.command == "waypoints" for r in h.results))
        h.spin(.3)
        final, = (r for r in h.results if r.final and r.command == "waypoints")
        capture, = h.captures
        assert final.status == CommandResult.STATUS_SUCCEEDED and not h.land_calls
        assert capture.mission_sequence == final.sequence and capture.source_id == final.source_id
        assert capture.waypoint_index == final.waypoint_index == 1
        print(f"delay={topic} {gaps(h, begin, misses)}")
    finally:
        h.node.destroy_subscription(sub)
