"""Exercise Odin loss while a private FCU double keeps sending healthy local telemetry."""
import json
import time

import pytest
from geometry_msgs.msg import PoseStamped
from guided_interfaces.msg import CommandResult, ControlStatus
from guided_interfaces.srv import FlightCommand
from mavros_msgs.msg import SysStatus
from mavros_msgs.srv import SetMode
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from std_msgs.msg import String

from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings

pytestmark = [
    pytest.mark.integration,
    pytest.mark.parametrize("avoidance_node", [{"require_odin": True}], indirect=True),
]


@pytest.fixture
def odin(navigation_node):
    """Allow independent loss of raw, vision and auxiliary pose without altering the FCU."""
    h = navigation_node
    assert not h.status[-1].navigation_ready
    vision = h.node.create_publisher(PoseStamped, h.mavros + "/vision_pose/pose", 10)
    raw = h.node.create_publisher(Odometry, "/odin1/odometry_highfreq", 10)
    aux = h.node.create_publisher(PoseStamped, "/extnav/pose_fcu", 10)
    h.missing, h.identity, h.replay = set(), "", None

    def tick():
        pose = PoseStamped()
        pose.header.stamp = h.node.get_clock().now().to_msg()
        pose.header.frame_id = "odom"
        pose.pose.orientation.w = 1.
        pose.pose.position.x = h.position_x
        pose.pose.position.z = h.height
        if "raw" not in h.missing:
            odom = Odometry(header=pose.header, child_frame_id="fcu")
            odom.pose.pose = pose.pose
            raw.publish(odom)
        if "aux" not in h.missing:
            aux.publish(pose)
        if "vision" not in h.missing:
            if h.replay is not None:
                pose.header.stamp = h.replay
            vision.publish(pose)
        if h.identity:
            h.nav_status_pub.publish(String(data=json.dumps(dict(
                mode="odom", session_id=h.identity, connected=True,
                map_path="", localized=False, tf_age_seconds=-1.))))

    timer = h.node.create_timer(.025, tick)
    h.until(lambda: h.status[-1].navigation_ready and
            all(p.get_subscription_count() for p in (vision, raw, aux, h.nav_status_pub)))
    yield h
    h.node.destroy_timer(timer)
    assert not h.arm_calls


def _fly_double(h):
    """Change only the synthetic feedback. Never call an arming or takeoff endpoint."""
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.until(lambda: h.attitudes and h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)


@pytest.mark.parametrize("fault", ["input", "bridge", "replay", "identity"])
def test_loss_stops_waypoints_and_latches_until_ground(odin, fault):
    """Keep FCU pose fresh. A confirmed loss must stop output even if LAND is not read back."""
    h = odin
    _fly_double(h)
    h.identity = "first"  # A late first odom identity cannot invalidate the mission.
    h.spin(.25)
    assert h.status[-1].controller_active and not h.mode_calls
    started = time.monotonic()
    if fault == "identity":
        h.identity = "reconnected"
    elif fault == "replay":
        h.replay = h.node.get_clock().now().to_msg()
    else:
        h.missing = {"vision", "raw" if fault == "input" else "aux"}
    h.until(lambda: h.mode_calls == ["LAND"])
    print(f"Odin {fault} to LAND {(time.monotonic() - started) * 1000:.0f} ms")
    h.until(lambda: not h.status[-1].controller_active and not h.status[-1].navigation_ready)
    assert h.status[-1].local_position_valid
    h.missing.clear()
    h.replay = None
    h.spin(.15)
    count = len(h.attitudes)
    assert not h.execute_navigation().accepted
    for command in (FlightCommand.Request.COMMAND_HOVER, FlightCommand.Request.COMMAND_CANCEL):
        assert not h.command(command).accepted
    h.until(lambda: len(h.mode_calls) >= 2)
    assert h.mode_calls == ["LAND", "LAND"] and len(h.attitudes) == count
    h.state.mode = "LOITER"
    h.until(lambda: h.status[-1].autopilot_mode == "LOITER")
    h.spin(1.2)
    assert len(h.mode_calls) == 2
    h.state.armed = False
    h.until(lambda: h.status[-1].on_ground and h.status[-1].navigation_ready)
    assert not h.status[-1].controller_active and not h.status[-1].waypoint_count


def test_short_gap_single_observer_and_frozen_position_are_advisory(odin):
    """Static source coordinates are normal at rest. Motion without progress merits a warning."""
    h = odin
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.spin(.8)
    assert h.status[-1].controller_active and "告警" not in h.status[-1].navigation_detail
    h.missing = {"raw", "aux", "vision"}
    h.spin(.32)
    h.missing.clear()
    h.spin(.3)
    assert not h.mode_calls and h.status[-1].controller_active
    for stream in ("vision", "raw"):
        h.missing = {stream}
        h.spin(.8)
        assert h.status[-1].navigation_ready and "告警" in h.status[-1].navigation_detail
        assert not h.mode_calls and h.status[-1].controller_active
        h.missing.clear()
        h.until(lambda: "告警" not in h.status[-1].navigation_detail)
    assert h.execute(strategy=0, generator=0, goal_x=1.).accepted
    h.until(lambda: "持续不变" in h.status[-1].navigation_detail)
    assert not h.mode_calls and h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT
    # A warning must still allow reaching the goal and completing the same command.
    h.position_x = h.height = 1.
    h.until(lambda: any(r.final and r.status == CommandResult.STATUS_SUCCEEDED
                        and r.waypoint_count == 1 for r in h.results))
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_HOVER)
    assert not h.mode_calls


def test_fcu_health_flags_require_present_enabled_sensors_and_only_warn(odin):
    """A bad FCU health bit is informative even while all pose streams remain fresh."""
    h = odin
    health = h.node.create_publisher(SysStatus, h.mavros + "/sys_status", 10)
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: health.get_subscription_count() > 0)
    vision, ahrs = 1 << 7, 1 << 21  # MAV_SYS_STATUS_SENSOR_VISION_POSITION and MAV_SYS_STATUS_AHRS.
    status = SysStatus(sensors_present=vision, sensors_enabled=ahrs)
    timer = h.node.create_timer(.05, lambda: health.publish(status))
    try:
        h.spin(.25)
        assert "告警" not in h.status[-1].navigation_detail
        status.sensors_enabled = status.sensors_present = vision | ahrs
        h.until(lambda: "视觉定位异常" in h.status[-1].navigation_detail)
        status.sensors_health = vision
        h.until(lambda: "姿态航向" in h.status[-1].navigation_detail)
        status.sensors_health |= ahrs
        h.until(lambda: "告警" not in h.status[-1].navigation_detail)
        assert not h.mode_calls and h.status[-1].controller_active and h.status[-1].navigation_ready
    finally:
        h.node.destroy_timer(timer)


@pytest.mark.parametrize("takeover", [False, True])
def test_loss_without_control_cannot_request_land(odin, takeover):
    """Never take over an aircraft under external control, including a cold observer."""
    h = odin
    if takeover:
        _fly_double(h)
        h.state.mode = "LOITER"
        h.until(lambda: not h.status[-1].controller_active)
    else:
        h.state.armed = True
        h.until(lambda: h.status[-1].armed)
    h.missing = {"vision", "aux"}
    h.until(lambda: not h.status[-1].navigation_ready)
    assert not h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    assert not h.mode_calls and not h.status[-1].controller_active


def test_ground_origin_change_ends_only_the_pending_start(odin):
    """An aborted preparation must not require a flight to reset its ground identity."""
    h = odin
    h.identity = "before"
    h.state.mode = "STABILIZE"
    h.until(lambda: h.status[-1].on_ground and h.status[-1].autopilot_mode == "STABILIZE")
    gate = Future()

    async def pause(request, response):
        h.mode_calls.append(request.custom_mode)
        await gate
        response.mode_sent = False
        return response

    # Only the mode service pauses. State, heartbeats and Odin must continue on their timers.
    h.node.destroy_service(next(s for s in h.node.services if s.srv_type is SetMode))
    h.node.create_service(SetMode, h.mavros + "/set_mode", pause, callback_group=ReentrantCallbackGroup())
    h.spin(.2)
    try:
        assert h.execute_navigation().accepted
        h.until(lambda: h.mode_calls == ["GUIDED"])
        h.identity = "after"
        h.until(lambda: any(r.final and "Odin" in r.message for r in h.results))
        h.until(lambda: h.status[-1].navigation_ready and not h.status[-1].waypoint_count)
    finally:
        gate.set_result(True)
        h.spin(.1)
    assert h.mode_calls == ["GUIDED"] and not h.attitudes
