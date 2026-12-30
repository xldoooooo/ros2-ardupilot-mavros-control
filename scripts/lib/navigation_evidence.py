"""Read live, single-publisher evidence on either side of a ground navigation restart."""

import json
from pathlib import Path
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from correction_interfaces.msg import CorrectionStatus
from guided_interfaces.msg import ControlStatus
from std_msgs.msg import String


# Existing flight, correction and Odin status topics share the aircraft's domain.
CONTROL = "/onboard_control/status"
TAG = "/correction_service/status"
DRIVER = "/odin1/navigation_status"
# Keep the original ground observation window and maximum age of the last report.
CHECK_SECONDS = 4.0
MAX_AGE_SECONDS = 2.0
# Allow time for USB discovery and the restarted driver to connect.
RESTART_SECONDS = 90.0


def publishers(node, topic):
    """Read publisher identities even on ROS versions without a GID in callback metadata."""
    return {bytes(info.endpoint_gid).hex() for info in node.get_publishers_info_by_topic(topic)}


def driver_frame(message):
    """Never assemble a status from separate frames or non-object JSON."""
    try:
        frame = json.loads(message.data)
    except (ValueError, TypeError):
        return {}
    return frame if isinstance(frame, dict) else {}


def check_before(node, requested):
    """Require one fresh idle control source, no active Tag task and unambiguous ownership."""
    sources = {CONTROL: set(), TAG: set(), DRIVER: set()}
    sessions = set()
    received = {}

    def observe(topic):
        """Remember source changes even if the most recent frame alone looks safe."""
        current = publishers(node, topic)
        sources[topic].update(current)
        if len(sources[topic]) > 1:
            raise SystemExit(f"Ambiguous publishers for {topic}; switch refused")
        return current

    def remember(topic, message):
        """Associate the latest complete frame with a live publisher and receipt time."""
        if not observe(topic):
            return
        if topic == DRIVER:
            session = driver_frame(message).get("session_id")
            if isinstance(session, str) and session.strip():
                sessions.add(session)
        else:
            received[topic] = (time.monotonic(), message)

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(ControlStatus, CONTROL, lambda message: remember(CONTROL, message), qos)
    node.create_subscription(CorrectionStatus, TAG, lambda message: remember(TAG, message), qos)
    node.create_subscription(String, DRIVER, lambda message: remember(DRIVER, message), qos)
    deadline = time.monotonic() + CHECK_SECONDS
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    status_time, status = received.get(CONTROL, (0, None))
    if not observe(CONTROL) or status is None or time.monotonic() - status_time > MAX_AGE_SECONDS:
        raise SystemExit("No fresh onboard status; switch refused")
    # A same-mode restart may be needed to restore the missing local position.
    if not status.local_position_valid and status.navigation_frame != requested:
        raise SystemExit("A mode change requires a valid local position")
    if (not status.fcu_connected or status.armed or
            not status.on_ground or status.reboot_in_progress or status.controller_active or
            status.control_mode not in (status.MODE_IDLE, status.MODE_HOVER) or status.waypoint_count):
        raise SystemExit("Aircraft must be connected, unarmed, landed and idle without an active task")
    tag_time, tag = received.get(TAG, (0, None))
    if observe(TAG) and (tag is None or time.monotonic() - tag_time > MAX_AGE_SECONDS):
        raise SystemExit("Tag publisher has no fresh state; switch refused")
    if tag is not None and tag.active:
        raise SystemExit("Stop the active Odin-Tag task before changing navigation mode")
    observe(DRIVER)
    return {"sessions": sorted(sessions), "publishers": sorted(sources[DRIVER])}


def confirm_after(node, requested, previous):
    """Accept one complete live frame from a new driver session and publisher."""
    confirmed = False

    def update(message):
        """A latched old status, a split reply or a second publisher cannot prove restart."""
        nonlocal confirmed
        frame = driver_frame(message)
        session = frame.get("session_id")
        active = publishers(node, DRIVER)
        confirmed = (len(active) == 1 and active.isdisjoint(previous["publishers"]) and
                     isinstance(session, str) and bool(session.strip()) and
                     session not in previous["sessions"] and frame.get("mode") == requested and
                     frame.get("connected") is True)

    # Odin reports periodically. Volatile delivery excludes a retained pre-restart frame.
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(String, DRIVER, update, qos)
    deadline = time.monotonic() + RESTART_SECONDS
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if confirmed:
            print(f"[navigation-switch] driver confirmed {requested}; ground station may reconnect")
            return
    raise SystemExit(f"Restarted driver did not confirm {requested} from one new session")


def main():
    """Carry only the observed pre-restart identities into the confirmation process."""
    evidence = Path(sys.argv[1])
    checking = sys.argv[2] == "--before"
    rclpy.init()
    node = rclpy.create_node("navigation_switch_ground_check" if checking else "navigation_switch_result")
    try:
        if checking:
            evidence.write_text(json.dumps(check_before(node, sys.argv[3])))
            print("[navigation-switch] fresh unarmed/on-ground/idle evidence verified")
        else:
            confirm_after(node, sys.argv[2], json.loads(evidence.read_text()))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
