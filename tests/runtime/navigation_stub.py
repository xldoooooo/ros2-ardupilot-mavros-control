"""Deliver deterministic ROS messages to the restart worker in its own interpreter."""

import json
import os
import sys
import time
from types import SimpleNamespace


# The shell worker imports this file as rclpy via its disposable checkout.
SCENARIO = os.environ["SCENARIO"]
# Keep message receipt and both original deadlines on the same synthetic clock.
now = 0.0
time.monotonic = lambda: now
sys.modules["rclpy.qos"] = SimpleNamespace(
    QoSProfile=SimpleNamespace, ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1, RELIABLE=2),
    DurabilityPolicy=SimpleNamespace(VOLATILE=1, TRANSIENT_LOCAL=2),
)
sys.modules["guided_interfaces.msg"] = SimpleNamespace(ControlStatus=object)
sys.modules["correction_interfaces.msg"] = SimpleNamespace(CorrectionStatus=object)
sys.modules["std_msgs.msg"] = SimpleNamespace(String=object)


def init():
    """No ROS context is opened."""


def shutdown():
    """No ROS context is left open."""


class Node:
    """Dispatch messages by topic and publisher identity, without any network access."""

    def __init__(self, name):
        """Separate the ground precheck from the restarted driver."""
        self.before = name == "navigation_switch_ground_check"
        self.subscriptions = {}
        self.turn = 0

    def create_subscription(self, message_type, topic, callback, qos):
        """Register a callback without connecting a real subscriber."""
        self.subscriptions[topic] = callback

    def count_publishers(self, topic):
        """Report concurrent publishers independently of the last message."""
        if topic.startswith("/onboard"):
            return 2 if SCENARIO in ("busy-idle", "idle-busy") else 1
        if topic.startswith("/correction"):
            return {"two-tag": 2, "tag": 1}.get(SCENARIO, 0)
        return 2 if not self.before and SCENARIO == "two-drivers" else 1

    def get_publishers_info_by_topic(self, topic):
        """Model a source changing after a prior endpoint has left the graph."""
        generation = 10 if self.before or SCENARIO == "same-publisher" else 0
        if SCENARIO == "swapped-control" and topic.startswith("/onboard") and self.turn > 10:
            generation += 1
        return [SimpleNamespace(endpoint_gid=bytes([source + 1 + generation]))
                for source in range(self.count_publishers(topic))]

    def destroy_node(self):
        """Release the fake subscriptions."""
        self.subscriptions.clear()


def create_node(name):
    """Mirror the worker's node constructor."""
    return Node(name)


def spin_once(node, timeout_sec):
    """Send ordered conflicting states and disjoint, malformed or complete driver frames."""
    global now
    now += timeout_sec
    node.turn += 1
    for topic, callback in node.subscriptions.items():
        for source in range(node.count_publishers(topic)):
            if topic.startswith("/onboard"):
                if SCENARIO == "no-control" or (SCENARIO == "stale" and now > 1):
                    continue
                busy = SCENARIO.split("-")[source] == "busy"
                message = SimpleNamespace(
                    fcu_connected=True, local_position_valid=SCENARIO != "lost-position-map",
                    navigation_frame="map" if SCENARIO == "lost-position-map" else "odom",
                    armed=busy, on_ground=True,
                    reboot_in_progress=False, controller_active=False,
                    control_mode=0, MODE_IDLE=0, MODE_HOVER=3, waypoint_count=0,
                )
            elif topic.startswith("/correction"):
                message = SimpleNamespace(active=source == 0)
            else:
                frame = {"session_id": "new", "mode": "odom", "connected": True}
                if node.before or SCENARIO == "same-session":
                    frame["session_id"] = "old"
                elif SCENARIO == "split":
                    frame.pop("mode" if node.turn % 2 else "connected")
                elif SCENARIO == "bad-type":
                    frame["connected"] = "false"
                elif SCENARIO == "no-session":
                    del frame["session_id"]
                elif SCENARIO == "reconnected" and node.turn == 1:
                    frame["connected"] = False
                message = SimpleNamespace(data=json.dumps(frame))
            callback(message)
