"""Read-only, leased detection of the current waypoint's ID.

The controller pairs acquisition stamps with raw history. This worker has no
access to the calibration estimator, its ROI history, revision or apply path.
"""
from contextlib import closing
import threading
import time

import cv2
import numpy as np
import _correction_native as native
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from correction_interfaces.msg import TagObservation, TagWatch
from .shared_camera import Frame, Reader
from .synchronizer import stamp_to_nanoseconds
from .tag_dictionary import dictionary_ids

# Five missed renewals release the stream even if the controller disappeared.
LEASE_S = 1.0
# Half resolution is used only for ID decoding. Never feed it into pose estimation.
WATCH_HZ = 10.0
WATCH_SCALE = 0.5
# Leave room for hover drift during sampling, measured on the short image side.
MIN_EDGE_FRACTION = 0.04
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def visible(detector, gray, tag_id):
    """Require four complete corners with a margin, without seeking the image center."""
    ids, corners = detector.detect(gray, {tag_id})
    size = np.array(gray.shape[::-1]) * WATCH_SCALE
    margin = MIN_EDGE_FRACTION * min(size)
    for found, points in zip(ids, corners):
        if found == tag_id and np.all(points >= margin) and np.all(points <= size - 1 - margin):
            return True
    return False


class VirtualReader:
    """Supply selected original, stamped JPEGs from the isolated simulator."""

    def __init__(self, node):
        self.node = node
        self.limit = native.CaptureRateLimiter(WATCH_HZ)
        self.frame = None
        self.condition = threading.Condition()
        self.subscription = node.create_subscription(
            CompressedImage, node.config.topics["camera_image"] + "/compressed",
            self.receive, LATEST,
        )

    def receive(self, message):
        """Keep one selected message and decode outside the executor."""
        stamp = stamp_to_nanoseconds(message.header.stamp)
        age = self.node.get_clock().now().nanoseconds - stamp
        if not 0 <= age <= self.node.config.camera.max_capture_age_ms * 1e6 or not self.limit.accept(stamp):
            return
        with self.condition:
            self.frame = message
            self.condition.notify()

    def latest(self):
        with self.condition:
            if not self.condition.wait_for(lambda: self.frame is not None, timeout=.2):
                return None
            message, self.frame = self.frame, None
        if message.format.lower() != "jpeg":
            raise ValueError("预检测需要原始 JPEG")
        gray = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        cfg = self.node.config.camera
        if gray is None or gray.shape != (cfg.height, cfg.width):
            raise ValueError("预检测 JPEG 解码或尺寸错误")
        return Frame(0, 0, stamp_to_nanoseconds(message.header.stamp), b"", gray)

    def close(self):
        self.node.destroy_subscription(self.subscription)


class TagObserver:
    """Use one latest-only stream for each token and drop any late results."""

    def __init__(self, node):
        self.node = node
        self.condition = threading.Condition()
        self.target = None
        self.deadline = 0.
        self.done = False
        self.pub = node.create_publisher(TagObservation, "/correction_service/tag_observation", LATEST)
        node.create_subscription(TagWatch, "/correction_service/tag_watch", self.watch, LATEST)
        self.thread = threading.Thread(target=self.run, name="tag-watch", daemon=True)
        self.thread.start()

    def watch(self, request):
        """Do not refresh a frame fence on a normal renewal."""
        now = time.monotonic()
        with self.condition:
            if (not request.token or request.tag_id not in self.node.config.tags
                    or request.tag_id not in dictionary_ids()):
                self.target = None
            else:
                key = (request.token, request.tag_id)
                if self.target is None or self.target[:2] != key or now >= self.deadline:
                    self.target = (*key, self.node.get_clock().now().nanoseconds)
                self.deadline = now + LEASE_S
            self.condition.notify_all()

    def current(self, target):
        with self.condition:
            return not self.done and self.target is target and time.monotonic() < self.deadline

    def run(self):
        """Only the worker opens, reads and releases a stream, never the ROS callback."""
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.done or self.target is not None)
                if self.done:
                    return
                target = self.target
                if time.monotonic() >= self.deadline:
                    self.target = None
                    continue
            try:
                if self.node.virtual_camera:
                    reader = VirtualReader(self.node)
                else:
                    reader = Reader(self.node.config, hz=WATCH_HZ)
                with closing(reader):
                    self.observe(reader, target)
            except Exception as exc:
                if self.current(target):
                    self.node.get_logger().warning(f"下视预检测中断：{exc}", throttle_duration_sec=2.)
                    self.publish(target, 0, False, str(exc)[:160] or "下视预检测中断")
                    with self.condition:
                        self.condition.wait_for(lambda: not self.current(target), timeout=.5)

    def observe(self, reader, target):
        """No corner refinement, undistortion or PnP on this path."""
        detector = native.Detector(WATCH_SCALE, False)
        _, tag_id, last = target
        max_age = self.node.config.camera.max_capture_age_ms * 1e6
        while self.current(target):
            item = reader.latest()
            if item is None:
                continue
            stamp, gray = item.stamp_ns, item.gray
            if stamp <= last or not 0 <= self.node.get_clock().now().nanoseconds - stamp <= max_age:
                continue
            last = stamp
            seen = visible(detector, gray, tag_id)
            if 0 <= self.node.get_clock().now().nanoseconds - stamp <= max_age:
                self.publish(target, stamp, seen, "")

    def publish(self, target, stamp, visible, error):
        """Invalid frames cannot be mistaken for a negative observation."""
        if self.current(target):
            msg = TagObservation(token=target[0], tag_id=target[1], visible=visible, error=error)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            msg.header.frame_id = self.node.config.camera.frame_id
            self.pub.publish(msg)

    def close(self):
        with self.condition:
            self.done = True
            self.condition.notify_all()
        self.thread.join()
