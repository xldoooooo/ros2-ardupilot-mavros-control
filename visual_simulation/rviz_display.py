"""ROS-only view process for the recording cursor. No commands or flight subscriptions."""

from __future__ import annotations

import subprocess
import sys
import time
from bisect import bisect_right
from collections import defaultdict
from math import cos, pi, sin
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .camera import Projection
from .coordinates import quaternion
from .ground import CELLS, tag_image
from .recording import TIME, Recording
from .scene import line_paths, tag_corners
from .sitl.isolation import check_namespace

WORLD = "visual_world"
COLORS = {"truth": "088467", "raw": "c9760a", "extnav": "167bc8", "ekf": "9246c2", "reference": "db4361"}


def _point(xyz):
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


def _transform(frame, pose, stamp):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = WORLD, frame, stamp
    pos, q = msg.transform.translation, msg.transform.rotation
    pos.x, pos.y, pos.z = map(float, pose[:3])
    q.x, q.y, q.z, q.w = quaternion(*pose[3:])
    return msg


class Geometry:
    """Ground and vehicle primitives. Every measurement remains in metric world coordinates."""

    def __init__(self):
        self.markers = []
        self.indices = defaultdict(int)

    def add(self, name, kind, color, size, *, points=(), pos=None, text="", frame=WORLD, alpha=1.0):
        marker = Marker(ns=name, id=self.indices[name], type=kind, action=Marker.ADD)
        self.indices[name] += 1
        marker.header.frame_id = frame
        marker.frame_locked = frame != WORLD
        marker.pose.orientation.w = 1.0
        if pos is not None:
            marker.pose.position = _point(pos)
        marker.text = text
        marker.scale.x, marker.scale.y, marker.scale.z = map(float, size)
        marker.color.r, marker.color.g, marker.color.b = [v / 255 for v in bytes.fromhex(color)]
        marker.color.a = alpha
        marker.points = [_point(p) for p in points]
        self.markers.append(marker)

    def polyline(self, name, color, width, points, frame=WORLD):
        if len(points) >= 2:
            self.add(name, Marker.LINE_STRIP, color, (width, 0, 0), points=points, frame=frame)

    def scene(self, scene, *, show_waypoints=True):
        z = scene["ground_z"]
        for line, path in zip(scene["lines"], line_paths(scene)):
            self.polyline("Tape", "161a20", line.get("width", 0.015), [(x, y, z) for x, y in path])
        for tag in scene["tags"]:
            self.tag(tag, z)
        for cover in scene.get("occluders", []):
            self.polyline(
                "Occlusion",
                "556779",
                0.013,
                [(x, y, z + 0.002) for x, y in [*cover["points"], cover["points"][0]]],
            )
        if not show_waypoints:
            return
        points = defaultdict(list)
        for i, w in enumerate(scene["waypoints"]):
            points[w["x"], w["y"], w["z"]].append(str(i))
        for (x, y, h), indexes in points.items():
            self.add("Waypoints", Marker.SPHERE, "db4361", (0.083,) * 3, pos=(x, y, h))
            self.add(
                "Waypoints",
                Marker.TEXT_VIEW_FACING,
                "97314a",
                (0, 0, 0.14),
                pos=(x, y, h + 0.21),
                text="W" + "/".join(indexes),
            )

    def tag(self, tag, z):
        """Generate the actual code cells from ID, size and orientation, without photographs."""
        corners = tag_corners(dict(tag, z=z + 0.003))
        n = CELLS[tag.get("family", "tag36h11")]
        image = tag_image(dict(tag, texture=None))
        cells = cv2.resize(image, (n + 2, n + 2), interpolation=cv2.INTER_NEAREST)[1:-1, 1:-1, 0]
        u, v = (corners[1] - corners[0]) / n, (corners[3] - corners[0]) / n
        triangles = []
        for y, x in zip(*np.where(cells < 128)):
            p = corners[0] + x * u + y * v
            triangles.extend([p, p + v, p + u, p + v, p + u + v, p + u])
        self.add("Tags", Marker.TRIANGLE_LIST, "131b24", (1, 1, 1), points=triangles)
        self.add(
            "Tags",
            Marker.TEXT_VIEW_FACING,
            "273b51",
            (0, 0, 0.14),
            pos=(tag["x"], tag["y"] - 0.26, z + 0.08),
            text=f"T{tag['id']}",
        )

    def vehicle(self, name, frame, t):
        """Show overlapping poses with distinct solid and outline glyphs."""
        color = COLORS[name]
        true = name == "truth"
        reach = 0.16 if true else 0.20
        width = 0.031 if true else 0.012
        arm = [(x * reach, y * reach, 0) for x, y in ((1, 1), (-1, -1), (1, -1), (-1, 1))]
        self.add(name, Marker.LINE_LIST, color, (width, 0, 0), points=arm, frame=frame)
        for x, y, _ in arm:
            ring = [(x + 0.076 * cos(a), y + 0.076 * sin(a), 0.013) for a in np.linspace(0, 2 * pi, 21)]
            self.polyline(name, color, width * 0.55, ring, frame)
        self.add(
            name,
            Marker.ARROW,
            color,
            (width, 2.2 * width, 0.075),
            points=[(0, 0, 0), (reach * 2.3, 0, 0)],
            frame=frame,
        )
        self.add(
            name,
            Marker.TEXT_VIEW_FACING,
            color,
            (0, 0, 0.14),
            frame=frame,
            pos=(0, 0.24 if true else -0.24, 0.54 if true else 0.37),
            text=f"TRUTH@{t:.2f}s" if true else "EKF",
        )

    def frustum(self, pose, camera, z):
        projection = Projection(pose, camera, z)
        outline, clipped = projection.footprint()
        if clipped or len(outline) < 3:
            return
        ground = [(x, y, z + 0.008) for x, y in outline]
        self.polyline("Camera", COLORS["truth"], 0.014, ground + [ground[0]])
        rays = [p for v in ground[:: len(ground) // 4] for p in (projection.center, v)]
        self.add("Camera", Marker.LINE_LIST, COLORS["truth"], (0.012, 0, 0), points=rays, alpha=0.75)


def _paths(rows, t):
    """Decimate only for display and break at invalid samples or large gaps."""
    last = previous = None
    points = []
    end = bisect_right(rows, t, key=TIME)
    for i in range(end):
        r = rows[i]
        if not r.get("valid", True) or (previous is not None and r["t"] - previous > 0.06):
            if points:
                yield points
            last, points = None, []
        previous = r["t"]
        if r.get("valid", True) and (last is None or previous - last >= 0.05 or i == end - 1):
            points.append(r["pose"][:3])
            last = previous
    if points:
        yield points


def picture(record, static, t, stamp):
    """Build markers and disjoint visual_truth_fcu and visual_ekf_fcu TF trees."""
    display = Geometry()
    transforms = []
    for name, color in COLORS.items():
        for path in _paths(record.streams.get(name, []), t):
            display.polyline("Track " + name, color, 0.016, path)
        row = record.at(name, t, 0.06)
        if name in ("truth", "ekf") and row:
            frame = f"visual_{name}_fcu"
            transforms.append(_transform(frame, row["pose"], stamp))
            display.vehicle(name, frame, t)
            if name == record.pose_stream:
                camera = record.manifest.get("image_camera", record.manifest["camera"])
                if camera is not None:
                    display.frustum(row["pose"], camera, record.manifest["scene"]["ground_z"])
    reset = Marker(action=Marker.DELETEALL)
    reset.header.frame_id = WORLD
    return MarkerArray(markers=[reset, *static.markers, *display.markers]), transforms


def run(directory, cursor, config):
    """Follow GUI cursor updates, the live recording tail, or a one-times-speed replay."""
    check_namespace()
    rclpy.init(args=[])
    node = rclpy.create_node("visual_simulation_view")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(MarkerArray, "/visual_simulation/markers", qos)
    broadcaster = TransformBroadcaster(node)
    record = Recording(directory)
    static = Geometry()
    static.scene(record.manifest["scene"], show_waypoints=record.manifest["mode"] != "flight")
    child = subprocess.Popen(["rviz2", "-d", config])
    origin = updated = time.monotonic()
    last = None
    try:
        while child.poll() is None and rclpy.ok():
            if record.manifest["status"] == "running":
                record.refresh()
            rows = record.streams.get(record.pose_stream, [])
            t = rows[-1]["t"] if rows else 0.0
            if cursor:
                try:
                    t = float(Path(cursor).read_text())
                except FileNotFoundError:
                    return 0
            elif record.manifest["status"] != "running":
                t = min(t, time.monotonic() - origin)
            if t != last or time.monotonic() - updated > 1:
                markers, poses = picture(record, static, t, node.get_clock().now().to_msg())
                if poses:
                    broadcaster.sendTransform(poses)
                publisher.publish(markers)
                last, updated = t, time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.08)
        return child.returncode or 0
    finally:
        if child.poll() is None:
            child.terminate()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(run(*sys.argv[1:]))
