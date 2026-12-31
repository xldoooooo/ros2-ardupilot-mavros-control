"""Publish synthetic registered XYZ returns to the native CPU planner, without simulated replies."""

import time
from collections import deque

import numpy as np
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from guided_interfaces.msg import AvoidanceResult

from ..geometry import MAX_SCAN_GAP_NS, CylinderDemo, boxes_at, room_walls
from ..scanner import rays, scan

# SampleClock refits over 50 ms. A tapped physics burst may lead its wall time slightly.
MAX_LEAD_NS = 50_000_000


class Lidar:
    """Sample the latest delivered pose pair without blocking the odometry thread."""

    def __init__(self, node, rec):
        self.rec = rec
        world = rec.manifest["scene"]["world"]
        self.mount = world["lidar"]
        self.boxes = world.get("boxes", [])
        self.demo = CylinderDemo(world["cylinder_demo"]) if "cylinder_demo" in world else None
        self.motion = None
        if world.get("crop") and world.get("quality") != "light":
            from ..factory import checked_asset
            from ..factory.contact import Survey
            from ..factory.rig import Motion, Rig

            rig = Rig(checked_asset(world, "hall"), world.get("origin", [0, 0, 0]))
            self.motion, self.survey = Motion(world, rig), Survey(world, rig)
            self.drive = node.feed.lidar_drive = deque()
        self.rng = np.random.default_rng([rec.manifest["seed"], 2])
        self.grid = rays(*self.mount["fov_deg"], self.mount["step_deg"])
        self.node = node
        self.previous = None
        self._scan = self._execution = self._identity = None
        self._controller = self._points = None
        self.objects = None
        self.folder = rec.path / "scans"
        (self.folder / "paths").mkdir(parents=True)
        self.sender = node.create_publisher(PointCloud2, "/simulation/scan", qos_profile_sensor_data)
        node.create_timer(1 / self.mount["hz"], self.publish)
        node.create_subscription(AvoidanceResult, "/onboard_control/avoidance_result", self.result, 10)
        node.create_subscription(Path, "/onboard_control/avoidance_path", self.execution, 1)

    @property
    def preview(self):
        """Only expose immutable metadata once the referenced array has closed."""
        row = self._scan
        return dict(row, execution=self._execution) if row else None

    @property
    def fresh(self):
        """A timer callback without new returns cannot refresh flight readiness."""
        row = self._scan
        return bool(row and row["count"] and -MAX_LEAD_NS <= time.time_ns() - row["stamp_ns"] <= MAX_SCAN_GAP_NS)

    def set_obstacle(self, enabled, *, center_xy=None):
        """Issue a local scene change only. The applied revision appears on the next fresh scan."""
        if not self.demo:
            raise ValueError("仅独立圆柱演示场景可增删障碍")
        if not self.fresh:
            raise ValueError("请等待有效扫描后再增删圆柱")
        sample = self.node.feed.scan
        after = max(time.time_ns(), sample[0]) if sample else time.time_ns()
        return self.demo.request(enabled, after, center_xy)

    def publish(self):
        """Use one strictly increasing, already-delivered truth/estimate pair per scan."""
        sample = self.node.feed.scan
        if not sample or (self.previous is not None and sample[0] <= self.previous):
            return
        stamp, pose, estimate = sample
        if not -MAX_LEAD_NS <= time.time_ns() - stamp <= MAX_SCAN_GAP_NS:
            return
        if not np.isfinite([pose, estimate]).all():
            return
        t = self.rec.seconds(stamp)
        state = {}
        if self.motion:
            while self.drive and self.drive[0]["t"] <= t:
                self.motion.advance(self.drive.popleft())
            boxes = self.survey.boxes(t, self.motion.pack())
        elif self.demo:
            state = self.demo.sample(stamp, pose)
            boxes = list(room_walls(self.demo.bounds))
            if state["cylinder"]:
                boxes.append(state["cylinder"])
        else:
            boxes = boxes_at(self.boxes, t)
        names = [b["id"] for b in boxes]
        if names != self.objects or (self._scan and state.get("revision") != self._scan.get("revision")):
            self.rec.event("geometry", "扫描场景更新", t=t, objects=names, **state)
            self.objects = names
        xyz = scan(pose, estimate, self.grid, boxes, self.mount, self.rng, room=self.demo.bounds if self.demo else None)
        msg = PointCloud2()
        msg.header.frame_id = "map"
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.height, msg.width, msg.is_dense = 1, len(xyz), True
        msg.point_step, msg.row_step = 12, xyz.nbytes
        msg.fields = [
            PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, axis in enumerate("xyz")
        ]
        msg.data = xyz.tobytes()
        self.sender.publish(msg)
        arrival = time.time_ns()
        path = self.folder / f"{stamp}.npy"
        np.save(path, xyz, allow_pickle=False)
        row = dict(t=t, stamp_ns=stamp, path=str(path.relative_to(self.rec.path)), count=len(xyz), **state)
        self.rec.append("scans", **row, arrival_ns=arrival, estimate=estimate)
        self.previous, self._scan = stamp, row

    def execution(self, msg):
        """Persist the onboard executable path, distinct from raw candidate plans."""
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        points = []
        if msg.header.frame_id == "map":
            for item in msg.poses:
                if item.header.frame_id not in ("", "map"):
                    points = []
                    break
                p = item.pose.position
                points.append((p.x, p.y, p.z))
        xyz = np.asarray(points, dtype="<f4")
        if not np.isfinite(xyz).all():
            xyz = ()
        self._path(stamp, xyz)

    def _path(self, stamp, points):
        if self._execution and (stamp < self._execution["stamp_ns"]
                                or (len(points) and stamp == self._execution["stamp_ns"])):
            return
        arrival = time.time_ns()
        filename = None
        if len(points):
            if np.array_equal(points, self._points):
                filename = self._execution["path"]
            else:
                path = self.folder / "paths" / f"{stamp}.npy"
                np.save(path, points, allow_pickle=False)
                filename = str(path.relative_to(self.rec.path))
        row = {"t": self.rec.seconds(stamp), "stamp_ns": stamp, "count": len(points), "path": filename}
        self.rec.append("executed_paths", **row, arrival_ns=arrival)
        self._execution, self._points = row, points

    def result(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        identity = msg.bridge_session, msg.planner_session, msg.coordinate_revision
        controller = msg.controller_session
        if ((self._identity is not None and identity != self._identity)
                or (controller and self._controller and controller != self._controller)):
            self._path(max(stamp, self._execution["stamp_ns"]) if self._execution else stamp, ())
        self._identity = identity
        if controller:
            self._controller = controller
        self.rec.append(
            "plans",
            self.rec.seconds(stamp),
            stamp_ns=stamp,
            arrival_ns=time.time_ns(),
            frame=msg.header.frame_id,
            controller_session=msg.controller_session,
            task_revision=msg.task_revision,
            waypoint_index=msg.waypoint_index,
            bridge_session=msg.bridge_session,
            coordinate_revision=msg.coordinate_revision,
            session=msg.planner_session,
            sequence=msg.plan_sequence,
            request=msg.request_id,
            mode=msg.mode,
            ready=msg.ready,
            status=msg.status,
            detail=msg.detail,
            segments=[
                {"duration": s.duration, "x": list(s.x), "y": list(s.y), "z": list(s.z)} for s in msg.segments
            ],
        )
