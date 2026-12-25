"""Publish synthetic registered XYZ returns to the native CPU planner, without simulated replies."""

import time
from collections import deque

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from guided_interfaces.msg import AvoidanceResult

from ..geometry import boxes_at
from ..scanner import rays, scan


class Lidar:
    """Sample the latest delivered pose pair without blocking the odometry thread."""

    def __init__(self, node, rec):
        self.rec = rec
        world = rec.manifest["scene"]["world"]
        self.mount = world["lidar"]
        self.boxes = world["boxes"]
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
        self.objects = None
        self.folder = rec.path / "scans"
        self.folder.mkdir()
        self.sender = node.create_publisher(PointCloud2, "/simulation/scan", qos_profile_sensor_data)
        node.create_timer(1 / self.mount["hz"], self.publish)
        node.create_subscription(AvoidanceResult, "/onboard_control/avoidance_result", self.result, 10)

    def publish(self):
        sample = self.node.feed.scan
        if not sample or self.previous == sample[0]:
            return
        stamp, pose, estimate = sample
        self.previous = stamp
        t = self.rec.seconds(stamp)
        if self.motion:
            while self.drive and self.drive[0]["t"] <= t:
                self.motion.advance(self.drive.popleft())
            boxes = self.survey.boxes(t, self.motion.pack())
        else:
            boxes = boxes_at(self.boxes, t)
        names = [b["id"] for b in boxes]
        if names != self.objects:
            self.rec.event("geometry", "扫描场景更新", t=t, objects=names)
            self.objects = names
        xyz = scan(pose, estimate, self.grid, boxes, self.mount, self.rng)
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
        path = self.folder / f"{stamp}.npy"
        np.save(path, xyz, allow_pickle=False)
        self.rec.append(
            "scans",
            t,
            stamp_ns=stamp,
            arrival_ns=time.time_ns(),
            estimate=estimate,
            path=str(path.relative_to(self.rec.path)),
            count=len(xyz),
        )

    def result(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        self.rec.append(
            "plans",
            self.rec.seconds(stamp),
            stamp_ns=stamp,
            arrival_ns=time.time_ns(),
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
