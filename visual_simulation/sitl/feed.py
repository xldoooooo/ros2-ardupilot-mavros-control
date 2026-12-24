"""Independent FDM, FCU odometry and camera production for the isolated ROS graph."""

import heapq
import json
import queue
import threading
import time
import traceback

from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from ..camera import Renderer
from ..coordinates import from_sitl, quaternion
from ..disturbances import Schedule
from ..frames import store_frame
from ..sensors import Exposures, Odin
from .clock import SampleClock
from .tap import HEADER

# Every third default 1,200 Hz FDM tick corresponds to the Odin 400 Hz stream.
DECIMATION = 3


def _stamp(msg, stamp_ns):
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)


class Feed:
    """Never wait for camera processing on the FDM or odometry path."""

    def __init__(self, node, rec):
        self.rec = rec
        self.node = node
        self.cfg = rec.manifest["experiment"]
        self.schedule = Schedule(rec)
        self.renderer = Renderer(rec.manifest["scene"], rec.manifest["image_camera"])
        self.blind = None
        self.occluded = self.camera_stopped = False
        if (self.cfg["fault"] in ("miss_enroute", "lost_on_stop") or rec.manifest.get("driver") == "v5"
                or any(item["action"] == "hide_tags" for item in self.cfg["disturbances"])):
            scene = dict(rec.manifest["scene"], tags=[])
            self.blind = Renderer(scene, rec.manifest["image_camera"])
            self.occluded = self.cfg["fault"] == "miss_enroute"
        self.odin = Odin(self.cfg, rec.manifest["seed"])
        self.exposures = Exposures(self.cfg["video"], rec.manifest["seed"])
        self.odom = node.create_publisher(Odometry, "/odin1/odometry_highfreq", qos_profile_sensor_data)
        self.images = node.create_publisher(
            CompressedImage, "/correction_service/image_raw/compressed", qos_profile_sensor_data
        )
        self.jobs = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.threads = []
        self.error = None
        self.clock = SampleClock()
        self.last = self.gimbal = self.shared = self.scan = None
        self.block_until = 0.0
        self.delay_until = 0.0
        self.delivered = 0
        self.frames = {}
        self.frame_count = self.backpressure = self.gaps = 0

    def start(self, channel):
        """Separate producers share only truth-derived exposure jobs and ROS publishers."""
        self.channel = channel
        if self.cfg["shared_camera"]:
            from .shared import SharedCamera

            self.shared = SharedCamera(self.rec, self.node)
        for target in (self._physics, self._camera):
            worker = threading.Thread(target=self._worker, args=(target,), daemon=True)
            self.threads.append(worker)
            worker.start()

    def _worker(self, target):
        try:
            target()
        except Exception:  # noqa: BLE001 - propagate to the mission thread for orderly shutdown.
            self.error = traceback.format_exc()
            self.stop.set()

    def _physics(self):
        self.channel.settimeout(0.002)
        previous = -1
        valid = True
        pending = []
        ground = self.rec.manifest["scene"]["ground_z"]
        while not self.stop.is_set():
            now = time.time_ns()
            while pending and pending[0][0] <= now:
                _, stamp, observation, exposure_pose = heapq.heappop(pending)
                if self.delay_until:
                    # A stalled latest-only channel must not flood the EKF with a
                    # quarter-second of old poses at the instant delivery resumes.
                    if self.delay_until > time.monotonic():
                        self.rec.append(
                            "raw_held",
                            self.rec.seconds(stamp),
                            stamp_ns=stamp,
                            **observation[0],
                            **observation[1],
                        )
                        continue
                    self.delay_until = 0.0
                    self.rec.event("delivery_resumed", "重新交付新 raw，积压样本已丢弃", stamp_ns=stamp)
                self._raw(stamp, *observation)
                if self.cfg["native_planner"]:
                    # The deployed FCU-centred local estimate includes the fixed Odin origin.
                    estimate = list(observation[0]["pose"])
                    for axis, offset in enumerate(self.cfg["offset"]):
                        estimate[axis] += offset
                    self.scan = (stamp, exposure_pose, estimate)
            try:
                data = self.channel.recv(4096)
            except TimeoutError:
                continue
            receipt, monotonic_ns, seq = HEADER.unpack_from(data)
            packet = json.loads(data[HEADER.size :])
            self.gaps += max(0, seq - previous - 1)
            previous = seq
            source = packet["timestamp"]
            stamp = self.clock.observe(source, receipt)
            if stamp is None or seq % DECIMATION:
                continue
            pose, velocity, gyro = from_sitl(packet, (0.0, 0.0, ground))
            t = self.rec.seconds(stamp)
            self.rec.append(
                "truth",
                t,
                seq=seq,
                source_s=source,
                stamp_ns=stamp,
                arrival_ns=receipt,
                monotonic_ns=monotonic_ns,
                clock="SITL",
                pose=pose,
                velocity=velocity,
                gyro=gyro,
                quaternion_frd=packet["quaternion"],
                speed=self.clock.speed,
            )
            self.last = (source, pose, receipt)
            if self.gimbal:
                self.gimbal(source, pose, stamp, receipt)
            self.schedule.tick(source, t, self.node.waypoint)
            observed = self.schedule.odin(self.odin.sample(source, pose, velocity, gyro))
            if self.block_until > time.monotonic():
                observed = None
            if valid != (observed is not None):
                valid = observed is not None
                self.rec.event("odin", "恢复" if valid else "中断", t=t)
                if not valid:
                    self.rec.append("raw", t, valid=False, stamp_ns=stamp, arrival_ns=receipt)
            if observed is not None:
                due = stamp + round(self.cfg["odin"]["delay_s"] * 1e9)
                heapq.heappush(pending, (due, stamp, observed, pose))
            exposure = self.exposures.due(source)
            if exposure is None:
                continue
            if self.camera_stopped or "camera_stop" in self.schedule.until:
                self.rec.append("drops", t, **exposure, reason="camera_stopped")
            elif exposure["lost"] or self.jobs.full():
                self.backpressure += int(not exposure["lost"])
                self.rec.append("drops", t, **exposure, reason="model" if exposure["lost"] else "render")
            else:
                exposure["dropped"] += self.backpressure
                blind = self.occluded or "hide_tags" in self.schedule.until
                self.jobs.put_nowait((pose, exposure, t, stamp, self.clock.speed, source, blind))

    def _raw(self, stamp, raw, injection):
        """Publish only deployable fields; injection and truth never enter the ROS input."""
        msg = Odometry()
        _stamp(msg, stamp)
        msg.header.frame_id, msg.child_frame_id = "odom", "fcu"
        position, q = msg.pose.pose.position, msg.pose.pose.orientation
        position.x, position.y, position.z = raw["pose"][:3]
        q.x, q.y, q.z, q.w = quaternion(*raw["pose"][3:])
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        v.x, v.y, v.z = raw["velocity"]
        w.x, w.y, w.z = raw["gyro"]
        emitted = time.time_ns()
        self.odom.publish(msg)
        self.rec.append(
            "raw",
            self.rec.seconds(stamp),
            **raw,
            **injection,
            stamp_ns=stamp,
            arrival_ns=emitted,
            clock="system",
            valid=True,
        )
        self.delivered += 1

    def _camera(self):
        """Schedule independent delivery, retaining the original reported capture stamp."""
        pending = []
        while not self.stop.is_set():
            now = time.time_ns()
            while pending and pending[0][0] <= now:
                _, _, row, data = heapq.heappop(pending)
                msg = CompressedImage()
                msg.header.frame_id = "virtual_camera_optical"
                _stamp(msg, row["stamp_ns"])
                msg.format = "jpeg"
                msg.data = data
                self.frames[row["stamp_ns"]] = (row["frame"], row["t"])
                emitted = time.time_ns()
                subscribed = self.images.get_subscription_count() > 0
                if self.shared:
                    self.shared.offer(row, data)
                    row["shared"] = True
                elif subscribed:
                    self.images.publish(msg)
                self.rec.append(
                    "frames",
                    **row,
                    arrival_ns=emitted,
                    subscribed=subscribed,
                    latency_s=(emitted - row["sample_ns"]) * 1e-9,
                )
                self.frame_count += 1
            try:
                pose, exposure, t, stamp, speed, source, occluded = self.jobs.get(timeout=0.005)
            except queue.Empty:
                continue
            renderer = self.blind if occluded else self.renderer
            row, data = store_frame(self.rec, renderer, pose, exposure, t, stamp, mjpeg=True)
            row.update(speed=speed, source_s=source, occluded=occluded)
            # Requested transport time is a capture-to-delivery target. If rendering
            # takes longer, retain actual latency rather than forging an earlier arrival.
            due = stamp + round(exposure["delay_s"] * 1e9)
            heapq.heappush(pending, (due, row["frame"], row, data))
        # Termination can interrupt a requested transport delay or a queued render.
        for _, number, row, _ in pending:
            self.rec.append("drops", row["t"], frame=number, missed=row["missed"], reason="shutdown")
        while not self.jobs.empty():
            _, exposure, t, *_ = self.jobs.get_nowait()
            self.rec.append("drops", t, **exposure, reason="shutdown")

    def close(self):
        self.stop.set()
        for worker in self.threads:
            worker.join()
        if self.shared:
            self.shared.close()
        self.channel.close()
        self.rec.update(fdm_gaps=self.gaps, odin_sent=self.delivered, frames_sent=self.frame_count)
