"""Independent FDM, FCU odometry and camera production for the isolated ROS graph."""

import heapq
import json
import queue
import socket
import struct
import threading
import time
import traceback
from concurrent.futures import ThreadPoolExecutor, wait

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from ..coordinates import from_sitl
from ..disturbances import Schedule
from ..sensors import Exposures, Odin
from . import STATION_DRIVERS
from .clock import SampleClock
from .tap import HEADER, PACKET_SIZE, burst_reader

# Every third default 1,200 Hz FDM tick corresponds to the Odin 400 Hz stream.
DECIMATION = 3
# Keep the 2 ms wakeup for pending output and orderly stop without polling
# before every already-queued datagram on the isolated Linux tap.
FDM_TIMEOUT_US = 2_000


def _stamp(msg, stamp_ns):
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)


class Feed:
    """Never wait for camera processing on the FDM or odometry path."""

    def __init__(self, node, rec):
        self.rec = rec
        self.node = node
        self.cfg = rec.manifest["experiment"]
        self.schedule = Schedule(rec)
        backend = self.cfg["video"]["backend"]
        self.gpu = backend in ("egl", "ue")
        self.ue = backend == "ue"
        self.odin = Odin(self.cfg, rec.manifest["seed"])
        self.odom = None
        self.rig = self.renderer = self.images = self.exposures = None
        self.blind = None
        self.occluded = self.camera_stopped = False
        if backend != "none":
            self._prepare_camera(backend)
        self.finished = threading.Event()
        self.stop = threading.Event()
        self.threads = []
        self.channel = self.archive = None
        self.error = None
        self.clock = SampleClock()
        # Unix time can step during a WSL session. Fit delivery on the tap's
        # independent monotonic axis so clock corrections never stall a sensor.
        self.delivery_clock = SampleClock()
        self.last = self.gimbal = self.shared = self.scan = None
        self.motor_sample = None
        self.crop = bool(rec.manifest["scene"].get("world", {}).get("crop"))
        self.drive = []
        self.drive_slot = -1
        self.lidar_drive = None
        self.block_until = 0.0
        self.delay_until = 0.0
        self.delivered = 0
        self.frames = {}
        self.frame_count = self.backpressure = self.gaps = 0

    def _prepare_camera(self, backend):
        """No image modules, renderer or ROS camera publisher are needed for odometry."""
        from ..camera import Renderer

        rec = self.rec
        if self.cfg.get("camera_rig"):
            # Only annotations use the pinhole renderer. Physical pixels come from the rig.
            self.renderer = Renderer(rec.manifest["scene"], rec.manifest["image_camera"])
        elif self.ue:
            from ..ue.sensor import Downcam

            self.renderer = Downcam(rec.manifest["scene"], rec.manifest["image_camera"],
                                    rec.path, self.cfg["inspection"], mega=self.cfg["video"].get("ue_mega"))
        elif self.gpu:
            from ..egl import Downcam

            self.renderer = Downcam(rec.manifest["scene"], rec.manifest["image_camera"])
        else:
            self.renderer = Renderer(rec.manifest["scene"], rec.manifest["image_camera"])
        if (self.cfg["fault"] in ("miss_enroute", "lost_on_stop") or rec.manifest.get("driver") in STATION_DRIVERS
                or any(item["action"] == "hide_tags" for item in self.cfg["disturbances"])):
            scene = dict(rec.manifest["scene"], tags=[])
            if scene.get("world", {}).get("layout"):
                # Hide only the physical print. Preserve the controller's entrance map.
                scene.setdefault("configured_tags", rec.manifest["scene"]["tags"])
            self.blind = Renderer(scene, rec.manifest["image_camera"])
            self.occluded = self.cfg["fault"] == "miss_enroute"
        self.images = self.node.create_publisher(
            CompressedImage, "/correction_service/image_raw/compressed", qos_profile_sensor_data
        )
        if self.cfg.get("camera_rig"):
            from .rig_feed import RigFeed

            self.rig = RigFeed(self)
        else:
            self._prepare_single(backend)

    def _prepare_single(self, backend):
        """Keep the original one-camera entry point and its queue limits intact."""
        self.exposures = Exposures(self.cfg["video"], self.rec.manifest["seed"])
        # Keep a bounded number of real exposures, retaining their timestamps and order.
        # Preserve the four-slot 30 Hz backlog in *time* at 60 Hz. A 116 ms
        # burst at 60 Hz previously dropped two exposures. Never backfill or
        # retimestamp, and leave the existing camera age check in force.
        fast = max([self.cfg["video"]["fps"], *(v for _, v in self.cfg["video"]["fps_changes"])]) > 30
        self.jobs = queue.Queue(maxsize=8 if fast else 4)
        # Keep a single owner for the EGL context or UE solver. JPEG can overlap.
        workers = 1 if self.gpu else (4 if fast else 3)
        self.pool = ThreadPoolExecutor(max_workers=workers, thread_name_prefix="downcam")
        # Context stays on its one owner. JPEG and annotations can overlap the next draw.
        self.encoding = ThreadPoolExecutor(max_workers=2, thread_name_prefix="jpeg") if self.gpu else None
        device = self.pool.submit(self.renderer.prepare).result()
        self.rec.update(downcam_pipeline={"workers": workers, "encoders": 2 if self.gpu else 0,
                                          "capacity": self.jobs.maxsize})
        if self.gpu:
            self.rec.update(**{f"{backend}_device": device})

    def prepare_shared(self):
        """Load the real shared source, recorder and ROS types once, before the first rig tick."""
        if self.cfg["shared_camera"] and self.shared is None:
            from .shared import SharedCamera

            self.shared = SharedCamera(self.rec, self.node)

    def start(self, channel):
        """Separate producers share only truth-derived exposure jobs and ROS publishers."""
        self.channel = channel
        self.prepare_shared()
        targets = [self._physics]
        if self.exposures is not None:
            from ..frames import FrameArchive

            self.archive = FrameArchive(self.rec)
            targets.append(self._camera)
        for target in targets:
            worker = threading.Thread(target=self._worker, args=(target,), daemon=True)
            self.threads.append(worker)
            worker.start()

    def _worker(self, target):
        try:
            target()
        except Exception:  # noqa: BLE001 - propagate to the mission thread for orderly shutdown.
            self.error = traceback.format_exc()
            self.stop.set()
        finally:
            if target == self._physics:
                self.finished.set()

    def _physics(self):
        """Advance from every native tick and account for delays before camera admission."""
        if self.rig:
            self.channel.setsockopt(socket.SOL_SOCKET, socket.SO_RCVTIMEO, struct.pack("@ll", 0, FDM_TIMEOUT_US))
        else:
            self.channel.settimeout(FDM_TIMEOUT_US * 1e-6)
        # 400 Hz receipts carry their own publish timestamps. One poll per
        # sample suffices on the rig path. Keep the planner's timing unchanged.
        coalesce = self.rig and not self.cfg["native_planner"]
        read_burst = burst_reader(self.channel) if coalesce else None
        # Accumulate only time spent receiving an already available packet.
        # Waiting for the next real FDM tick is not scheduling latency.
        read_ns = submit_ns = 0
        previous = -1
        last_receipt = last_mono = 0
        valid = True
        pending = []
        ground = self.rec.manifest["scene"]["ground_z"]
        while not self.stop.is_set():
            now = time.monotonic_ns()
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
                if coalesce:
                    begin = time.monotonic_ns()
                self.odom.submit(stamp, observation, exposure_pose)
                if coalesce:
                    submit_ns += time.monotonic_ns() - begin
            if not coalesce:
                self._receipts()
            try:
                if coalesce:
                    begin = time.monotonic_ns()
                    data = read_burst()
                else:
                    data = self.channel.recv(PACKET_SIZE + HEADER.size)
            except (TimeoutError, BlockingIOError):
                if coalesce:
                    self._receipts()
                continue
            receipt, monotonic_ns, seq = HEADER.unpack_from(data)
            dequeued = time.time_ns()
            if receipt < last_receipt:
                offset = (receipt - last_receipt) - (monotonic_ns - last_mono)
                detail = f"主机时间回拨 {-offset / 1e6:.2f} ms，跨段间隔请按单调时钟复核"
                self.rec.event("clock_step", detail, seq=seq, change_ns=offset, monotonic_ns=monotonic_ns)
                print(detail, flush=True)
            last_receipt, last_mono = receipt, monotonic_ns
            if coalesce:
                read_ns += max(0, time.monotonic_ns() - max(begin, monotonic_ns))
            packet = json.loads(data[HEADER.size :])
            self.gaps += max(0, seq - previous - 1)
            previous = seq
            source = packet["timestamp"]
            stamp = self.clock.observe(source, receipt)
            sample_mono_ns = self.delivery_clock.observe(source, monotonic_ns)
            if stamp is None or sample_mono_ns is None or seq % DECIMATION:
                continue
            timing = {}
            if coalesce:
                begin = time.monotonic_ns()
                self._receipts()
                timing = {
                    "tap_read_ns": read_ns,
                    "odin_submit_ns": submit_ns,
                    "odin_receipts_ns": time.monotonic_ns() - begin,
                    "fdm_cpu_ns": time.thread_time_ns(),
                }
                read_ns = submit_ns = 0
            pose, velocity, gyro = from_sitl(packet, (0.0, 0.0, ground))
            t = self.rec.seconds(stamp)
            self.rec.append(
                "truth",
                t,
                seq=seq,
                source_s=source,
                stamp_ns=stamp,
                arrival_ns=receipt,
                dequeued_ns=dequeued,
                monotonic_ns=monotonic_ns,
                sample_mono_ns=sample_mono_ns,
                clock="SITL",
                pose=pose,
                velocity=velocity,
                gyro=gyro,
                quaternion_frd=packet["quaternion"],
                speed=self.delivery_clock.speed,
                **timing,
            )
            self.last = (source, pose, receipt)
            # Plants and all rig joints integrate the same causal history, even with no crop.
            drive = None
            if (self.crop or self.rig) and int(source * 60) > self.drive_slot:
                self.drive_slot = int(source * 60)
                motors = self.motor_sample(receipt) if self.motor_sample else {}
                drive = dict(t=t, source_s=source, pose=pose, **motors)
                self.rec.append("drive", **drive)
                if self.lidar_drive is not None:
                    self.lidar_drive.append(drive)
                if self.gpu and not self.rig:
                    self.drive.append(drive)
            if self.gimbal and not self.rig:
                self.gimbal(source, pose, stamp, receipt, drive if self.gpu else None)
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
                due = sample_mono_ns + round(self.cfg["odin"]["delay_s"] * 1e9)
                heapq.heappush(pending, (due, stamp, observed, pose))
            if self.rig:
                self.rig.sample(seq, source, pose, t, stamp, self.delivery_clock.speed, gyro, drive,
                                arrival=receipt, sample_mono_ns=sample_mono_ns,
                                blind=self.occluded or "hide_tags" in self.schedule.until,
                                stopped=self.camera_stopped or "camera_stop" in self.schedule.until)
            if self.exposures is None:
                continue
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
                exposure["sample_mono_ns"] = sample_mono_ns
                blind = self.occluded or "hide_tags" in self.schedule.until
                exposure["queued"] = self.jobs.qsize()
                queued = time.monotonic_ns()
                raw = self.pool.submit(self._draw, pose, t, blind, self.drive, queued,
                                       exposure["frame"]) if self.gpu else None
                future = (self.encoding or self.pool).submit(self._render, pose, exposure, t, stamp,
                                                             self.delivery_clock.speed, source, blind, queued, raw)
                self.drive = []
                self.jobs.put_nowait(future)

    def _receipts(self, *, finish=False):
        """Release a scan pose only after the corresponding ROS publish returns."""
        for stamp, (raw, injection), pose, emitted, published, mono_ns in self.odom.receipts(finish=finish):
            self.rec.append(
                "raw", self.rec.seconds(stamp), **raw, **injection,
                stamp_ns=stamp, arrival_ns=emitted, published_ns=published, arrival_mono_ns=mono_ns,
                clock="system", valid=True,
            )
            self.delivered += 1
            if self.cfg["native_planner"]:
                # The deployed FCU-centred estimate includes the fixed Odin origin.
                estimate = list(raw["pose"])
                for axis, offset in enumerate(self.cfg["offset"]):
                    estimate[axis] += offset
                self.scan = (stamp, pose, estimate)

    def _draw(self, pose, t, blind, drive, queued_ns, number):
        """Capture the pixels or original JPEG and diagnostics of this exposure."""
        self.renderer.hide = blind
        self.renderer.factory.inputs = drive
        wait_s = (time.monotonic_ns() - queued_ns) * 1e-9
        start = time.perf_counter()
        frame = self.renderer.expose(number, pose, t) if self.ue else self.renderer._image(pose, t)
        return (frame, start, time.perf_counter()), self.renderer.gpu_times, wait_s

    def _render(self, pose, exposure, t, stamp, speed, source, blind, queued_ns, raw):
        """Process in parallel. Workers never publish or wait for the next FDM sample."""
        from ..frames import store_frame

        renderer = self.blind if blind and not self.gpu else self.renderer
        prepared = None
        wait_s = (time.monotonic_ns() - queued_ns) * 1e-9
        if self.gpu:
            prepared, timings, wait_s = raw.result()
        row, data = store_frame(self.rec, renderer, pose, exposure, t, stamp, mjpeg=True, defer_write=True,
                                prepared=prepared)
        if self.gpu:
            row.update(timings)
            if blind:
                row["annotations"] = self.blind.annotations(pose, t=t)
        row.update(speed=speed, source_s=source, occluded=blind, render_wait_s=wait_s)
        return row, data

    def _publish(self, row, data, *, gray=None):
        """Pass a rig's verified gray pixels only to the shared downcam reader."""
        start = time.perf_counter()
        subscribed = self.images.get_subscription_count() > 0
        self.frames[row["stamp_ns"]] = (row["frame"], row["t"])
        if self.shared:
            row["shared"] = True
            mono_ns = time.monotonic_ns()
            emitted = time.time_ns()
            accepted = False
            try:
                accepted = self.shared.offer(row, data, gray=gray)
            finally:
                # A reader may respond immediately. Keep the pre-registration only on success.
                if not accepted:
                    self.frames.pop(row["stamp_ns"], None)
            if not accepted:
                self.rec.append("drops", row["t"], frame=row["frame"], missed=row["missed"],
                                reason="downcam_stale")
                return False
        elif subscribed:
            msg = CompressedImage()
            msg.header.frame_id = "virtual_camera_optical"
            _stamp(msg, row["stamp_ns"])
            msg.format = "jpeg"
            msg.data = data
            mono_ns = time.monotonic_ns()
            emitted = time.time_ns()
            self.images.publish(msg)
        else:
            mono_ns = time.monotonic_ns()
            emitted = time.time_ns()
        row.update(arrival_ns=emitted, arrival_mono_ns=mono_ns, subscribed=subscribed,
                   latency_s=(mono_ns - row["sample_mono_ns"]) * 1e-9, publish_s=time.perf_counter() - start)
        if self.archive:
            self.archive.submit(row, data)
        self.frame_count += 1
        return True

    def _camera(self):
        """Deliver actual exposures in order, except for explicit transport jitter."""
        pending = []
        future = None
        while True:
            now = time.monotonic_ns()
            while pending and pending[0][0] <= now:
                _, _, row, data = heapq.heappop(pending)
                self._publish(row, data)
            if future is None and self.finished.is_set() and self.jobs.empty():
                break
            # A deliberate transport delay can expire while the next image renders.
            timeout = min(0.01, (pending[0][0] - now) * 1e-9) if pending else 0.01
            try:
                if future is None:
                    future = self.jobs.get(timeout=timeout)
                    continue
                if not future.done() and not wait([future], timeout=timeout).done:
                    continue
            except queue.Empty:
                continue
            row, data = future.result()
            future = None
            due = row["sample_mono_ns"] + round(row["delay_s"] * 1e9)
            heapq.heappush(pending, (due, row["frame"], row, data))
        for _, number, row, _ in pending:
            self.rec.append("drops", row["t"], frame=number, missed=row["missed"], reason="shutdown")

    def close(self):
        """Settle active producers and drain real Odin receipts even without any exposures."""
        self.stop.set()
        for worker in self.threads:
            worker.join()
        if self.rig:
            self.rig.close()
        elif self.exposures is not None:
            if self.gpu:
                self.encoding.shutdown()
                self.pool.submit(self.renderer.close).result()
            self.pool.shutdown()
        if self.shared:
            self.shared.close()
        if self.channel is not None:
            self.channel.close()
        if self.archive:
            self.archive.close()
        if self.odom is not None:
            self._receipts(finish=True)
        self.rec.update(fdm_gaps=self.gaps, odin_sent=self.delivered, frames_sent=self.frame_count)
