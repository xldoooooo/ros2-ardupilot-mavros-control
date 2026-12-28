"""Read-only virtual inspection media boundary for the isolated SITL worker."""

import math
import multiprocessing
import queue
import signal
import subprocess
import time

from ..recording import write_json
from ..sitl.isolation import check_namespace
from .handoff import transient_jpeg

# Leave room for capture and lifecycle events even if encoding stalls for a second.
_EVENT_RESERVE = 64


class Inspection:
    """The media process has no control lease, sensor devices or generic ROS relay."""

    def __init__(self, rec, node):
        check_namespace()
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

        from guided_interfaces.msg import ControlStatus, VideoCapture, VideoControl

        from .worker import run

        self.rec = rec
        self.base = rec.path / "media"
        self.base.mkdir()
        self.node = node
        cfg = rec.manifest["experiment"]
        self.plan = cfg["inspection_rounds"]
        self.fps = cfg["gimbal_fps"]
        self.rig = cfg.get("camera_rig")
        self.retention = cfg.get("rig_retention", "full")
        self.direct = cfg.get("rig_video") == "nvenc"
        self.cameras = None
        self.capacity = self.fps
        self.credits = {}
        context = multiprocessing.get_context("spawn")
        if self.rig:
            from ..camera_rig import cameras

            self.cameras = cameras(self.rig, cfg.get("sensors", "all"))
            if self.direct:
                self.cameras = {name: dict(cam, direct_video=True) for name, cam in self.cameras.items()}
            # Keep one FIFO for lifecycle ordering, but reserve a second of slots
            # for each camera so a burst from one cannot starve the others.
            quotas = {name: math.ceil(c["fps"]) for name, c in self.cameras.items()
                      if c["outputs"]["record"] or c["outputs"]["snapshot"]}
            self.credits = {name: context.BoundedSemaphore(size) for name, size in quotas.items()}
            self.capacity = sum(quotas.values())
        self.closed = True
        self.round = 0
        self.last_control = -1
        self.events = context.Queue(maxsize=self.capacity + _EVENT_RESERVE)
        self.responses, sender = context.Pipe(duplex=False)
        backend = cfg["video"]["backend"]
        # The child keeps its WebSocket as its only network connection.
        channel = node.feed.renderer.gimbal_pipe(context) if backend == "ue" and not self.rig else None
        self.child = context.Process(
            target=run, args=(self.base, rec.manifest["scene"], self.events, sender),
            kwargs={"fps": self.fps, "backend": backend, "channel": channel, "cameras": self.cameras,
                    "rig_hash": self.rig["rig_hash"] if self.rig else None, "credits": self.credits},
        )
        self.child.start()
        sender.close()
        if channel:
            channel.close()
        try:
            self.begin()
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(VideoControl, "/video_service/control", self._control, qos)
            node.create_subscription(VideoCapture, "/video_service/capture", self._capture, 256)
            node.create_subscription(ControlStatus, "/onboard_control/status", self._status,
                                     qos_profile_sensor_data)
        except Exception:
            self.close()
            raise

    def begin(self):
        """Retain all ROS subscriptions and the local server across successive 02/03 pairs."""
        if not self.closed:
            raise RuntimeError("前轮尚未结束")
        self.started = self.rec.seconds()
        scenario = self.plan[self.round] if self.plan else "normal"
        self.round += 1
        self.root = self.base
        if self.plan:
            self.root = self.base / f"round-{self.round:02d}"
            self.root.mkdir()
        self.events.put(("begin", (self.root, scenario)), timeout=5)
        self.drive = []
        info = self._receive(30)
        if info.get("error"):
            raise RuntimeError(info["error"])
        self.route, self._endpoint = info["route"], info["endpoint"]
        self.ticket = self.start = None
        self.slot, self.dropped = -1, 0
        self.overload = self.source_drops = self.high_water = 0
        self.error = None
        self.capture_ns = 0
        self.active = self.running = self.closed = False
        if self.rig:
            from .handoff import Handoff

            self.handoff = Handoff(self.cameras, self.rig["rig_hash"], self._frame)
            self.node.feed.rig.media = self
        self.rec.event("inspection", "本轮隔离 WebSocket 已接收 02、03", endpoint=self.endpoint,
                       round=self.round, scenario=scenario)

    @property
    def endpoint(self):
        """Reconfirm both loopback socket owners before SITL motion."""
        peer = self._endpoint
        links = subprocess.check_output(["ss", "-Hntp", "state", "established"], text=True)
        required = [f"127.0.0.1:{peer[key]}" for key in ("port", "client_port")]
        related = [row for row in links.splitlines()
                   if required[0] in row.split()[2:4] or f"pid={self.child.pid}," in row]
        rows = [row.split()[2:4] for row in related if f"pid={self.child.pid}," in row]
        if (peer["pid"] != self.child.pid or peer["address"] != "127.0.0.1"
                or len(related) != 2 or required not in rows or required[::-1] not in rows):
            raise RuntimeError("未核实本轮 WebSocket 双端归属")
        return dict(peer)

    def _receive(self, seconds):
        """Report a lost child even when the pipe supplies an empty EOFError."""
        if not self.responses.poll(seconds):
            raise TimeoutError("媒体进程未返回结果")
        try:
            return self.responses.recv()
        except EOFError as exc:
            # Pipe EOF can precede the process sentinel during native teardown.
            self.child.join(timeout=1)
            code = self.child.exitcode
            status = f"pid={self.child.pid}, exitcode={code}"
            if code is not None and code < 0:
                try:
                    status += f", signal={signal.Signals(-code).name}"
                except ValueError:
                    status += f", signal={-code}"
            raise EOFError(f"媒体进程响应中断（EOF，{status}）{exc}") from exc

    def _post(self, kind, value):
        if self.closed:
            return
        try:
            self.events.put_nowait((kind, value))
        except queue.Full:
            self.error = "媒体事件队列已满"

    def bind(self, ticket):
        self._post("bind", ticket)
        self.ticket = ticket

    def result(self, result):
        if result.command in ("waypoints", "land"):
            self._post("result", result)

    def _status(self, msg):
        if (not self.closed and not self.running and msg.control_mode == msg.MODE_WAYPOINT
                and msg.active_command_sequence == self.ticket):
            self._post("running", self.ticket)
            self.running = True

    def _control(self, msg):
        if self.closed or msg.source_id != "onboard-flight" or msg.sequence <= self.last_control:
            return
        self.last_control = msg.sequence
        if msg.enabled != self.active:
            self._post("control", msg.enabled)
            self.active = msg.enabled
            self.rec.event("video_control", msg.reason, enabled=msg.enabled, sequence=msg.sequence,
                           stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)

    def _capture(self, msg):
        if self.closed:
            return
        request = {key: getattr(msg, key) for key in (
            "kind", "waypoint_index", "source_id", "mission_sequence", "photo_no", "sequence")}
        request.update(arrival_ns=time.time_ns(),
                       stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        # A slow recording journal must not let later camera callbacks overtake
        # their capture request on the media FIFO.
        self._post("capture", request)
        self.capture_ns = request["arrival_ns"]
        self.rec.event("gimbal_capture", "机载到点抓拍", **request)

    def sample(self, source, pose, stamp, receipt, drive=None):
        """Schedule one exposure per source-clock slot without waiting for the encoder."""
        if self.rig:
            return  # Rig exposures, including the down camera, are scheduled once by Feed.
        if drive is not None and not self.closed:
            self.drive.append(drive)
            if not self.active and len(self.drive) >= 6:
                self._post("advance", self.drive)
                self.drive = []
        if not self.active or self.closed:
            return
        if self.start is None:
            self.start = source
        slot = int((source - self.start) * self.fps)
        if slot <= self.slot:
            return
        self.source_drops += slot - self.slot - 1
        self.dropped += slot - self.slot - 1
        self.slot = slot
        depth = self.events.qsize()
        self.high_water = max(self.high_water, depth)
        # Reserve the first eligible exposure after a capture request even
        # when live encoding is behind. Never reuse a buffered pre-arrival frame.
        if self.capture_ns and stamp >= self.capture_ns:
            self.capture_ns = 0
        elif depth >= self.fps:
            self.dropped += 1
            self.overload += 1
            return
        self._post("frame", {"frame": slot, "source_s": source, "pose": pose, "sample_ns": stamp,
                                "drive": self.drive,
                                "arrival_ns": receipt, "t": self.rec.seconds(stamp),
                                "event_queue": depth, "posted_ns": time.time_ns()})
        self.drive = []

    def expect(self, row):
        """Freeze the recording denominator before the renderer starts."""
        self.handoff.expect(row)

    def offer(self, row, jpeg):
        """Pass the validated exposure to the media process independently of disk I/O."""
        if row.get("retention", "full") != "full":
            cam = self.cameras[row["camera_id"]]
            if row["retention"] != self.retention or not transient_jpeg(self.retention, cam):
                raise ValueError(f"不允许省略 {row['camera_id']} 原片")
        if jpeg is not None:
            row = dict(row, _jpeg=jpeg)
        self.handoff.receive(row)

    def drop(self, row, reason):
        self.handoff.receive(row, reason)

    def _frame(self, row):
        """Use this lane's reservation only. Release occurs on dequeue by the child."""
        depth = self.events.qsize()
        self.high_water = max(self.high_water, depth)
        credit = self.credits[row["camera_id"]]
        if not credit.acquire(False):
            return False
        try:
            self.events.put_nowait(("frame", dict(row, event_queue=depth, posted_ns=time.time_ns())))
            return True
        except queue.Full:
            credit.release()
            return False

    def finish(self, *, landed, error):
        """Wait for delivery after the flight outcome is known, including failed flights."""
        self.closed = True
        stats = None
        timeout = 120
        if self.rig:
            self.node.feed.rig.drain_media()
            stats = self.handoff.finish()
            self.error = self.error or self.handoff.error
            for stream in stats.values():
                self.dropped += stream["expected"] - stream["posted"]
                self.overload += stream["losses"].get("event_queue", 0)
            self.source_drops = self.dropped - self.overload
            # Full-length, multi-camera verification decodes every frame after landing.
            timeout += sum(stream["posted"] for stream in stats.values()) / self.capacity
        try:
            self.events.put(("finish", {"landed": landed, "error": error or self.error,
                                            "dropped": self.dropped, "channels": stats}), timeout=5)
            summary = self._receive(timeout)
        except (OSError, EOFError, queue.Full, TimeoutError) as exc:
            reason = "媒体事件队列已满" if isinstance(exc, queue.Full) else str(exc) or type(exc).__name__
            summary = {"terminal": None, "error": f"媒体交付结果未知 {reason}"}
        directory = str(self.root.relative_to(self.rec.path))
        if "primary_camera" in summary:
            summary["rig_retention"] = self.retention
            if self.direct:
                summary["rig_video"] = "nvenc"
            self.fps = summary["per_camera"][summary["primary_camera"]]["fps"]
            self.overload += sum(track.get("overload", 0) for track in summary["per_camera"].values())
            self.dropped = summary["dropped"]
        summary.update(directory=directory, inventory=directory + "/inventory.json",
                       protocol=directory + "/wire.jsonl", round=self.round, start_t=self.started,
                       end_t=self.rec.seconds(), source_drops=self.source_drops, overload=self.overload,
                       event_high_water=self.high_water, event_capacity=self.capacity, fps=self.fps,
                       slots=sum(s["expected"] for s in stats.values()) if stats else self.slot + 1)
        if self.node.extnav and self.node.tag:
            ext = self.node.extnav
            summary.update(session=ext.odin_session_id, revision=ext.revision,
                           service_instance=self.node.tag.service_instance_id)
        write_json(self.root / "summary.json", summary)
        detail = summary.get("error") or "媒体已交付"
        if self.dropped:
            detail += f"，录像缺 {self.dropped} 帧，保留原时间轴"
        print(f"巡检 {summary['terminal']} · {detail}", flush=True)
        self.rec.event("delivery", detail, **summary)
        return summary

    def close(self):
        try:
            self.events.put(("close", None), timeout=1)
        except queue.Full:
            pass
        self.responses.close()
        self.events.cancel_join_thread()
        self.events.close()
        self.child.join(timeout=3)
        if self.child.is_alive():
            self.child.kill()
            self.child.join()
