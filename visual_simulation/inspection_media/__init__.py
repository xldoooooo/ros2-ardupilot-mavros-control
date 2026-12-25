"""Read-only virtual inspection media boundary for the isolated SITL worker."""

import multiprocessing
import queue
import subprocess
import time

from ..recording import write_json
from ..sitl.isolation import check_namespace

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
        self.closed = True
        self.round = 0
        self.last_control = -1
        context = multiprocessing.get_context("spawn")
        self.events = context.Queue(maxsize=self.fps + _EVENT_RESERVE)
        self.responses, sender = context.Pipe(duplex=False)
        backend = cfg["video"]["backend"]
        # The child keeps its WebSocket as its only network connection.
        channel = node.feed.renderer.gimbal_pipe(context) if backend == "ue" else None
        self.child = context.Process(
            target=run, args=(self.base, rec.manifest["scene"], self.events, sender),
            kwargs={"fps": self.fps, "backend": backend, "channel": channel},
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
        if not self.responses.poll(seconds):
            raise TimeoutError("媒体进程未返回结果")
        return self.responses.recv()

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
            self.rec.event("video_control", msg.reason, enabled=msg.enabled, sequence=msg.sequence,
                           stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
            self._post("control", msg.enabled)
            self.active = msg.enabled

    def _capture(self, msg):
        if self.closed:
            return
        request = {key: getattr(msg, key) for key in (
            "kind", "waypoint_index", "source_id", "mission_sequence", "photo_no", "sequence")}
        request.update(arrival_ns=time.time_ns(),
                       stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        self.rec.event("gimbal_capture", "机载到点抓拍", **request)
        self._post("capture", request)
        self.capture_ns = request["arrival_ns"]

    def sample(self, source, pose, stamp, receipt, drive=None):
        """Schedule one exposure per source-clock slot without waiting for the encoder."""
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

    def finish(self, *, landed, error):
        """Wait for delivery after the flight outcome is known, including failed flights."""
        self.closed = True
        try:
            self.events.put(("finish", {"landed": landed, "error": error or self.error,
                                            "dropped": self.dropped}), timeout=5)
            summary = self._receive(120)
        except (OSError, EOFError, queue.Full, TimeoutError) as exc:
            summary = {"terminal": None, "error": f"媒体交付结果未知 {exc}"}
        directory = str(self.root.relative_to(self.rec.path))
        summary.update(directory=directory, inventory=directory + "/inventory.json",
                       protocol=directory + "/wire.jsonl", round=self.round, start_t=self.started,
                       end_t=self.rec.seconds(), source_drops=self.source_drops, overload=self.overload,
                       event_high_water=self.high_water, event_capacity=self.fps, fps=self.fps, slots=self.slot + 1)
        if self.node.extnav and self.node.tag:
            ext = self.node.extnav
            summary.update(session=ext.odin_session_id, revision=ext.revision,
                           service_instance=self.node.tag.service_instance_id)
        write_json(self.root / "summary.json", summary)
        detail = summary.get("error") or "媒体已交付"
        if self.dropped:
            detail += f"，云台录像缺 {self.dropped} 帧，保留原时间轴"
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
