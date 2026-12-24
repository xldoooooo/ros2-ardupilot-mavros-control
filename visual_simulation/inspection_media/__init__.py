"""Read-only virtual inspection media boundary for the isolated SITL worker."""

import multiprocessing
import queue
import subprocess
import time

from ..recording import write_json
from ..sitl.isolation import check_namespace
from .gimbal import FPS

# Leave room for capture and lifecycle events even if encoding stalls for a second.
_FRAME_BACKLOG = FPS
_EVENT_RESERVE = 64


class Inspection:
    """The media process has no control lease, sensor devices or generic ROS relay."""

    def __init__(self, rec, node):
        check_namespace()
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

        from guided_interfaces.msg import ControlStatus, VideoCapture, VideoControl

        from .worker import run

        self.rec = rec
        self.root = rec.path / "media"
        self.root.mkdir()
        self.ticket = self.start = None
        self.slot, self.dropped = -1, 0
        self.active = self.running = self.closed = False
        self.error = None
        self.capture_ns = 0
        context = multiprocessing.get_context("spawn")
        self.events = context.Queue(maxsize=_FRAME_BACKLOG + _EVENT_RESERVE)
        self.responses, sender = context.Pipe(duplex=False)
        self.child = context.Process(target=run, args=(self.root, rec.manifest["scene"], self.events, sender))
        self.child.start()
        sender.close()
        try:
            info = self._receive(30)
            if info.get("error"):
                raise RuntimeError(info["error"])
            self.route, self._endpoint = info["route"], info["endpoint"]
            rec.event("inspection", "本轮隔离 WebSocket 已接收 02、03", endpoint=self.endpoint)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(VideoControl, "/video_service/control", self._control, qos)
            node.create_subscription(VideoCapture, "/video_service/capture", self._capture, 256)
            node.create_subscription(ControlStatus, "/onboard_control/status", self._status,
                                     qos_profile_sensor_data)
        except Exception:
            self._close()
            raise

    @property
    def endpoint(self):
        """Reconfirm both loopback socket owners before SITL motion."""
        peer = self._endpoint
        links = subprocess.check_output(["ss", "-Hntp", "state", "established"], text=True)
        required = [f"127.0.0.1:{peer[key]}" for key in ("port", "client_port")]
        rows = [row.split()[2:4] for row in links.splitlines() if f"pid={self.child.pid}," in row]
        if (peer["pid"] != self.child.pid or peer["address"] != "127.0.0.1"
                or required not in rows or required[::-1] not in rows):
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
        if (not self.running and msg.control_mode == msg.MODE_WAYPOINT
                and msg.active_command_sequence == self.ticket):
            self._post("running", self.ticket)
            self.running = True

    def _control(self, msg):
        if msg.source_id == "onboard-flight" and msg.enabled != self.active:
            self.rec.event("video_control", msg.reason, enabled=msg.enabled, sequence=msg.sequence,
                           stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
            self._post("control", msg.enabled)
            self.active = msg.enabled

    def _capture(self, msg):
        request = {key: getattr(msg, key) for key in (
            "kind", "waypoint_index", "source_id", "mission_sequence", "photo_no", "sequence")}
        request.update(arrival_ns=time.time_ns(),
                       stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        self.rec.event("gimbal_capture", "机载到点抓拍", **request)
        self._post("capture", request)
        self.capture_ns = request["arrival_ns"]

    def sample(self, source, pose, stamp, receipt):
        """Schedule one exposure per source-clock slot without waiting for the encoder."""
        if not self.active or self.closed:
            return
        if self.start is None:
            self.start = source
        slot = int((source - self.start) * FPS)
        if slot <= self.slot:
            return
        self.dropped += slot - self.slot - 1
        self.slot = slot
        # Reserve the first eligible exposure after a capture request even
        # when live encoding is behind. Never reuse a buffered pre-arrival frame.
        if self.capture_ns and stamp >= self.capture_ns:
            self.capture_ns = 0
        elif self.events.qsize() >= _FRAME_BACKLOG:
            self.dropped += 1
            return
        self._post("frame", {"frame": slot, "source_s": source, "pose": pose, "sample_ns": stamp,
                                "arrival_ns": receipt, "t": self.rec.seconds(stamp)})

    def finish(self, *, landed, error):
        """Wait for delivery after the flight outcome is known, including failed flights."""
        self.closed = True
        try:
            self.events.put(("finish", {"landed": landed, "error": error or self.error,
                                            "dropped": self.dropped}), timeout=5)
            summary = self._receive(120)
        except (OSError, EOFError, queue.Full, TimeoutError) as exc:
            summary = {"terminal": None, "error": f"媒体交付结果未知 {exc}"}
        finally:
            self._close()
        write_json(self.root / "summary.json", summary)
        detail = summary.get("error") or "媒体已交付"
        if self.dropped:
            detail += f"，云台录像缺 {self.dropped} 帧，保留原时间轴"
        print(f"巡检 {summary['terminal']} · {detail}", flush=True)
        self.rec.event("delivery", detail, **summary)
        return summary

    def _close(self):
        self.responses.close()
        self.events.cancel_join_thread()
        self.events.close()
        self.child.join(timeout=3)
        if self.child.is_alive():
            self.child.kill()
            self.child.join()
