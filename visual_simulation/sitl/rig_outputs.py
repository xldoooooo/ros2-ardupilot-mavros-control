"""Optional consumers of the original rig JPEG inside the isolated flight namespace.

ROS topics expose only image pixels and the algorithm calibration. The private
MJPEG port has no controls and each viewer samples the latest published frame.
"""

import hashlib
import os
import socket
import stat
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Condition, Event, Thread

# The owning Qt viewer refreshes a per-camera empty file once a second.
PREVIEW_TTL_NS = 5_000_000_000
# A 100 ms display tick can straddle several encoder completions. Store only
# references to recent compressed exposures, never decoded pixels or recordings.
PREVIEW_SLOTS = 4
_SOCKET = ".preview.sock"


def _preview_key(frame):
    """Only an exact exposure receipt is a valid request. No filenames or commands."""
    fields = ("session_id", "rig_hash", "camera_id", "seq", "exposure_ns", "sample_ns", "sha256")
    return hashlib.sha256(repr(tuple(frame[k] for k in fields)).encode()).digest()


def preview_jpeg(root, endpoint, frame):
    """Read from this run's pinned Linux file socket, even with a long record path."""
    from ..ue.transport import MAX_JPEG

    if type(frame.get("jpeg_bytes")) is not int or not 0 < frame["jpeg_bytes"] <= MAX_JPEG:
        raise ValueError("实时预览 JPEG 字节数无效")
    fd = os.open(root / _SOCKET, os.O_PATH | os.O_NOFOLLOW)
    try:
        info = os.fstat(fd)
        if (not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.geteuid()
                or info.st_mode & 0o077 or [info.st_dev, info.st_ino] != endpoint):
            raise ValueError("实时预览端点不属于本次采集")
        with socket.socket(socket.AF_UNIX) as peer:
            peer.settimeout(.1)
            peer.connect(f"/proc/self/fd/{fd}")
            peer.sendall(_preview_key(frame))
            with peer.makefile("rb") as stream:
                data = stream.read(frame["jpeg_bytes"] + 1)
            if data and len(data) != frame["jpeg_bytes"]:
                raise ValueError("实时预览 JPEG 长度与曝光记录不符")
            return data
    finally:
        os.close(fd)


class PreviewReaders:
    """Observe demand and serve transient JPEGs on the same off-FDM poller."""

    def __init__(self, folder, names, *, transient=False):
        self.paths = {name: folder / (".preview-" + name) for name in names}
        self.active = set()
        self.socket_path = folder / _SOCKET
        self.endpoint = self.listener = None
        self.recent = dict.fromkeys(self.paths, ())
        if transient:
            try:
                self.listener = socket.socket(socket.AF_UNIX)
                fd = os.open(folder, os.O_DIRECTORY)
                try:
                    self.listener.bind(f"/proc/self/fd/{fd}/{_SOCKET}")
                finally:
                    os.close(fd)
                info = self.socket_path.lstat()
                self.endpoint = [info.st_dev, info.st_ino]
                self.socket_path.chmod(0o600)
                self.listener.listen()
                self.listener.settimeout(.1)
            except OSError as exc:
                self._unlink()
                print(f"实时预览不可用，继续录像  {exc}", flush=True)
        self.stop = Event()
        self.worker = Thread(target=self._poll, name="rig-previews", daemon=True)
        self.worker.start()

    def offer(self, frame, jpeg):
        """One writer per camera. Replace a short immutable tuple without waiting on readers."""
        name = frame["camera_id"]
        recent = self.recent
        if self.listener and name in self.active:
            recent[name] = ((frame, jpeg), *recent[name][:PREVIEW_SLOTS-1])

    def _poll(self):
        refresh = 0.
        while not self.stop.is_set():
            if time.monotonic() >= refresh:
                self.active = {name for name, path in self.paths.items() if self.requested(path)}
                for name in self.paths.keys() - self.active:
                    self.recent[name] = ()
                refresh = time.monotonic() + .25
            if not self.listener or not self.active:
                self.stop.wait(.25)
                continue
            try:
                with self.listener.accept()[0] as peer:
                    peer.settimeout(.1)
                    key = peer.recv(32)
                    data = next((jpeg for name in self.active for frame, jpeg in self.recent[name]
                                 if _preview_key(frame) == key), None)
                    if data is not None:
                        peer.sendall(data)
            except OSError:
                continue  # A busy or detached view loses this preview only.

    @staticmethod
    def requested(path):
        try:
            info = path.lstat()
        except OSError:
            return False
        return (stat.S_ISREG(info.st_mode) and not info.st_size
                and 0 <= time.time_ns() - info.st_mtime_ns < PREVIEW_TTL_NS)

    def close(self):
        self.stop.set()
        self.worker.join()
        self.active.clear()
        self.recent = {}
        self._unlink()

    def _unlink(self):
        if self.listener:
            self.listener.close()
            self.listener = None
        if self.endpoint:
            try:
                info = self.socket_path.lstat()
                if self.endpoint == [info.st_dev, info.st_ino]:
                    self.socket_path.unlink()
            except OSError as exc:
                print(f"实时预览端点清理失败  {exc}", flush=True)
            self.endpoint = None


def _topic_token(name):
    """Map IDs to distinct valid ROS path components, including hyphens and leading digits."""
    if name[0].isdigit() or "-" in name or name.startswith("id_"):
        return "id_" + name.encode("ascii").hex()
    return name


class CameraTopics:
    """Publish raw or rectified images and matching CameraInfo with one optical stamp."""

    def __init__(self, node, camera):
        from .isolation import check_namespace

        check_namespace()
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image

        self.lens = camera["algorithm"]
        token = _topic_token(camera["camera_id"])
        self.frame_id = f"virtual_{token}_optical"
        base = f"/visual_simulation/{token}"
        topic = base + ("/image_rect" if self.lens["rectified"] else "/image_raw")
        self.topics = {"image": topic, "compressed": topic + "/compressed", "camera_info": base + "/camera_info"}
        self.publishers = {
            name: node.create_publisher(kind, self.topics[name], qos_profile_sensor_data)
            for name, kind in (("image", Image), ("compressed", CompressedImage), ("camera_info", CameraInfo))
        }

    def subscribed(self):
        return any(p.get_subscription_count() for p in self.publishers.values())

    def publish(self, stamp_ns, jpeg):
        """Do not decode unless a raw Image reader is actually present."""
        import cv2
        import numpy as np
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image

        lens = self.lens
        sent = []
        for name, publisher in self.publishers.items():
            if not publisher.get_subscription_count():
                continue
            if name == "camera_info":
                msg = CameraInfo()
                msg.width, msg.height = lens["width"], lens["height"]
                msg.distortion_model = "plumb_bob"
                msg.k = [v for line in lens["K"] for v in line]
                msg.d = lens["D"]
                msg.r = np.eye(3).ravel().tolist()
                msg.p = [v for line in lens["K"] for v in (*line, 0.)]
            elif name == "compressed":
                msg = CompressedImage()
                msg.format = "jpeg"
                msg.data = jpeg
            else:
                image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                msg = Image()
                msg.height, msg.width = image.shape[:2]
                msg.encoding = "bgr8"
                msg.step = msg.width * 3
                msg.data = image.tobytes()
            msg.header.frame_id = self.frame_id
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            publisher.publish(msg)
            sent.append(name)
        return sent


class _Reader(BaseHTTPRequestHandler):
    """A stalled viewer never owns the publisher lock while writing to its socket."""

    def do_GET(self):
        stream = self.server.stream
        if self.path != stream.path:
            self.send_error(404)
            return
        self.connection.settimeout(5)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=jpeg")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        with stream.changed:
            stream.readers += 1
        previous = None
        try:
            while True:
                with stream.changed:
                    stream.changed.wait_for(lambda prev=previous: stream.finished or stream.latest != prev)
                    if stream.finished:
                        return
                    previous = stream.latest
                    sequence, stamp_ns, jpeg = previous
                self.wfile.write((f"--jpeg\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n"
                                  f"X-Sequence: {sequence}\r\nX-Stamp-Ns: {stamp_ns}\r\n\r\n").encode())
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
        except OSError:
            return  # An observer may leave at any time.
        finally:
            with stream.changed:
                stream.readers -= 1
                if not stream.readers:
                    stream.latest = None


class MjpegStream:
    """Serve one latest-only, read-only localhost stream when explicitly enabled."""

    def __init__(self, camera_id):
        from .isolation import check_namespace

        check_namespace()
        self.changed = Condition()
        self.finished = False
        self.readers = 0
        self.latest = None
        self.path = f"/{camera_id}.mjpg"
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), _Reader)
        self.server.stream = self
        self.url = f"http://127.0.0.1:{self.server.server_port}{self.path}"
        self.thread = Thread(target=self.server.serve_forever, args=(.1,), daemon=True)
        self.thread.start()

    def publish(self, row, jpeg):
        with self.changed:
            if self.readers:
                self.latest = (row["seq"], row["stamp_ns"], jpeg)
                self.changed.notify_all()

    def close(self):
        with self.changed:
            self.finished = True
            self.changed.notify_all()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
