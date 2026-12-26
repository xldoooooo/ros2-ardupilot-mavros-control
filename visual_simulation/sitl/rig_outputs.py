"""Optional consumers of the original rig JPEG inside the isolated flight namespace.

ROS topics expose only image pixels and the algorithm calibration. The private
MJPEG port has no controls and each viewer samples the latest published frame.
"""

import stat
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Condition, Event, Thread

# The owning Qt viewer refreshes a per-camera empty file once a second.
PREVIEW_TTL_NS = 5_000_000_000


class PreviewReaders:
    """Observe local demand outside the FDM thread. Never read commands or follow links."""

    def __init__(self, folder, names):
        self.paths = {name: folder / (".preview-" + name) for name in names}
        self.active = set()
        self.stop = Event()
        self.worker = Thread(target=self._poll, name="rig-previews", daemon=True)
        self.worker.start()

    def _poll(self):
        while not self.stop.is_set():
            self.active = {name for name, path in self.paths.items() if self.requested(path)}
            self.stop.wait(.25)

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
