"""Loopback station acceptance peer. No ROS, flight controls or field configuration.

Use the returned environment for the station process and pass root / "startup.json"
to Qt. Explicit media and route overrides never read the operator's sample files.
"""

import json
import os
import shutil
import socket
import subprocess
import threading
import time
from contextlib import contextmanager
from ftplib import FTP
from http.client import HTTPConnection
from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
from uuid import uuid4

from websockets.exceptions import ConnectionClosed
from websockets.sync.server import serve

from ground_station_core.upstream.protocol import (
    command_topic,
    decode_object,
    publish_envelope,
    subscribe_envelope,
)
from visual_simulation.ue.StrawberrySim.Source.storage_guard import LOCAL, reserve

_HOST = "127.0.0.1"  # No configurable endpoint, even for tests of switching stations.
_FIXTURE_BYTES = 8 * 1024**2  # One short 160x120 clip, a JPEG and small configuration files.


def _samples(root):
    """Make one decodable sample of each type without reading the host's media."""
    video = root / "public/examples/videos/sample.mp4"
    picture = root / "public/examples/pictures/sample.jpg"
    video.parent.mkdir(parents=True)
    picture.parent.mkdir(parents=True)
    subprocess.run([
        "ffmpeg", "-v", "error", "-nostdin", "-f", "lavfi", "-i", "testsrc2=size=160x120:rate=10",
        "-t", "2", "-an", "-c:v", "libx264", "-g", "10", "-bf", "0", str(video),
        "-frames:v", "1", "-update", "1", str(picture),
    ], check=True, timeout=15)
    return video, picture


@contextmanager
def _ftp(root):
    """Bind a separate event loop so closing this peer cannot stop another server."""
    from pyftpdlib.authorizers import DummyAuthorizer
    from pyftpdlib.handlers import FTPHandler
    from pyftpdlib.ioloop import IOLoop
    from pyftpdlib.servers import FTPServer

    authorizer = DummyAuthorizer()
    (root / "public").mkdir()
    authorizer.add_anonymous(str(root / "public"), perm="elr")
    handler = type("ReadOnlySamples", (FTPHandler,), {"authorizer": authorizer})
    server = FTPServer((_HOST, 0), handler, ioloop=IOLoop())
    worker = threading.Thread(target=server.serve_forever, kwargs={"timeout": .05, "handle_exit": False})
    worker.start()
    try:
        yield server.socket.getsockname()[1]
    finally:
        server.close_all()
        worker.join()


@contextmanager
def _rtsp(root, path):
    """Use a private MediaMTX with a single publish path and no publisher replacement."""
    with socket.socket() as rtsp, socket.socket() as api:
        rtsp.bind((_HOST, 0))
        api.bind((_HOST, 0))
        port, api_port = rtsp.getsockname()[1], api.getsockname()[1]
    config = root / "mediamtx.json"
    config.write_text(json.dumps({
        "logLevel": "error", "rtspAddress": f"{_HOST}:{port}", "rtspTransports": ["tcp"],
        "api": True, "apiAddress": f"{_HOST}:{api_port}", "rtmp": False, "hls": False,
        "webrtc": False, "srt": False, "moq": False, "playback": False,
        "paths": {path: {"overridePublisher": False}},
    }))
    # MediaMTX supports MTX_* environment overrides, including listener addresses.
    env = {k: v for k, v in os.environ.items() if not k.startswith("MTX_")}
    with subprocess.Popen(["mediamtx", str(config)], cwd=root, env=env) as server:
        try:
            deadline = time.monotonic() + 5
            while server.poll() is None:
                try:
                    with socket.create_connection((_HOST, api_port), timeout=.2):
                        break
                except OSError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.05)
            else:
                raise RuntimeError(f"Private MediaMTX exited with {server.returncode}")
            yield port, api_port
        finally:
            server.terminate()
            try:
                server.wait(timeout=3)
            except subprocess.TimeoutExpired:
                server.kill()


class SimulationPeer:
    """A single station subscription, retained wire observations and test-only sample paths."""

    def __init__(self, root, client, ftp_port, port, api_port):
        self.root = root
        self.client = client
        self.ftp_port = ftp_port
        self.api_port = api_port
        self.rtsp_url = f"rtsp://{_HOST}:{port}/{client}/rectified"
        self.video, self.picture = _samples(root)
        self.media_config = root / "media.json"
        self.media_config.write_text(json.dumps({
            "root": str(root), "rtsp_url": self.rtsp_url, "rtsp_port": port, "mediamtx_api_port": api_port,
            "ftp_port": ftp_port, "public_host": _HOST, "api_url": f"http://{_HOST}:{api_port}",
        }))
        self.profile_dir = root / "profiles"
        self.profile_dir.mkdir()
        shutil.copy(LOCAL.parent / "inspection_media/profiles/mixed.yaml", self.profile_dir)
        self.connected = threading.Event()
        self.reports = []
        self.requests = []
        self.errors = []
        self._lock = threading.Lock()
        self._socket = None

    @property
    def env(self):
        """Override saved WS settings; the caller chooses when to connect explicitly."""
        return {
            "UPSTREAM_WS_AUTO_CONNECT": "0", "UPSTREAM_WS_URL": self.url, "UPSTREAM_CLIENT_NO": self.client,
            "UPSTREAM_CONFIG_PATH": str(self.root / "upstream.json"),
            "GROUND_MEDIA_CONFIG": str(self.media_config),
            "SIMULATION_MEDIA_CONFIG": str(self.media_config),
            "SIMULATION_ROUTE_PROFILES": str(self.profile_dir),
            "NO_PROXY": _HOST, "no_proxy": _HOST,
        }

    def _serve(self, ws):
        """A reconnect only re-subscribes, never resubmits a previous command."""
        if ws.remote_address[0] != _HOST or ws.request.path != f"/{self.client}":
            return
        try:
            ws.send(json.dumps({"type": "SYSTEM"}))
            if decode_object(ws.recv(timeout=5)) != subscribe_envelope(self.client):
                return
            ws.send(json.dumps({"type": "SUB_ACK", "topic": command_topic(self.client)}))
            with self._lock:
                self._socket = ws
                self.connected.set()
            for raw in ws:
                frame = decode_object(raw)
                data = frame["data"]
                if (frame != publish_envelope(self.client, data) or data["clientNo"] != self.client
                        or type(data.get("type")) is not int or data["type"] != 1):
                    raise ValueError(f"Unexpected station report {frame!r}")
                self.reports.append(data)
        except ConnectionClosed:
            pass
        except (KeyError, TypeError, ValueError, TimeoutError) as exc:
            # Exceptions in the receiving thread must also fail the test in its caller.
            self.errors.append(exc)
        finally:
            with self._lock:
                if self._socket is ws:
                    self._socket = None
                    self.connected.clear()

    def disconnect(self):
        """Drop only this WS connection while leaving the listener available for a retry."""
        with self._lock:
            ws, self._socket = self._socket, None
            self.connected.clear()
        if ws is not None:
            ws.close()

    def send(self, number, **fields):
        """Broadcast a fresh simulation request, allowing an explicit UUID for retry checks."""
        ws = self._socket
        if ws is None:
            raise RuntimeError("Wait for peer.connected before sending")
        data = {
            "commandNo": number, "clientNo": self.client, "type": 1, "id": str(uuid4()),
            "timestamp": time.time_ns() // 1_000_000,
        }
        if number == "02":
            # mixed.yaml inserts a pure calibration after 1 and adds calibration to 2.
            data.update(routeId="mixed", taskPoints=[
                {"index": index, "x": x, "y": 0., "z": 1.25, "forwardAngle": 0, "cameraAngle": 0, "photoNo": photo}
                for index, x, photo in [(1, -.6, "plain"), (2, .5, "photo-A"), (97, 0., "photo-B")]
            ])
        data.update(fields)
        if data["commandNo"] != "02" and data["type"] != 1:
            raise ValueError("Wrong-mode probes are limited to staging a route")
        ws.send(json.dumps({"type": "BROADCAST", "topic": command_topic(self.client), "data": data}))
        self.requests.append(data)
        return data["id"]

    def download(self, path):
        """Retrieve the reported virtual path over FTP and check its exact sample bytes."""
        if not PurePosixPath(path).is_absolute() or ".." in PurePosixPath(path).parts:
            raise ValueError(f"Invalid virtual path {path!r}")
        result = bytearray()
        with FTP(timeout=5) as ftp:
            ftp.connect(_HOST, self.ftp_port)
            ftp.login()
            ftp.retrbinary("RETR " + path, result.extend)
        if not result or result != (self.root / "public" / path.lstrip("/")).read_bytes():
            raise AssertionError(f"Sample download mismatch {path!r}")
        return bytes(result)

    def stream_ready(self):
        """Query the test server directly; no HTTP proxy or production API is involved."""
        api = HTTPConnection(_HOST, self.api_port, timeout=2)
        try:
            api.request("GET", "/v3/paths/list")
            paths = json.load(api.getresponse())["items"]
            return any(p["name"] == self.client + "/rectified" and p["ready"] for p in paths)
        finally:
            api.close()


@contextmanager
def simulation_peer():
    """Own the reservation, temporary samples, three isolated services and their shutdown."""
    client = "SITL-" + uuid4().hex
    with reserve([(LOCAL, _FIXTURE_BYTES)]):
        LOCAL.mkdir(exist_ok=True)
        with TemporaryDirectory(dir=LOCAL, prefix="station-peer-") as directory:
            root = Path(directory)
            with _rtsp(root, f"{client}/rectified") as ports, _ftp(root) as ftp_port:
                peer = SimulationPeer(root, client, ftp_port, *ports)
                server = serve(peer._serve, _HOST, 0, compression=None, close_timeout=2)
                peer.url = f"ws://{_HOST}:{server.socket.getsockname()[1]}/{peer.client}"
                worker = threading.Thread(target=server.serve_forever)
                worker.start()
                try:
                    yield peer
                finally:
                    server.shutdown()
                    peer.disconnect()
                    worker.join()
                if peer.errors:
                    raise AssertionError(f"Unexpected WebSocket data: {peer.errors!r}")
