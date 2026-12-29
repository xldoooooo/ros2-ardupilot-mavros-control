"""Exercise genuine local socket clients with synthetic MJPEG, never a camera device."""
from contextlib import closing, contextmanager, ExitStack
from dataclasses import replace
from pathlib import Path
import os
import shutil
import socket
from threading import Thread
import time
from types import SimpleNamespace
import uuid

import cv2
import numpy as np
import pytest

from correction_service import shared_camera as camera
from correction_service.config import load_camera_profile, load_config
from correction_service.detector import AprilTagDetector
from line_follow.worker import Vision
from tests.support.line_geometry import state


@pytest.fixture
def profile(tmp_path):
    """A unique nonexistent device also prevents opening hardware on a failed test."""
    root = Path(__file__).resolve().parents[2]
    config = load_config(root / "config/aircraft/uav002/correction")
    return replace(config, config_dir=tmp_path,
                   camera=replace(config.camera, device=f"/dev/test-{uuid.uuid4().hex}"))


def packet(tag=1):
    """A real 36h11 code, a dark tape and coherent camera-scale geometry."""
    image = np.full((1200, 1920), 210, np.uint8)
    image[:, 925:964] = 20
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    image[480:720, 1150:1390] = draw(dictionary, tag, 240)
    return cv2.imencode(".jpg", image)[1].tobytes()


@contextmanager
def stream(profile):
    """Run the production accept, lease, selection and teardown code on the test socket."""
    source = camera.Source(profile)
    source.capture = lambda: source.done.wait()
    with socket.socket(socket.AF_UNIX) as listener:
        listener.bind(camera._address(profile))
        listener.listen()
        thread = Thread(target=camera.serve, args=(listener, source), daemon=True)
        thread.start()
        try:
            yield source
        finally:
            thread.join(timeout=4.)
            assert source.done.is_set() and not thread.is_alive()


def offer(source, index, jpeg):
    """Use the same stamp for every client and no artificial transport delay."""
    frame = camera.Frame(index, time.monotonic_ns(), time.time_ns(), jpeg)
    source.offer(frame, (index + 1, 0, 0))
    return frame


@pytest.mark.integration
def test_latest_only_shared_gray_consumers_and_recording(profile, monkeypatch):
    """Share decode, preserve bytes and keep other readers alive after recorder exit."""
    jpeg = packet()
    decode = cv2.imdecode
    decoded = []

    def count(*args):
        decoded.append(True)
        return decode(*args)

    monkeypatch.setattr(cv2, "imdecode", count)
    with stream(profile) as source, closing(camera.Reader(profile, jpeg=True)) as line, closing(
        camera.Reader(profile)
    ) as slow:
        with closing(camera.Reader(profile, jpeg=True, gray=False)) as video:
            assert line.latest() is None and slow.latest() is None and video.latest() is None
            first = offer(source, 0, jpeg)
            saved = video.latest()
            assert saved.jpeg == jpeg and saved.gray is None and not decoded
            left, right = line.latest(), slow.latest()
            assert left.stamp_ns == right.stamp_ns == saved.stamp_ns == first.stamp_ns
            assert left.mono_ns == right.mono_ns == saved.mono_ns == first.mono_ns
            assert left.jpeg == jpeg and not right.jpeg
            assert np.array_equal(left.gray, right.gray)
            assert not left.gray.flags.writeable and not right.gray.flags.writeable
            assert len(decoded) == 1
        for index in range(1, 6):
            offer(source, index, jpeg)
            assert line.latest().sequence == index
        assert slow.latest().sequence == 5 and len(decoded) == 6
        assert slow.latest() is None
        assert not source.done.is_set()


@pytest.mark.integration
def test_flight_lease_survives_line_and_tag_handoffs(profile, monkeypatch):
    """A flight holds the source without decoding or copying pixels between consumers."""
    from line_follow.camera import Camera

    monkeypatch.setattr(camera, "IDLE_S", .1)
    jpeg = packet()
    with stream(profile) as source, closing(camera.Reader(profile, gray=False, jpeg=False)) as lease:
        assert lease.latest() is None
        first = offer(source, 1, jpeg)
        header = lease.latest()
        assert header.sequence == 1 and not header.jpeg and header.gray is None and first.gray is None
        with closing(Camera(profile, 15)) as line:
            assert line.latest() is None
            offer(source, 2, jpeg)
            assert line.latest().gray is not None
        assert not source.done.wait(.3)
        with closing(camera.Reader(profile, hz=10)) as tag:
            assert tag.latest() is None
            offer(source, 3, jpeg)
            assert tag.latest().sequence == 3
        assert lease.latest().sequence == 3


@pytest.fixture
def rejected_handshake():
    """Use a private listener and incompatible simulated profiles, without a capture worker."""
    profile = load_camera_profile(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    # Non-device names cannot start the UVC worker, even on unintended reconnect.
    profile = replace(profile, camera=replace(profile.camera, device=f"synthetic-{uuid.uuid4().hex}"))
    wrong = replace(profile, lens_controls={"gain": 127})
    source = camera.Source(profile)
    with socket.socket(socket.AF_UNIX) as listener:
        listener.bind(camera._address(profile))
        listener.listen()
        with closing(camera.Reader(wrong)) as reader, listener.accept()[0] as peer:
            yield source, reader, peer


@pytest.mark.integration
@pytest.mark.parametrize("reject_first", [False, True], ids=["query-first", "rejection-first"])
def test_calibration_diagnostic_survives_peer_close(rejected_handshake, monkeypatch, reject_first):
    """A queued calibration rejection must reach the reader whichever side runs first."""
    source, reader, peer = rejected_handshake

    def reject():
        """Run the real rejection and verify its bytes without consuming them."""
        source.serve(peer)
        assert "标定".encode() in reader.sock.recv(1024, socket.MSG_PEEK)

    if reject_first:
        reject()
    else:
        # At the first reply read, the actual query has already been sent.
        read = camera._read

        def read_after_query(sock, size):
            if sock is reader.sock and peer.fileno() != -1:
                reject()
            return read(sock, size)

        monkeypatch.setattr(camera, "_read", read_after_query)
    with pytest.raises(RuntimeError, match="标定"):
        reader.latest()


@pytest.mark.integration
@pytest.mark.parametrize("reply", [
    pytest.param(b"", id="no-reply"),
    pytest.param(b"\x00", id="partial-header"),
    pytest.param(camera._REPLY.pack(0, 0, 0, 0, 0, 1, 2, 3, 4) + b"err", id="partial-error"),
    pytest.param(camera._REPLY.pack(0, 0, 0, 0, 0, 1, 2, 3, 1) + b"\xff", id="bad-utf8"),
    pytest.param(camera._REPLY.pack(1, 2, 3, 1, 0, 4, 5, 6, 0) + b"x", id="stale-frame"),
    pytest.param(camera._REPLY.pack(1, 2, 3, 1, 0, 4, 5, 6, 1) + b"x", id="mixed-frame-error"),
])
def test_failed_query_requires_a_complete_diagnostic(rejected_handshake, monkeypatch, reply):
    """An open write end must never make a failed query wait for a reply or return pixels."""
    _, reader, peer = rejected_handshake
    peer.sendall(reply)
    peer.shutdown(socket.SHUT_RD)
    timeout = reader.sock.gettimeout()
    read = camera._read

    def nonblocking_read(sock, size):
        assert not sock.getblocking()
        return read(sock, size)

    monkeypatch.setattr(camera, "_read", nonblocking_read)
    with pytest.raises(BrokenPipeError):
        reader.latest()
    assert reader.sock.gettimeout() == timeout


@pytest.mark.integration
def test_bad_calibration_outage_and_new_stream(profile):
    """An incompatible reader fails alone. Restart never returns a frame of the old stream."""
    jpeg = packet()
    wrong = replace(profile, lens_controls={"gain": 127})
    with stream(profile) as source, closing(camera.Reader(profile)) as reader:
        with closing(camera.Reader(wrong)) as mismatch:
            with pytest.raises(RuntimeError, match="标定"):
                mismatch.latest()
        assert reader.latest() is None
        old = offer(source, 20, jpeg)
        assert reader.latest().sequence == 20
        with source.condition:
            source.error = "synthetic disconnect"
            source.condition.notify_all()
        with pytest.raises(RuntimeError, match="disconnect"):
            reader.latest()
    with stream(profile) as source, closing(camera.Reader(profile)) as reader:
        assert reader.latest() is None
        offer(source, 0, jpeg)
        fresh = reader.latest()
        assert fresh.sequence == 0 and fresh.stamp_ns > old.stamp_ns


def test_original_and_shared_pixels_have_identical_line_tag_and_pose(profile):
    """The selected native JPEG and shared mono8 paths produce the same estimates."""
    old_line, new_line = Vision(profile), Vision(profile)
    old_tag = AprilTagDetector(profile.intrinsics, profile.detection)
    new_tag = AprilTagDetector(profile.intrinsics, profile.detection)
    selected = {1: profile.tags[1]}
    fixes = proposals = 0
    for index, marker in enumerate((1, 1, 0, 1, 1)):
        jpeg = packet(marker)
        gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        gray.setflags(write=False)
        stamp = 10**9 + index * 100_000_000
        data = state(stamp, raw=[0., 0., .91], ground_z=0., origin=[0., 0., 0.])
        for tracker in (old_line, new_line):
            tracker.estimator.push(data)
        result = old_line.process(jpeg, stamp, data)
        assert result == new_line.process(gray, stamp, data)
        proposals += "geometry" in result
        old, new = old_tag.detect_compressed(jpeg, selected), new_tag.detect(gray, selected)
        assert old.marker_ids == new.marker_ids == (marker,)
        assert old.search_rect == new.search_rect and old.roi_used == new.roi_used
        for a, b in zip(old.detections, new.detections, strict=True):
            fixes += 1
            assert np.array_equal(a.corners, b.corners)
            assert np.array_equal(a.camera_from_tag_standard, b.camera_from_tag_standard)
            assert a.reprojection_error_px == b.reprojection_error_px
    assert fixes == 4 and proposals > 0


@pytest.mark.parametrize("marker,x,expected", [(1, 81, True), (0, 81, False), (1, 15, False)])
def test_watch_requires_requested_id_and_margin(profile, marker, x, expected):
    """A fully decoded edge marker is unsuitable during drift or braking."""
    import _correction_native as native
    from correction_service.tag_watch import WATCH_SCALE, visible

    gray = cv2.imdecode(np.frombuffer(packet(marker), np.uint8), cv2.IMREAD_GRAYSCALE)
    gray = np.roll(gray, x - 1150, axis=1)
    detector = native.Detector(WATCH_SCALE, False)
    assert detector.detect(gray, {1})[0] == [marker]
    assert visible(detector, gray, 1) == expected

@pytest.mark.integration
def test_first_client_starts_same_package_outside_checkout(profile, monkeypatch, tmp_path):
    """Spawn only against a nonexistent device. A stale overlay must not win import."""
    source = Path(__file__).resolve().parents[2] / "config/aircraft/uav002/correction"
    for name in ("intrinsics.yaml", "extrinsics.yaml", "lens.conf", "camera.conf"):
        shutil.copyfile(source / name, tmp_path / name)
    camera_file = tmp_path / "camera.conf"
    device = next(line for line in camera_file.read_text().splitlines() if line.startswith("device ="))
    camera_file.write_text(camera_file.read_text().replace(device, "device = " + profile.camera.device))
    stale = tmp_path / "correction_service"
    stale.mkdir()
    (stale / "__init__.py").write_text("raise RuntimeError('stale installed camera package')")
    (tmp_path / "_correction_native.py").write_text("raise RuntimeError('stale native extension')")
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("PYTHONPATH", str(tmp_path) + os.pathsep + os.environ["PYTHONPATH"])
    with closing(camera.Reader(profile)) as reader:
        with pytest.raises(RuntimeError, match="open UVC device"):
            reader.latest()


@pytest.mark.integration
@pytest.mark.parametrize("order", [("tag", "line", "video"), ("line", "video", "tag"), ("video", "tag", "line")])
def test_first_reader_does_not_own_other_readers(profile, order, monkeypatch):
    """Each consumer can bind first. Its exit must leave one source for the other readers."""
    source = camera.Source(profile)
    source.capture = source.done.wait
    workers = []

    def launch(_args, *, pass_fds, **kwargs):
        """Take over only the listener descriptor and replace physical capture with test frames."""
        listener = socket.socket(fileno=os.dup(pass_fds[0]))

        def run():
            """Run the production server on the single bound device address."""
            with listener:
                camera.serve(listener, source)

        thread = Thread(target=run, daemon=True)
        workers.append(thread)
        thread.start()
        return SimpleNamespace(wait=thread.join)

    monkeypatch.setattr(camera, "subprocess", SimpleNamespace(Popen=launch, DEVNULL=camera.subprocess.DEVNULL))
    monkeypatch.setattr(camera, "IDLE_S", .2)
    jpeg = packet()
    options = {"tag": {"hz": 10}, "line": {"hz": 15}, "video": {"gray": False, "jpeg": True}}
    with ExitStack() as stack:
        readers = [stack.enter_context(closing(camera.Reader(profile, **options[key]))) for key in order]
        assert len(workers) == 1
        assert all(reader.latest() is None for reader in readers)
        offer(source, 1, jpeg)
        assert [reader.latest().sequence for reader in readers] == [1, 1, 1]
        readers[0].close()
        assert not source.done.wait(.3)
        offer(source, 2, jpeg)
        assert [reader.latest().sequence for reader in readers[1:]] == [2, 2]
    workers[0].join(timeout=2)
    assert source.done.is_set() and not workers[0].is_alive()


@pytest.mark.integration
def test_line_rejoins_after_capture_owner_socket_disappears(profile, monkeypatch):
    """A connection lost with another unit is recoverable within the same line session."""
    from line_follow.camera import Camera

    monkeypatch.setattr(camera, "IDLE_S", .1)
    peers = []
    serve = camera.Source.serve

    def track(self, sock):
        peers.append(sock)
        serve(self, sock)

    monkeypatch.setattr(camera.Source, "serve", track)
    jpeg = packet()
    with closing(Camera(profile, 15)) as line:
        with stream(profile) as source:
            assert line.latest() is None
            offer(source, 5, jpeg)
            assert line.latest().sequence == 5
            peers[-1].shutdown(socket.SHUT_RDWR)
            assert line.latest() is None and line.error and line.reader is None
        with stream(profile) as source:
            line.retry_after = 0.
            assert line.latest() is None
            offer(source, 0, jpeg)
            assert line.latest().sequence == 0 and not line.error


def test_recorder_rejoins_and_preserves_original_packets(profile, monkeypatch, tmp_path):
    """A killed socket can leave a gap but must not splice in stale frames."""
    from threading import Event
    import av
    from scripts.diagnostics import record_downcam

    stop = Event()
    jpeg = packet()
    base = time.time_ns()
    samples = iter([camera.Frame(1, 0, base, jpeg), None, camera.Frame(0, 0, base + 2_000_000_000, jpeg)])
    released = []

    class Capture:
        def __init__(self, config, **options):
            assert options == {"gray": False, "jpeg": True}

        def latest(self):
            item = next(samples)
            if item is None:
                raise ConnectionResetError
            if item.sequence == 0:
                stop.set()
            return item

        def close(self):
            released.append(self)

    monkeypatch.setattr(camera, "Reader", Capture)
    monkeypatch.setattr(record_downcam, "RESERVE", 0)
    assert record_downcam.record(tmp_path, profile, 10, stop) == 0
    assert len(released) == 2
    with av.open(str(tmp_path / "down_00000.mkv")) as movie:
        packets = list(p for p in movie.demux(video=0) if p.size)
        assert [bytes(p) for p in packets] == [jpeg, jpeg]
        assert [float(p.pts * p.time_base) for p in packets] == [0., 2.]
