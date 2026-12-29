"""Exercise the actual latest-frame selection and isolated wire contract without a device."""
import csv
import json
import shutil
import socket
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from line_follow import recording, worker
from line_follow.config import LineSettings, load_settings
from tests.support.line_geometry import PROFILE, packet, state

START = 1_800_000_000_000_000_000  # Acquisition clock, intentionally unrelated to device uptime.


def test_camera_profile_is_independent_of_tag_table_and_general_settings(tmp_path):
    """Selecting line alone needs just the four physical camera files."""
    from correction_service.config import load_camera_profile

    root = Path(__file__).resolve().parents[2] / "config/aircraft/uav002/correction"
    for name in ("intrinsics.yaml", "extrinsics.yaml", "camera.conf", "lens.conf"):
        shutil.copyfile(root / name, tmp_path / name)
    profile = load_camera_profile(tmp_path)
    assert worker.Vision(profile).shape == (profile.camera.height, profile.camera.width)
    (tmp_path / "intrinsics.yaml").write_text("invalid: true")
    with pytest.raises(TypeError, match="camera_matrix"):
        load_camera_profile(tmp_path)


@pytest.mark.parametrize("width", [15, 25, 48])
def test_profile_width_reaches_detector_geometry_and_controller(tmp_path, width):
    """Exercise both image admission and physical verification at 1 mm per pixel."""
    (tmp_path / "line_follow.yaml").write_text(
        f"tape_width_mm: {width}\nimage_scale: 0.5\nroi_enabled: false\nprocessing_rate_hz: 12\n")
    vision = worker.Vision(PROFILE, settings=load_settings(tmp_path))
    assert vision.detector.scale == .5 and not vision.detector.use_roi
    assert vision.settings.processing_rate_hz == 12
    for i in range(2):
        stamp = START + i * 80_000_000
        data = state(stamp)
        vision.estimator.push(data)
        reply = vision.process(packet(width=width), stamp, data)
    assert reply["geometry"].get("tape_width_m", .015) == pytest.approx(width / 1000)


def test_line_settings_missing_and_invalid(tmp_path):
    assert load_settings(tmp_path) == LineSettings()
    path = tmp_path / "line_follow.yaml"
    path.write_text("tape_width_mm: 25")
    assert load_settings(tmp_path) == LineSettings(tape_width_mm=25)
    for invalid in ("tape_width_mm: 0", "tape_width_mm: .nan", "tape_width_mm: true",
                    "roi_enabled: 1", "processing_rate_hz: -1", "image_scale: 2", "width_mm: 48", "[]"):
        path.write_text(invalid)
        with pytest.raises(ValueError, match="line_follow.yaml"):
            load_settings(tmp_path)


def test_confirmation_depends_on_acquisition_gap_and_recovers():
    """L3: valid JPEGs more than 350 ms apart cannot confirm each other."""
    vision = worker.Vision(PROFILE)
    jpeg = packet()
    seed = None
    # Start, miss the deadline twice, confirm at the boundary, lose continuity, then recover.
    stamp = START
    for gap_ns, confirmed in ((0, False), (350_000_001, False), (350_000_001, False),
                              (350_000_000, True), (350_000_001, False), (80_000_000, True)):
        stamp += gap_ns
        data = state(stamp, seed=seed)
        vision.estimator.push(data)
        metrics = {}
        result = vision.process(jpeg, stamp, data, metrics=metrics)
        assert metrics["valid"] and metrics["delta_ms"] == 0
        if confirmed:
            seed = result["geometry"]
            assert seed["stamp_ns"] == stamp
        else:
            assert "geometry" not in result and result["reason"] == "等待连续观测确认"


def test_vision_sends_one_compact_packet_and_drops_on_backpressure():
    """The acquisition stamp survives UTF-8 serialization and a full socket never queues a retry."""
    vision = worker.Vision(PROFILE)
    data = state(START)
    vision.estimator.push(data)
    reply = vision.process(packet(False), START, data)
    server, client = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with server, client:
        assert worker.send(client, reply)
        assert server.recv(4096) == (
            '{"task":1,"segment":2,"generation":7,"session":"odin-a","revision":0,'
            '"stamp_ns":1800000000000000000,"reason":"未见黑线"}').encode()
        client.setblocking(False)
        client.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
        with pytest.raises(BlockingIOError):
            while True:
                client.send(b"x" * 4096)
        for i in (1, 2):
            stamp = START + i * 80_000_000
            data = state(stamp)
            vision.estimator.push(data)
            reply = vision.process(packet(), stamp, data)
        assert reply["geometry"]["stamp_ns"] == stamp
        assert not worker.send(client, reply)
        assert stamp in vision.estimator._pending and vision.estimator._history is None


def test_decoded_and_packet_inputs_match_history_and_failures():
    """Both modes get the same seed acknowledgement, timestamps, loss and recovery."""
    raw = worker.Vision(PROFILE)
    encoded = worker.Vision(PROFILE)
    history = None
    reasons = []
    for index, visible in enumerate((True, True, False, True, True)):
        stamp = START + 70_000_000 * index
        data = state(stamp, raw_ns=stamp - START + 1_000_000)
        if history:
            data["seed"] = history
        for pipeline in (raw, encoded):
            pipeline.estimator.push(data)
        jpeg = packet(visible)
        gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        expected = raw.process(gray, stamp, data)
        metrics = {}
        actual = encoded.process(jpeg, stamp, data, metrics=metrics)
        assert actual == expected and json.loads(json.dumps(actual)) == expected
        assert metrics["sync"] == "arrival_history" and metrics["delta_ms"] == 0
        reasons.append(actual["reason"])
        history = actual.get("geometry", history)
    assert reasons[0] == reasons[3] == "等待连续观测确认"
    assert reasons[2] == "未见黑线"
    assert history["stamp_ns"] == stamp
    assert "乱序" in raw.process(gray, stamp, data)["reason"]
    assert "解码失败" in raw.process(b"not jpeg", stamp + 1, data)["reason"]


def test_generation_change_during_decode_is_fenced():
    """No prediction or new-session observation can be made from the old packet."""
    vision = worker.Vision(PROFILE)
    before, after = state(START), state(START + 1, generation=9)
    vision.estimator.push(before)

    def change():
        vision.estimator.push(after)
        return after

    result = vision.process(packet(), START, before, refresh=change)
    assert "geometry" not in result and "变更" in result["reason"]
    assert result["generation"] == before["generation"]


@pytest.mark.parametrize("enabled,rate,expected", [(False, 15, 3), (True, 15, 3), (False, 10, 2)])
def test_skip_before_decode_no_unrequested_encoding_and_eof(monkeypatch, tmp_path, enabled, rate, expected):
    """120 Hz bursts, one missing image and cancellation. No wall-clock sleeps."""
    jpeg = packet()
    decoded = []
    decoder = cv2.imdecode
    mono = 1_000_000_000
    monkeypatch.setattr(worker, "time", SimpleNamespace(
        time_ns=lambda: START + mono, monotonic_ns=lambda: mono))
    monkeypatch.setattr(cv2, "imdecode", lambda *args: decoded.append(mono) or decoder(*args))
    monkeypatch.setattr(cv2, "imencode", lambda *args: pytest.fail("Unrequested encoding"))

    server, client = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with server, client:
        server.settimeout(1.)
        results = []

        class Camera:
            """One compressed buffer is replaced at each input instant."""
            received = missing = invalid = 0

            def latest(self):
                nonlocal mono
                self.received += 1
                mono += 8_333_333
                if self.received == 26:
                    server.shutdown(socket.SHUT_WR)
                else:
                    worker.send(server, state(START + mono))
                if self.received == 12:
                    return None
                return mono, 0, self.received, jpeg

        monkeypatch.setenv("HOME", str(tmp_path))
        root = tmp_path / "recordings"
        root.mkdir()
        if enabled:
            (root / "line-follow.until").write_text(str(int(time.time()) + 60))
            monkeypatch.setattr(recording.shutil, "disk_usage", lambda _: SimpleNamespace(free=10**10))
        writer = recording.requested()
        assert bool(writer) == enabled
        vision = worker.Vision(PROFILE, settings=LineSettings(processing_rate_hz=rate))
        with pytest.raises(EOFError):
            worker.run(client, Camera(), mono, vision,
                       trace=results.append, recording=writer)
        if writer:
            writer.close()
            folder, = root.glob("line-*/")
            assert (folder / "flight.mjpeg").read_bytes() == jpeg * expected
            with (folder / "frames.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            assert [int(r["stamp_ns"]) for r in rows] == [START + t for t in decoded]
            assert [int(r["offset"]) for r in rows] == [0, len(jpeg), 2 * len(jpeg)]
            assert all(r["sent"] == "1" for r in rows)
        else:
            assert not list(root.iterdir())
        assert len(decoded) == len(results) == expected
        assert results[-1]["skipped"] == results[-1]["seq"] - len(decoded) - 1  # One gap is not a skip.
        assert all(row["dropped"] == 0 for row in results)
        replies = [json.loads(server.recv(4096)) for _ in range(expected + 1)]
        assert sum("中断" in message.get("status", "") for message in replies) == 1
        assert [item["stamp_ns"] for item in replies if "stamp_ns" in item] == [START + t for t in decoded]


def test_recording_low_space_and_expiry_stop_only_the_copy(tmp_path, monkeypatch):
    monkeypatch.setattr(recording.shutil, "disk_usage", lambda _: SimpleNamespace(free=0))
    writer = recording.Recording(tmp_path, time.time() + 60)
    writer.offer(packet(), START, 1, 1, True)
    assert writer.done.wait(2.)
    writer.close()
    writer.offer(packet(), START + 1, 2, 2, True)
    assert writer.pending.empty()
    assert not next(tmp_path.glob("*/flight.mjpeg")).stat().st_size
    monkeypatch.setenv("HOME", str(tmp_path))
    (tmp_path / "recordings").mkdir()
    (tmp_path / "recordings/line-follow.until").write_text("1")
    assert recording.requested() is None
