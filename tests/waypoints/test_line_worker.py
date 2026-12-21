"""Exercise the actual latest-frame selection and isolated wire contract without a device."""
import csv
import json
import time
import shutil
import socket
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from line_follow import recording, worker
from tests.waypoints.test_line_geometry import MOUNT, SHAPE, K, state

PROFILE = SimpleNamespace(intrinsics=SimpleNamespace(
    width=SHAPE[1], height=SHAPE[0], camera_matrix=K, distortion=np.zeros(5)), t_fcu_camera=MOUNT)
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


def packet(line=True):
    """A real JPEG so both adapters consume exactly the same decompressed pixels."""
    image = np.full(SHAPE, 210, np.uint8)
    if line:
        image[60:940, 323:338] = 25
    return cv2.imencode(".jpg", image)[1].tobytes()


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


@pytest.mark.parametrize("enabled", [False, True])
def test_skip_before_decode_no_unrequested_encoding_and_eof(monkeypatch, tmp_path, enabled):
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
        with pytest.raises(EOFError):
            worker.run(client, Camera(), mono, worker.Vision(PROFILE),
                       trace=results.append, recording=writer)
        if writer:
            writer.close()
            folder, = root.glob("line-*/")
            assert (folder / "flight.mjpeg").read_bytes() == jpeg * 3
            with (folder / "frames.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            assert [int(r["stamp_ns"]) for r in rows] == [START + t for t in decoded]
            assert [int(r["offset"]) for r in rows] == [0, len(jpeg), 2 * len(jpeg)]
            assert all(r["sent"] == "1" for r in rows)
        else:
            assert not list(root.iterdir())
        assert len(decoded) == len(results) == 3
        assert results[-1]["skipped"] == results[-1]["seq"] - len(decoded) - 1  # One gap is not a skip.
        assert all(row["dropped"] == 0 for row in results)
        replies = [json.loads(server.recv(4096)) for _ in range(4)]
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
