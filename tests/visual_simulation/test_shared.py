"""Check the isolated camera boundary with the actual shared reader and synthetic frames."""

import time
from contextlib import closing
from dataclasses import replace
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from correction_service.config import load_camera_profile

from correction_service import shared_camera
from visual_simulation.camera import load_camera
from visual_simulation.experiment import load_experiment
from visual_simulation.recording import ROOT, Recorder, Recording, write_json
from visual_simulation.scene import load_scene
from visual_simulation.shared import _rechecks, shared_plan, verify
from visual_simulation.sitl import isolation
from visual_simulation.sitl.parameters import write_configs
from visual_simulation.sitl.shared import SharedCamera, virtual_profile


@pytest.fixture
def record(tmp_path, monkeypatch):
    monkeypatch.setenv("VISUAL_SIM_STACK", str(ROOT))
    camera = load_camera("standard")
    experiment = load_experiment(shared_plan(["reacquire"])["cases"][0]["experiment"])
    rec = Recorder(tmp_path, load_scene("standard"), camera, camera, experiment, 42, "sitl")
    write_configs(rec)
    yield rec
    rec.close("complete")


def test_missing_source_never_opens_a_device(record, monkeypatch):
    profile = load_camera_profile(record.path / "config/correction")
    with pytest.raises(ValueError, match="虚拟"):
        virtual_profile(replace(profile, camera=replace(profile.camera, device="/dev/invalid")))
    monkeypatch.setattr(shared_camera.subprocess, "Popen", lambda *a, **kw: pytest.fail("UVC fallback"))
    with pytest.raises(ConnectionRefusedError):
        shared_camera.Reader(virtual_profile(profile))


def test_shared_gray_preserves_packed_readonly_pixels_and_legacy_jpeg():
    """Exercise the production frame slot in memory, without opening a camera or socket."""
    camera = object.__new__(SharedCamera)
    camera.profile = SimpleNamespace(camera=SimpleNamespace(height=6, width=8))
    camera.source = shared_camera.Source(camera.profile)
    camera.received = camera.missing = camera.last = 0
    encoded = cv2.imencode(".jpg", np.arange(48, dtype=np.uint8).reshape(6, 8))[1]
    jpeg = encoded.tobytes()
    gray = cv2.imdecode(encoded, cv2.IMREAD_GRAYSCALE)
    stamp = time.time_ns()
    row = {"frame": 1, "sample_ns": stamp, "stamp_ns": stamp + 1, "sample_mono_ns": 123_456_789}
    for wrong in (gray.T, gray.astype(np.uint16)):
        with pytest.raises(ValueError, match="灰度"):
            camera.offer(row, jpeg, gray=wrong)
    assert camera.last == camera.received == 0 and camera.source.latest is None
    assert camera.offer(row, jpeg, gray=gray)
    frame = camera.source.latest[0]
    assert frame.gray is gray and not gray.flags.writeable and frame.jpeg is jpeg
    assert (frame.sequence, frame.mono_ns, frame.stamp_ns) == (1, row["mono_ns"], stamp + 1)
    assert frame.mono_ns == row["sample_mono_ns"]
    padded = np.repeat(gray, 2, axis=1)[:, ::2]
    assert camera.offer(dict(row, frame=2), jpeg, gray=padded)
    packed = camera.source.latest[0].gray
    assert packed.flags.c_contiguous and not packed.flags.writeable and np.array_equal(packed, gray)
    assert camera.offer(dict(row, frame=3), jpeg)
    assert camera.source.latest[0].gray is None


@pytest.mark.integration
def test_shared_source_preserves_sequence_and_skew_across_readers(record, monkeypatch):
    """The in-process source has no ROS client. Only synthetic data enter its private socket."""
    monkeypatch.setattr(isolation, "check_namespace", lambda: None)
    monkeypatch.setattr(SharedCamera, "_record", lambda self, node: None)
    shape = (record.manifest["camera"]["height"], record.manifest["camera"]["width"])
    data = cv2.imencode(".jpg", np.full(shape, 100, np.uint8))[1].tobytes()
    with closing(SharedCamera(record, None)) as camera, closing(
        shared_camera.Reader(camera.profile, jpeg=True, gray=False)
    ) as recorder, closing(shared_camera.Reader(camera.profile)) as detector:
        assert recorder.latest() is detector.latest() is None
        stamp = time.time_ns()
        row = {"frame": 2, "sample_ns": stamp, "stamp_ns": stamp + 350_000_000,
               "sample_mono_ns": time.monotonic_ns()}
        camera.offer(row, data)
        camera.offer(dict(row, frame=1), b"stale")
        a, b = recorder.latest(), detector.latest()
        assert a.sequence == b.sequence == 2
        assert a.mono_ns == b.mono_ns == row["mono_ns"]
        assert a.stamp_ns == b.stamp_ns == stamp + 350_000_000
        assert a.jpeg == data and a.gray is None
        assert not b.jpeg and not b.gray.flags.writeable and b.gray.shape == shape
    assert record.manifest["shared_downcam"] == {"offered": 1, "sequence_gaps": 1}


def test_shared_audit_rejects_unrelated_detection(tmp_path):
    rec = SimpleNamespace(
        path=tmp_path,
        manifest={"experiment": {"shared_recording": False}},
        streams={
            "frames": [{"frame": 1, "stamp_ns": 13, "mono_ns": 9, "shared": True}],
            "precheck": [], "line_image": [],
            "results": [{"frame": 1, "stamp_ns": 13, "quality": {"sequence": 2, "mono_ns": 9}}],
        },
    )
    with pytest.raises(ValueError, match="序号"):
        verify(rec)
    rec.streams["results"][0]["quality"]["sequence"] = 1
    assert verify(rec)["results"] == 1
    rec.streams["results"] *= 2
    with pytest.raises(ValueError, match="重复使用"):
        verify(rec)
    rec.streams["frames"].append(dict(rec.streams["frames"][0], frame=2))
    with pytest.raises(ValueError, match="时间戳重复"):
        verify(rec)


def test_audit_checks_packets_even_when_the_source_stalls(record):
    """A finalized prefix can prove frame identity while still reporting a camera fault."""
    from video_service.downcam_recorder import Video

    clip = record.path / "downcam/flight-test"
    clip.mkdir(parents=True)
    shape = SimpleNamespace(width=64, height=48, fps=15)
    data = cv2.imencode(".jpg", np.full((48, 64), 80, np.uint8))[1].tobytes()
    with closing(Video(clip, shape)) as video, (clip / "frames.csv").open("x") as rows:
        rows.write("sequence,mono_ns,stamp_ns,segment,age_ms\n")
        for seq, mono in enumerate((1_000_000, 66_100_000, 31_000_000_000), start=1):
            video.write(mono, data)
            stamp = mono + 350_000_000
            rows.write(f"{seq},{mono},{stamp},{video.segment - 1},0\n")
            path = f"frames/{seq}.jpg"
            (record.path / path).write_bytes(data)
            record.append("frames", seq, shared=True, frame=seq, stamp_ns=stamp, mono_ns=mono, path=path)
    info = {"frames": 3, "ended_at": 32, "error": "断流"}
    write_json(clip / "flight.json", info)
    reader = Recording(record.path)
    audit = verify(reader)
    assert audit["recorded"] == 3 and audit["recording_errors"] == ["断流"]
    (record.path / "frames/3.jpg").write_bytes(b"changed")
    with pytest.raises(ValueError, match="录像帧"):
        verify(reader)


def test_recheck_excludes_pre_stop_exposures_and_late_deliveries():
    stop = {"stage": "search", "waypoint": 1, "tag_id": 2, "phase": "recheck", "t": 1.}
    stream = {
        "events": [stop, dict(stop, phase="sampling", t=1.2)],
        "precheck": [
            {"tag_id": 2, "frame": 10, "visible": True, "source_t": .9, "t": 1.02},
            {"tag_id": 2, "frame": 11, "visible": False, "source_t": 1.03, "t": 1.05},
            {"tag_id": 2, "frame": 12, "visible": True, "source_t": 1.1, "t": 1.15},
            {"tag_id": 2, "frame": 13, "visible": True, "source_t": 1.18, "t": 1.22},
        ],
    }
    (row,) = _rechecks(stream)
    assert row["fresh"] == 2 and row["first_visible_frame"] == 12


@pytest.mark.integration
def test_recorder_failure_does_not_block_shared_gray(record, monkeypatch):
    """Use a synthetic landed-state report and the original keeper, writer and gray reader."""
    from mavros_msgs.msg import ExtendedState

    from video_service.downcam_recorder import Video

    def fail(*_):
        raise OSError("模拟写入失败")

    def subscribe(message, topic, callback, qos):
        assert message is ExtendedState and topic == "/mavros/extended_state"
        callback(ExtendedState(landed_state=ExtendedState.LANDED_STATE_IN_AIR))

    monkeypatch.setattr(isolation, "check_namespace", lambda: None)
    monkeypatch.setattr(Video, "write", fail)
    shape = (record.manifest["camera"]["height"], record.manifest["camera"]["width"])
    data = cv2.imencode(".jpg", np.full(shape, 80, np.uint8))[1].tobytes()
    with closing(SharedCamera(record, SimpleNamespace(create_subscription=subscribe))) as camera, closing(
        shared_camera.Reader(camera.profile)
    ) as detector:
        assert camera.recorder and detector.latest() is None
        deadline = time.monotonic() + 5
        seq = 0
        while time.monotonic() < deadline:
            seq += 1
            stamp = time.time_ns()
            camera.offer({"frame": seq, "sample_ns": stamp, "stamp_ns": stamp,
                          "sample_mono_ns": time.monotonic_ns()}, data)
            status = camera.recorder.status()
            if status["camera_held"] and "模拟写入失败" in status["error"]:
                break
            time.sleep(.02)
        else:
            pytest.fail(f"录像故障或保活未生效 {status}")
        sample = detector.latest()
        assert sample.sequence == seq and sample.gray[0, 0] == 80
    assert len(record.manifest["shared_sources"]) == 4
