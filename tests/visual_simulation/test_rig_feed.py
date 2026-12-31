"""Exercise isolated camera scheduling and consumers using synthetic pixels, without a GPU or FCU."""

import hashlib
import json
import multiprocessing
import os
import queue
import socket
import sys
import threading
import time
from collections import defaultdict
from concurrent.futures import Future
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from visual_simulation.__main__ import _expand, _resolve
from visual_simulation.camera import Renderer, load_camera, scene_camera
from visual_simulation.camera_rig import editable_rig, load_rig
from visual_simulation.capacity import capture_line, capture_summary
from visual_simulation.experiment import load_experiment, navigation_lenses
from visual_simulation.recording import Recorder, Recording, write_json
from visual_simulation.replay import check_recording
from visual_simulation.scene import load_scene
from visual_simulation.sitl.feed import Feed
from visual_simulation.sitl.odometry import MAX_PENDING, MEASUREMENT, RECEIPT, Publisher
from visual_simulation.sitl.rig_feed import RigFeed, _AnnotationWorker, _Channel
from visual_simulation.sitl.rig_outputs import (
    PREVIEW_SLOTS,
    CameraTopics,
    MjpegStream,
    PreviewReaders,
    preview_jpeg,
)
from visual_simulation.sitl.tap import HEADER, PACKET_SIZE, burst_reader, burst_sender


def _rig(name="04"):
    rig = editable_rig(name)
    for c in rig["instances"]:
        c["output_size"] = [160, 96]
    return rig


def _config(rig, backend="egl", **kwargs):
    return load_experiment({"camera_rig": rig, "video": {"backend": backend}, "inspection": True,
                            "correction": "multi", **kwargs})


def test_ue_inspection_changes_only_navigation_exposure_in_rig():
    standard = editable_rig("04")
    assert load_experiment("inspection04")["camera_rig"] == load_rig(standard)
    down, = [lens for lens in standard["instances"] if lens["role"] == "navigation"]
    down["exposure_us"] = 2564.884
    ue = load_experiment("inspection04-ue")
    assert ue["camera_rig"] == load_rig("04-ue") == load_rig(standard)
    assert ue["video"]["backend"] == "ue" and ue["video"]["ue_mega"] == 2


@pytest.mark.skipif(sys.platform != "linux", reason="UE direct video requires Linux")
def test_ue_video_preset_preserves_optics_and_matches_c4_camera_rates():
    expected = editable_rig("04-ue")
    for lens in expected["instances"]:
        down = lens["role"] == "navigation"
        lens["fps"] = 60 if down else 30
        lens["outputs"]["bitrate_bps"] = 6_000_000 if down else 3_000_000
    cfg = load_experiment("inspection04-ue-nvenc")
    assert cfg["rig_video"] == "nvenc" and cfg["rig_retention"] == "checkpoints"
    assert cfg["camera_rig"] == load_rig(expected)
    assert cfg["video"]["backend"] == "ue" and cfg["video"]["ue_wpo_cm"] == 220


def test_snapshot_and_relative_batch_inputs(tmp_path):
    rig = _rig()
    down = rig["instances"][0]
    k = np.array(rig["profiles"][0]["K"])
    k[0, 0] *= 1.1
    down.update(algorithm={"K": k.tolist()}, fps=60)
    write_json(tmp_path / "rig.json", rig)
    spec = {"camera_rig": "rig.json", "video": {"backend": "ue"}}
    write_json(tmp_path / "experiment.json", spec)
    cfg = load_experiment(tmp_path / "experiment.json")
    values, _, fingerprint = _resolve(tmp_path / "batch.yaml", {"experiment": spec, "scene": "factory"})
    assert cfg == values["experiment"] == load_experiment(cfg)
    assert cfg["video"]["fps"] == 60 and cfg["video"]["residual_px"] == 0
    source, algorithm = navigation_lenses(cfg)
    assert source["D"][0] != 0 and algorithm["D"] == [0.] * 5
    assert algorithm["K"][0][0] == pytest.approx(source["K"][0][0] * 1.1)
    rec = Recorder(tmp_path / "record", load_scene("factory"), {}, {}, cfg, 42, "sitl")
    rec.close("complete")
    assert load_experiment(rec.path / "experiment.yaml") == cfg
    assert rec.manifest["rig_hash"] == load_rig(rec.path / "camera_rig.json")["rig_hash"]
    assert rec.manifest["calibration"] == algorithm
    down.update(output_mode="raw")
    write_json(tmp_path / "rig.json", rig)
    assert fingerprint != _resolve(tmp_path / "batch.yaml", {"experiment": spec, "scene": "factory"})[-1]
    assert not load_experiment(tmp_path / "experiment.json")["video"]["rectify"]


def test_batch_matrix_refreezes_rig_without_changing_legacy_inputs(tmp_path):
    rig = _rig()
    rig["instances"][0].update(fps=60, output_mode="raw")
    write_json(tmp_path / "mixed.json", rig)
    plan = {"matrix": {"camera_rig": ["04", "mixed.json"]},
            "cases": [{"name": "flight", "scene": "factory", "experiment": "inspection04"}]}
    path = tmp_path / "plan.yaml"
    base, mixed = [_resolve(path, case) for case in _expand(plan)]
    assert base[-1] != mixed[-1]
    assert base[0]["experiment"]["video"]["fps"] == 30
    video = mixed[0]["experiment"]["video"]
    assert video["fps"] == 60 and not video["rectify"]
    _, scene, digest = _resolve(path, {"scene": "standard"})
    legacy = load_experiment()
    for key in ("camera_rig", "sensors", "rig_retention"):
        del legacy[key]
    original = [load_scene(scene), legacy, scene_camera(scene, "refresh"), load_camera("refresh")]
    assert digest == hashlib.sha256(json.dumps(original, sort_keys=True).encode()).hexdigest()


def test_legacy_conflicts_and_missing_consumers():
    with pytest.raises(ValueError, match="navigation"):
        _config("04", sensors="gimbal_left")
    with pytest.raises(ValueError, match="inspection"):
        _config("04", sensors="down")
    with pytest.raises(ValueError, match="gimbal_right"):
        _config("04", sensors="down,gimbal_left")
    # Explicit subsets are still valid in a diagnostic, non-business run.
    assert _config("04", sensors="down", inspection=False)["sensors"] == "down"
    for mount in ("gimbal", "tripod"):
        rig = _rig("04-fixed")
        rig["instances"][0]["mount_id"] = mount
        with pytest.raises(ValueError, match="静态机体外参"):
            _config(rig)
    rig = _rig()
    rig["instances"][0]["outputs"]["record"] = False
    with pytest.raises(ValueError, match="同步录像"):
        _config(rig)
    with pytest.raises(ValueError, match="camera_rig"):
        load_experiment({"sensors": "down"})
    with pytest.raises(ValueError, match="rig_retention"):
        _config("04", inspection=False, rig_retention="events")
    with pytest.raises(ValueError, match="rig_retention"):
        load_experiment({"rig_retention": "events"})
    with pytest.raises(ValueError, match="backend"):
        load_experiment({"camera_rig": "04"})
    with pytest.raises(ValueError, match="冲突"):
        load_experiment({"camera_rig": "04", "video": {"backend": "egl", "fps": 10}})
    rig = _rig()
    rig["instances"][1]["effects"] = {"noise_std": 1}
    with pytest.raises(ValueError, match="JPEG"):
        _config(rig, "ue")
    with pytest.raises(RuntimeError, match="隔离"):
        MjpegStream("down")
    with pytest.raises(RuntimeError, match="隔离"):
        CameraTopics(None, {})


class _Media:
    active = True
    closed = False
    error = None

    def __init__(self, root):
        self.root = root
        self.expected, self.received, self.dropped = [], [], []
        self.nav = threading.Event()

    def expect(self, row):
        self.expected.append((row["camera_id"], row["seq"]))

    def offer(self, row, jpeg):
        assert "saved_ns" not in row
        assert hashlib.sha256(jpeg).hexdigest() == row["sha256"]
        self.received.append((row["camera_id"], row["seq"]))
        if row["camera_id"] == "down":
            self.nav.set()

    def drop(self, row, reason):
        self.dropped.append((row["camera_id"], row["seq"], reason))


class _Egl:
    renderer = "synthetic"

    def __init__(self):
        self.calls = []
        self.released = False

    def warmup(self):
        pass

    def capture(self, pose, t, drive, poses, *, hide, defer_lens):
        self.calls.append((drive, poses))
        pixels = {name: (np.full((96, 160, 3), (i + 1) * 50, "u1"), {})
                  for i, name in enumerate(poses)}
        if "gimbal_right" in pixels:
            assert defer_lens
            image = pixels["gimbal_right"]
            pixels["gimbal_right"] = lambda: image
        return pixels

    def close(self):
        self.released = True


@contextmanager
def _feed(monkeypatch, tmp_path, cfg, backend):
    def prepare(rig):
        rig.backend = backend
        return "synthetic"

    def create_publisher(kind, topic, qos):
        return SimpleNamespace(get_subscription_count=lambda: 1, publish=messages[topic].append)

    monkeypatch.setattr(RigFeed, "_prepare", prepare)
    # Publishers are in-memory lists here. The integration test uses a real private graph.
    monkeypatch.setattr("visual_simulation.sitl.isolation.check_namespace", lambda: None)
    messages = defaultdict(list)
    rec = Recorder(tmp_path, load_scene("factory"), {}, {}, cfg, 42, "sitl")
    rec.started_mono_ns = time.monotonic_ns()
    feed = Feed(SimpleNamespace(create_publisher=create_publisher, waypoint=0), rec)
    feed.archive = None
    media = feed.rig.media = _Media(tmp_path)
    try:
        yield feed, media, messages
    finally:
        feed.rig.close()
        rec.close("failed" if feed.error else "complete")
        assert backend.released


def _sample(feed, slot, *, stopped=False, age_s=2):
    t = slot / 60
    # Fit a causal, already-due sample time, without sleeping or touching a live clock bridge.
    offset = round(t * 1e9) - round(age_s * 1e9)
    stamp = feed.rec.started_ns + offset
    pose = [0, 0, 1, 0, 0, 0]
    drive = {"slot": slot, "source_s": t, "pose": pose}
    feed.rig.sample(slot, t, pose, t, stamp, 1, [0, 0, 0], drive,
                    sample_mono_ns=feed.rec.started_mono_ns + offset, stopped=stopped)


@pytest.mark.parametrize("step_ns", [-618_000_000, 618_000_000])
def test_camera_delay_ignores_wall_clock_steps(monkeypatch, step_ns):
    """A 30 ms exposure delay survives either direction of a host clock step."""
    row = {"sample_ns": 10_000_000_000, "sample_mono_ns": 1_000_000_000, "seq": 0, "delay_s": .03}
    now = row["sample_mono_ns"]
    clock = SimpleNamespace(time_ns=lambda: row["sample_ns"] + step_ns, monotonic_ns=lambda: now)
    monkeypatch.setattr("visual_simulation.sitl.rig_feed.time", clock)
    pixels = Future()
    pixels.set_result((b"jpeg", None, None))
    jobs = iter([(pixels, row, None, None), None])
    delivered = []

    def get(timeout):
        nonlocal now
        if timeout is None:
            return next(jobs)
        assert timeout == pytest.approx(.03)
        now += round(timeout * 1e9)
        raise queue.Empty

    channel = SimpleNamespace(jobs=SimpleNamespace(get=get), decoded=0, _release=lambda: None,
                              _publish=lambda *args, **kwargs: delivered.append(now))
    _Channel._deliver(channel)
    assert delivered == [row["sample_mono_ns"] + 30_000_000]


def test_one_physics_snapshot_and_one_jpeg_per_source_tick(monkeypatch, tmp_path):
    backend = _Egl()
    rig = _rig()
    rig["instances"][0]["fps"] = 60
    with _feed(monkeypatch, tmp_path, _config(rig), backend) as (feed, media, messages):
        assert feed.rig.annotator is None
        for i in range(5):
            _sample(feed, i)
        feed.rig.drain_media()
        assert not feed.error
        assert len(media.received) == len(media.expected) == 11
        assert sorted(media.received) == sorted(media.expected)
        assert len(backend.calls) == 5
        assert [[d["slot"] for d in drive] for drive, _ in backend.calls] == [[i] for i in range(5)]
        poses = backend.calls[0][1]
        assert poses["gimbal_left"][1, 2] == 1 and poses["gimbal_right"][1, 2] == -1
    rows = [json.loads(line) for line in (tmp_path / "exposures.jsonl").read_text().splitlines()]
    assert len({row["path"] for row in rows}) == 11
    for row in rows:
        assert row["latency_s"] == pytest.approx((row["arrival_mono_ns"] - row["sample_mono_ns"]) * 1e-9)
    assert len({row["sha256"] for row in rows if row["frame"] == 0}) == 3
    recording = Recording(tmp_path)
    identity = check_recording(tmp_path, recording.manifest)
    assert identity["run_id"] == recording.streams["capture"][0]["run_id"]
    assert {r["session_id"] for r in rows} == {identity["session_id"]} != {identity["run_id"]}
    assert not identity["warnings"]
    frames = recording.streams["frames"]
    assert [x["frame"] for x in frames] == [1, 2, 3, 4, 5]
    assert [x["seq"] for x in frames] == [0, 1, 2, 3, 4]
    raw = messages["/correction_service/image_raw/compressed"]
    extra = messages["/visual_simulation/down/image_rect/compressed"]
    infos = messages["/visual_simulation/down/camera_info"]
    assert len(raw) == len(extra) == len(infos) == 5
    assert bytes(raw[0].data) == bytes(extra[0].data) == (tmp_path / frames[0]["path"]).read_bytes()
    assert infos[0].header == extra[0].header
    assert list(infos[0].d) == [0.] * 5
    assert infos[0].width == 160 and infos[0].height == 96
    assert list(infos[0].k) == np.ravel(feed.rec.manifest["calibration"]["K"]).tolist()
    recording.manifest["rig_pipeline"]["session_id"] = "different"
    with pytest.raises(ValueError, match="采集会话"):
        check_recording(tmp_path, recording.manifest)


def test_packed_full_crosses_volumes_and_keeps_loose_postroll(monkeypatch, tmp_path):
    from visual_simulation.inspection_media import volume_writer
    from visual_simulation.inspection_media.originals import verify_original
    from visual_simulation.inspection_media.volume_io import local_proof

    monkeypatch.setattr(volume_writer, "PART_FRAMES", 4)
    with _feed(monkeypatch, tmp_path, _config(_rig(), rig_archive="tar"), _Egl()) as (feed, media, _):
        for slot in range(0, 8, 2):
            _sample(feed, slot)
        feed.rig.drain_media()
        assert not feed.error and not media.dropped
        assert len(media.received) == 12
        feed.rig.media = None
        _sample(feed, 8)
    proof = local_proof(tmp_path, feed.rec.manifest)
    volumes = feed.rec.manifest["rig_capture"]["original_volumes"]
    assert 0 < volumes["peak_bytes"] <= volumes["capacity_bytes"] and feed.rig.volumes.used == 0
    rows = list(map(json.loads, (tmp_path / "exposures.jsonl").read_text().splitlines()))
    assert len(proof.catalog.archives) >= 3 and len(proof.catalog.files) == 12
    assert any("volume" not in r for r in rows)
    for row in rows:
        assert row["status"] == "ok"
        assert verify_original(tmp_path, row, proof) == row.get("volume")
        if "volume" in row:
            assert not (tmp_path / row["path"]).exists()
            with (tmp_path / row["volume"]).open("rb") as stream:
                stream.seek(row["jpeg_offset"])
                assert hashlib.sha256(stream.read(row["jpeg_bytes"])).hexdigest() == row["sha256"]
    with (tmp_path / proof.catalog.archives[0]["name"]).open("ab") as stream:
        stream.write(bytes(512))
    with pytest.raises(ValueError, match="长度"):
        local_proof(tmp_path, feed.rec.manifest)


def test_packed_budget_rejects_before_publication_and_preserves_next_frame(monkeypatch, tmp_path):
    with _feed(monkeypatch, tmp_path, _config(_rig(), rig_archive="tar"), _Egl()) as (feed, media, _):
        volume = feed.rig.volumes
        assert volume.reserve(volume.limit)
        try:
            _sample(feed, 0)
            feed.rig.drain_media()
            assert not media.received and len(media.dropped) == 3
            assert all(reason == "archive_overload" for _, _, reason in media.dropped)
        finally:
            volume.release(volume.limit)
        feed.rig.media = media
        _sample(feed, 2)
        feed.rig.drain_media()
        assert not feed.error and len(media.received) == 3
    assert all(c["missing"] == 1 for c in feed.rec.manifest["rig_capture"]["cameras"].values())


def test_packed_full_write_failure_is_terminal(monkeypatch, tmp_path):
    from visual_simulation.inspection_media import volume_writer

    def failed(*args):
        raise OSError("test short write")

    monkeypatch.setattr(volume_writer, "_write", failed)
    with _feed(monkeypatch, tmp_path, _config(_rig(), rig_archive="tar"), _Egl()) as (feed, media, _):
        _sample(feed, 0)
        feed.rig.drain_media()
        assert len(media.received) == 3 and not media.dropped
        assert "test short write" in media.error and feed.error and not feed.rig.pending_media
    assert feed.rec.manifest["status"] == "failed" and not (tmp_path / "original-archive.json").exists()


def test_shared_navigation_reuses_only_the_gray_validated_for_this_exposure(monkeypatch, tmp_path):
    """Repeated JPEG bytes still represent separate exposures and recording slots."""
    decode = cv2.imdecode
    validated, shared = [], []

    def inspect(data, flags):
        pixels = decode(data, flags)
        if flags == cv2.IMREAD_GRAYSCALE:
            validated.append((data.tobytes(), pixels))
        return pixels

    def offer(row, data, *, gray=None):
        shared.append((row["frame"], row["stamp_ns"], data, gray))
        return True

    class ChangedView(_Egl):
        def capture(self, pose, t, drive, poses, **kwargs):
            pixels = super().capture(pose, t, drive, poses, **kwargs)
            if len(self.calls) == 3:
                pixels["down"][0].fill(180)
            return pixels

    with _feed(monkeypatch, tmp_path, _config(_rig(), shared_camera=True), ChangedView()) as (feed, media, _):
        feed.shared = SimpleNamespace(readers=1, offer=offer)
        monkeypatch.setattr(cv2, "imdecode", inspect)
        for slot in (0, 2, 4):
            _sample(feed, slot)
        feed.rig.drain_media()
        assert not feed.error and not media.dropped
        assert len(validated) == len(media.received) == 9
    frames = Recording(tmp_path).streams["frames"]
    assert len(shared) == len(frames) == 3
    for row, (seq, stamp, jpeg, gray) in zip(frames, shared, strict=True):
        assert (seq, stamp) == (row["seq"] + 1, row["stamp_ns"])
        assert jpeg == (tmp_path / row["path"]).read_bytes()
        assert any(gray is pixels and data == jpeg for data, pixels in validated)
    assert shared[0][2] == shared[1][2] and shared[0][3] is not shared[1][3]
    assert shared[2][2] != shared[0][2] and not np.array_equal(shared[2][3], shared[0][3])


def test_rejected_shared_pixels_leave_no_navigation_stamp(monkeypatch, tmp_path):
    def reject(row, data, *, gray):
        assert row["stamp_ns"] in feed.frames
        raise ValueError("bad gray dimensions")

    with _feed(monkeypatch, tmp_path, _config(_rig(), shared_camera=True), _Egl()) as (feed, media, _):
        feed.shared = SimpleNamespace(readers=1, offer=reject)
        _sample(feed, 0)
        feed.rig.drain_media()
        assert "bad gray dimensions" in feed.error and not feed.frames
        assert media.dropped == [("down", 0, "camera_error")]


def test_gate_and_drops_do_not_backfill(monkeypatch, tmp_path):
    rig = _rig()
    rig["instances"][1]["effects"] = {"drop": 1}
    backend = _Egl()
    with _feed(monkeypatch, tmp_path, _config(rig), backend) as (feed, media, _):
        media.active = False
        _sample(feed, 0)
        media.active = True
        _sample(feed, 2, stopped=True)
        _sample(feed, 6)
        feed.rig.drain_media()
        assert not feed.error
        assert ("down", 1, "camera_stopped") in media.dropped
        assert ("gimbal_left", 3, "model") in media.dropped
        assert ("gimbal_right", 2, "source_gap") in media.dropped
        assert media.received.count(("gimbal_right", 3)) == 1
        assert len(media.expected) == len(media.dropped) + len(media.received)
        assert backend.calls[0][1].keys() == {"down"}
    stats = feed.rec.manifest["rig_capture"]["cameras"]
    assert stats["gimbal_left"]["unsubscribed"] == 1
    assert stats["gimbal_left"]["drops"] == {"model": 2, "source_gap": 1}
    assert stats["down"]["delivered"] == 2
    left = stats["gimbal_left"]
    assert f"gimbal_left {left['peak']}/{left['archive_peak']}/3" in capture_summary(Recording(tmp_path))


def test_live_missing_count_updates_during_a_complete_outage(monkeypatch, tmp_path):
    backend = _Egl()
    cfg = _config(_rig(), sensors="down", inspection=False)
    with _feed(monkeypatch, tmp_path, cfg, backend) as (feed, _, _):
        for slot in (0, 2, 60):
            _sample(feed, slot, stopped=True)
    rows = Recording(tmp_path).streams["capture_status"]
    assert not backend.calls and [row["source_s"] for row in rows] == [0, 1]
    assert rows[-1]["cameras"]["down"] == {"inflight": 0, "archive": 0, "missing": 31}
    assert "时间线待写" in capture_line(rows[-1])


def test_repeat_mode_hands_side_jpegs_to_media_without_saving_twice(monkeypatch, tmp_path):
    rig = _rig("04-fixed")
    rig["instances"][-1]["outputs"].update(record=False, snapshot=True)
    with _feed(monkeypatch, tmp_path, _config(rig, rig_retention="events"), _Egl()) as (feed, media, _):
        _sample(feed, 0)
        feed.rig.drain_media()
        assert not feed.error and len(media.received) == 4
    for line in (tmp_path / "exposures.jsonl").read_text().splitlines():
        row = json.loads(line)
        path = tmp_path / row["path"]
        if row["camera_id"].startswith("gimbal_"):
            assert row["retention"] == "events" and "saved_ns" not in row
            assert not path.exists() and path.name == "0000001.jpeg"
        else:
            assert path.exists() and "saved_ns" in row


def test_transient_preview_only_reads_subscribed_receipts_and_never_consumes_media(monkeypatch, tmp_path):
    root = tmp_path / ("long-record-" * 10)
    cfg = _config(_rig(), rig_retention="checkpoints")
    with _feed(monkeypatch, root, cfg, _Egl()) as (feed, media, _):
        previews = feed.rig.previews
        endpoint = feed.rec.manifest["rig_pipeline"]["preview_socket"]
        for name in ("down", "gimbal_left"):
            (root / f".preview-{name}").touch()
        for _ in range(100):
            if previews.active == {"down", "gimbal_left"}:
                break
            threading.Event().wait(.01)
        assert previews.active == {"down", "gimbal_left"}
        for i in range(PREVIEW_SLOTS + 1):
            _sample(feed, 2*i)
        feed.rig.drain_media()
        assert not feed.error and len(media.received) == len(media.expected) == 3 * (PREVIEW_SLOTS + 1)
        rows = list(map(json.loads, (root / "exposures.jsonl").read_text().splitlines()))
        assert not any((root / row["path"]).exists() for row in rows)
        for row in rows:
            jpeg = preview_jpeg(root, endpoint, row)
            if row["seq"] and row["camera_id"] in previews.active:
                assert hashlib.sha256(jpeg).hexdigest() == row["sha256"]
            else:
                assert not jpeg
        last = Recording(root).streams["frames"][-1]
        assert preview_jpeg(root, endpoint, last)
        assert not preview_jpeg(root, endpoint, dict(last, session_id="other"))
        assert not preview_jpeg(root, endpoint, dict(last, camera_id="gimbal_left"))
        with pytest.raises(ValueError, match="不属于"):
            preview_jpeg(root, [0, 0], last)
        with pytest.raises(ValueError, match="长度"):
            preview_jpeg(root, endpoint, dict(last, jpeg_bytes=last["jpeg_bytes"]+1))
    assert not previews.socket_path.exists() and not previews.worker.is_alive()
    assert "preview_socket" not in Recording(root).manifest["rig_pipeline"]


def test_preview_only_camera_responds_to_live_local_request(monkeypatch, tmp_path):
    flag = tmp_path / ".preview-gimbal_left"
    flag.touch()
    assert PreviewReaders.requested(flag)
    os.utime(flag, (1, 1))
    assert not PreviewReaders.requested(flag)
    flag.write_text("payload")
    assert not PreviewReaders.requested(flag)
    link = tmp_path / ".preview-gimbal_right"
    link.symlink_to(flag)
    flag.write_bytes(b"")
    assert not PreviewReaders.requested(link)
    rig = _rig()
    rig["instances"][1]["outputs"].update(record=False, snapshot=False)
    backend = _Egl()
    with _feed(monkeypatch, tmp_path / "run", _config(rig, inspection=False), backend) as (feed, media, _):
        media.active = False
        # Freeze the poller for deterministic exposure-boundary checks.
        feed.rig.previews.close()
        feed.rig.previews.active = {"gimbal_left"}
        _sample(feed, 0)
        feed.rig.previews.active = set()
        _sample(feed, 2)
    assert "gimbal_left" in backend.calls[0][1]
    assert "gimbal_left" not in backend.calls[1][1]


class _Async(_Egl):
    def __init__(self, block="gate"):
        super().__init__()
        self.block = block
        self.blocked = Future()
        self.image = cv2.imencode(".jpg", np.full((96, 160, 3), 127, "u1"))[1].tobytes()

    def submit(self, frame, pose, t, drive, captures, gyro, *, gimbals):
        assert set(gimbals) == {"gimbal", "gimbal2"}
        results = {}
        for item in captures:
            ready = Future()
            ready.set_result((self.image, {}))
            name = item["camera_id"]
            results[name] = self.blocked if name == self.block and item["seq"] == 0 else ready
        return results


def test_annotation_worker_matches_frozen_renderers_including_blind_and_moving_cover():
    scene = load_scene("standard")
    scene["configured_tags"] = scene["tags"]
    scene["world"] = {"boxes": [{"id": "cover", "center": [0, 0, .5], "size": [.2, .2, .15],
                                  "active_s": [.75, 2.]}]}
    regular = Renderer(scene, "standard")
    blind = Renderer(dict(scene, tags=[]), "standard")
    pose = [0, 0, 1.5, 0, 0, 0]
    worker = _AnnotationWorker(regular, blind)
    try:
        pid = worker.process.pid
        assert pid != os.getpid() and worker.process.is_alive()
        with pytest.raises(RuntimeError, match="标注失败.*位姿"):
            worker.project([1, 2], 0., False)
        original, _ = worker.project(pose, .5, False)
        covered, _ = worker.project(pose, 1., False)
        hidden, _ = worker.project(pose, .5, True)
        assert original == regular.annotations(pose, t=.5)
        assert covered == regular.annotations(pose, t=1.)
        assert hidden == blind.annotations(pose, t=.5)
        assert original["tags"] and original["lines"] and not hidden["tags"]
        assert original != covered
    finally:
        worker.close()
    assert worker.pipe.closed and pid not in {child.pid for child in multiprocessing.active_children()}


def test_annotation_worker_reaps_child_on_warmup_failure():
    renderer = Renderer("tags", "standard")
    renderer.camera["K"][0][0] = 0  # Simulate a malformed snapshot reaching the child.
    children = set(multiprocessing.active_children())
    with pytest.raises(RuntimeError, match="标注失败"):
        _AnnotationWorker(renderer, None)
    assert not set(multiprocessing.active_children()) - children


def test_ue_down_archive_preserves_labels_bytes_and_reports_worker_wait(monkeypatch, tmp_path):
    rig = _rig()
    rig["instances"][0]["fps"] = 60
    backend = _Async()
    with _feed(monkeypatch, tmp_path, _config(rig, "ue"), backend) as (feed, media, _):
        worker = feed.rig.annotator
        assert worker.process.pid == feed.rec.manifest["rig_pipeline"]["annotation_pid"]
        for slot in range(5):
            _sample(feed, slot)
        feed.rig.drain_media()
        assert not feed.error and not media.dropped and len(media.received) == 11
    assert worker.pipe.closed
    frames = Recording(tmp_path).streams["frames"]
    assert [row["seq"] for row in frames] == list(range(5))
    for row in frames:
        assert row["annotations"] == feed.renderer.annotations([0, 0, 1, 0, 0, 0], t=row["t"])
        assert (tmp_path / row["path"]).read_bytes() == backend.image
        assert row["annotation_s"] == pytest.approx(row["annotation_compute_s"] + row["annotation_wait_s"])
        assert row["annotation_wait_s"] >= 0
    summary = feed.rec.manifest["rig_capture"]["cameras"]
    assert summary["down"]["annotation_wait_ms"]["max"] == pytest.approx(
        max(row["annotation_wait_s"] for row in frames) * 1000)
    assert "annotation_wait_ms" not in summary["gimbal_left"]


def test_annotation_worker_disconnect_settles_only_failed_down_archive(monkeypatch, tmp_path):
    with _feed(monkeypatch, tmp_path, _config(_rig(), "ue"), _Async()) as (feed, media, _):
        feed.rig.annotator.close()
        _sample(feed, 0)
        feed.rig.drain_media()
        assert "标注进程连接中断" in feed.error and not feed.rig.pending_media
        assert media.error == feed.error and not media.dropped
        assert sorted(media.received) == [("down", 0), ("gimbal_left", 0), ("gimbal_right", 0)]
        rows = list(map(json.loads, (tmp_path / "exposures.jsonl").read_text().splitlines()))
        assert [(r["camera_id"], r["reason"]) for r in rows if r["status"] == "drop"] == [("down", "camera_error")]
    assert feed.rec.manifest["status"] == "failed"


def test_bad_optional_reply_is_isolated_while_down_advances(monkeypatch, tmp_path):
    """A corrupt optional camera cannot stall the other reply queues or the producer."""
    backend = _Async()
    with _feed(monkeypatch, tmp_path, _config(_rig("04-fixed"), "ue"), backend) as (feed, media, _):
        try:
            capacity = feed.rig.channels["gate"].capacity
            for i in range(capacity + 2):
                media.nav.clear()
                _sample(feed, 2 * i)
                assert media.nav.wait(5) and not backend.blocked.done()
            assert ("gate", capacity, "overload") in media.dropped
            assert ("down", capacity + 1) in media.received
        finally:
            backend.blocked.set_result((b"not a jpeg", {}))
        feed.rig.drain_media()
        assert not feed.error and ("gate", 0, "camera_error") in media.dropped
        assert ("down", 1) in media.received and ("gimbal_right", 1) in media.received
        assert (tmp_path / "frames/0000001.jpeg").read_bytes() == backend.image


def test_full_transport_lane_reports_loss_then_resumes(monkeypatch, tmp_path):
    backend = _Async()
    backend.blocked.set_exception(BufferError("in-flight queue full"))
    with _feed(monkeypatch, tmp_path, _config(_rig("04-fixed"), "ue"), backend) as (feed, media, _):
        _sample(feed, 0)
        _sample(feed, 2)
        feed.rig.drain_media()
        assert not feed.error and not feed.rig.channels["gate"].disabled
        assert media.dropped == [("gate", 0, "transport_overload")]
        assert ("gate", 1) in media.received


@pytest.mark.parametrize("late", [False, True])
def test_ue_extra_reply_fails_settlement_without_inventing_a_camera_loss(monkeypatch, tmp_path, late):
    backend = _Async()
    errors = {}
    backend.mux = SimpleNamespace(statistics=lambda: {
        "session_errors": dict(errors), "required_errors": {}, "optional_errors": {}})
    with _feed(monkeypatch, tmp_path, _config(_rig(), "ue"), backend) as (feed, media, _):
        _sample(feed, 0)
        if not late:
            errors["wrong_route"] = 1
        feed.rig.drain_media()
        assert len(media.received) == 3 and not media.dropped
        if late:
            assert not feed.error
            errors["wrong_route"] = 1
        else:
            assert "wrong_route" in feed.error and media.error == feed.error
    manifest = json.loads((tmp_path / "manifest.json").read_text())
    assert manifest["status"] == "failed"
    capture = manifest["rig_capture"]
    assert capture["ue_transport"]["session_errors"] == {"wrong_route": 1}
    assert all(not row["missing"] for row in capture["cameras"].values())


def test_ue_model_drop_is_not_a_transport_discrepancy(monkeypatch, tmp_path):
    rig = _rig()
    rig["instances"][0]["effects"] = {"drop": 1}
    backend = _Async()
    backend.mux = SimpleNamespace(statistics=lambda: {
        "submitted": {"down": 1}, "received": {"down": 1},
        "session_errors": {}, "required_errors": {}, "optional_errors": {}})
    with _feed(monkeypatch, tmp_path, _config(rig, "ue"), backend) as (feed, media, _):
        _sample(feed, 0)
        feed.rig.drain_media()
        assert not feed.error and media.dropped == [("down", 0, "model")]
    capture = feed.rec.manifest["rig_capture"]
    assert capture["cameras"]["down"]["drops"] == {"model": 1}
    assert capture["ue_transport"]["received"] == {"down": 1}


def test_missing_optional_mount_keeps_other_cameras(monkeypatch, tmp_path):
    rig = _rig("04-fixed")
    rig["scene_parents"] = ["moving_target"]
    rig["mounts"][-1]["parent_id"] = "moving_target"
    with _feed(monkeypatch, tmp_path, _config(rig), _Egl()) as (feed, media, _):
        _sample(feed, 0)
        feed.rig.drain_media()
        assert not feed.error and len(media.received) == 3
        assert "moving_target" in feed.rig.channels["gate"].disabled
        assert media.dropped == [("gate", 0, "camera_error")]


def test_missing_only_due_camera_does_not_erase_drive(monkeypatch, tmp_path):
    rig = _rig("04-fixed")
    rig["scene_parents"] = ["moving_target"]
    rig["mounts"][-1]["parent_id"] = "moving_target"
    cfg = _config(rig, sensors="down,gate", inspection=False)
    backend = _Egl()
    with _feed(monkeypatch, tmp_path, cfg, backend) as (feed, _, _):
        _sample(feed, 0, stopped=True)
        _sample(feed, 2)
        feed.rig.drain_media()
        assert not feed.error
    assert [steps[0]["slot"] for steps, _ in backend.calls] == [0, 2]
    assert [set(poses) for _, poses in backend.calls] == [set(), {"down"}]


def test_rolling_readout_uses_intermediate_physics_ticks(monkeypatch, tmp_path):
    rig = _rig()
    rig["instances"][0]["effects"] = {"rolling_shutter_s": .001}
    rates = {}

    def observe(image, camera, exposure_ns, angular_velocity):
        if camera["camera_id"] == "down":
            rates[exposure_ns] = np.linalg.norm(angular_velocity)
        return image

    monkeypatch.setattr("visual_simulation.sitl.rig_feed.readout", observe)
    with _feed(monkeypatch, tmp_path, _config(rig), _Egl()) as (feed, _, _):
        for tick, yaw in enumerate((0., .1, 0.)):
            pose, source = [0., 0., 1., 0., 0., yaw], tick / 60
            drive = {"pose": pose, "source_s": source}
            offset = round(source * 1e9) - 1_000_000_000
            feed.rig.sample(tick, source, pose, source, feed.rec.started_ns + offset, 1, [0., 0., 0.], drive,
                            sample_mono_ns=feed.rec.started_mono_ns + offset)
        feed.rig.drain_media()
        assert not feed.error
    # Same pose at the two exposures. The intervening turn must affect row readout.
    assert rates[0] == 0. and rates[33_333_333] == pytest.approx(6.)


def test_fdm_burst_reader_keeps_each_timestamp_and_returns_to_normal_idle_timeout():
    channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    with channel, peer:
        channel.settimeout(.005)
        read = burst_reader(channel)
        batch = [HEADER.pack(100 + i, 10 + i, i) + bytes([i]) * size
                 for i, size in enumerate((PACKET_SIZE, 5, 256))]
        for packet in batch:
            peer.send(packet)
        assert [read() for _ in batch] == batch
        with pytest.raises(TimeoutError):
            read()
        peer.send(batch[0])
        assert read() == batch[0]
    with pytest.raises(OSError):
        read()


def test_odin_burst_respects_send_timeout_and_does_not_duplicate_a_blocked_packet():
    channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with channel, peer:
        channel.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        old = bytes(MEASUREMENT.size)
        blocked = b"x" * len(old)
        packets = 0
        with pytest.raises(BlockingIOError):
            while True:
                channel.send(old, socket.MSG_DONTWAIT)
                packets += 1
        send = burst_sender(channel)
        channel.settimeout(.01)
        with pytest.raises(TimeoutError):
            send(blocked)
        poll = burst_reader(peer, len(old) + 1, wait=False)
        assert packets and all(poll() == old for _ in range(packets))
        assert poll() is None
        assert send(blocked) == len(blocked)
        assert poll() == blocked and poll() is None


def test_native_clock_keeps_odin_while_required_reply_blocks_and_fails(monkeypatch, tmp_path):
    """Exercise the actual feed loop and clock fit with local FDM datagrams only."""
    backend = _Async("down")
    with _feed(monkeypatch, tmp_path, _config(_rig(), "ue"), backend) as (feed, media, _):
        sequence = iter(range(301))
        mono_start = time.monotonic_ns() - 1_000_000_000
        odom, polls = [], []

        def receive():
            seq = next(sequence, None)
            if seq is None:
                feed.stop.set()
                raise TimeoutError
            t = seq / 1200
            stamp = feed.rec.started_ns - 1_000_000_000 + round(t * 1e9)
            packet = {"timestamp": t, "position": [0, 0, -1], "velocity": [0, 0, 0],
                      "quaternion": [1, 0, 0, 0], "imu": {"gyro": [0, 0, 0]}}
            return HEADER.pack(stamp, mono_start + round(t * 1e9), seq) + json.dumps(packet).encode()

        def receipts(**kwargs):
            polls.append(len(odom))
            return []

        feed.odom = SimpleNamespace(submit=lambda *args: odom.append(args), receipts=receipts)
        feed.channel = SimpleNamespace(setsockopt=lambda *args: None)
        monkeypatch.setattr("visual_simulation.sitl.feed.burst_reader", lambda channel: receive)
        try:
            feed._physics()
            assert len(odom) == 41 and not backend.blocked.done()
            assert polls == list(range(42))  # One per sample and a final idle drain.
            assert not feed.error and feed.gaps == 0
        finally:
            backend.blocked.set_result((backend.image, {"camera_id": "wrong_route"}))
        feed.rig.drain_media()
        assert "camera_id" in feed.error
        assert ("down", 0, "camera_error") in media.dropped
        assert ("gimbal_left", 3) in media.received and ("gimbal_right", 3) in media.received
        assert not (tmp_path / "frames/0000001.jpeg").exists()
    truth = Recording(tmp_path).streams["truth"]
    assert len(truth) == len(odom)
    assert all(sample["dequeued_ns"] >= sample["arrival_ns"] for sample in truth)
    assert all(sample[k] >= 0 for sample in truth for k in ("tap_read_ns", "odin_submit_ns", "odin_receipts_ns"))
    assert truth[-1]["fdm_cpu_ns"] >= truth[0]["fdm_cpu_ns"] > 0


def test_slow_jpeg_commit_does_not_stop_navigation_or_other_cameras(monkeypatch, tmp_path):
    """Reproduce a stalled write with the 150 queued and 167 rejected downcam images."""
    entered, release, sent = threading.Event(), threading.Event(), queue.Queue()
    normal = Path.open

    def slow_open(path, *args, **kwargs):
        if path == tmp_path / "frames/0000001.jpeg" and args == ("xb",):
            entered.set()
            assert release.wait(8)
        return normal(path, *args, **kwargs)

    with _feed(monkeypatch, tmp_path, _config(_rig()), _Egl()) as (feed, media, _):
        monkeypatch.setattr(Path, "open", slow_open)
        feed.images.publish = sent.put_nowait
        count = 1 + 150 + 167
        age_s = count / 30  # The last simulated exposure must already be due.
        try:
            _sample(feed, 0, age_s=age_s)
            assert entered.wait(3)
            sent.get(timeout=3)
            for i in range(1, count):
                _sample(feed, i * 2, age_s=age_s)
                sent.get(timeout=3)
            assert ("down", 0) in media.received and feed.rig.pending_media["down"] >= count - 1
            assert not list((tmp_path / "frames").iterdir())
            assert ("gimbal_left", 0) in media.received
            status = feed.rig.latest_status
            assert status["cameras"]["down"]["archive"] > 0
            assert status["cameras"]["down"]["missing"] == 0
        finally:
            release.set()
        feed.rig.drain_media()
        assert not feed.error and not media.dropped and len(media.received) == count * 3
        assert [seq for name, seq in media.received if name == "down"] == list(range(count))
    streams = Recording(tmp_path).streams
    assert len(streams["frames"]) == count
    assert streams["capture_status"][-1] == status
    assert capture_summary(SimpleNamespace(manifest={}, streams=streams)) == capture_line(status)


def test_index_failure_cannot_settle_twice_or_report_success(monkeypatch, tmp_path):
    with _feed(monkeypatch, tmp_path, _config(_rig()), _Egl()) as (feed, media, _):
        feed.rig.log.close()
        _sample(feed, 0)
        feed.rig.drain_media()
        assert feed.error and media.error and not media.dropped
        assert sorted(media.received) == sorted(media.expected)
        assert not feed.rig.pending_media
        assert all(channel.deliverer.is_alive() for channel in feed.rig.channels.values())


def test_archive_write_error_reaches_terminal_check_without_overwriting(tmp_path, monkeypatch):
    with _feed(monkeypatch, tmp_path, _config(_rig()), _Egl()) as (feed, media, _):
        path = tmp_path / "rig_frames/gimbal_left/0000001.jpeg"
        path.write_bytes(b"prior original")
        _sample(feed, 0)
        feed.rig.drain_media()
        assert path.read_bytes() == b"prior original"
        assert feed.error and "gimbal_left" in feed.error
        assert media.error == feed.error and not media.dropped
        assert sorted(media.received) == sorted(media.expected)
        rows = list(map(json.loads, (tmp_path / "exposures.jsonl").read_text().splitlines()))
        assert [(r["camera_id"], r["reason"]) for r in rows if r["status"] == "drop"] == [("gimbal_left", "camera_error")]
        assert feed.rig.log.stats()["written"] == 3
        assert not feed.rig.pending_media


def test_last_landing_waits_for_camera_users_then_stops_recording(monkeypatch, tmp_path):
    backend = _Egl()
    with _feed(monkeypatch, tmp_path, _config(_rig()), backend) as (feed, media, _):
        feed.images.get_subscription_count = lambda: 0
        for publisher in feed.rig.channels["down"].topics.publishers.values():
            publisher.get_subscription_count = lambda: 0
        _sample(feed, 0)
        feed.rig.finish_recording()
        _sample(feed, 2)  # Still registered for video.
        media.active = False
        feed.shared = SimpleNamespace(readers=1, offer=lambda row, data, *, gray=None: True)
        _sample(feed, 4)  # Shared reader still needs the downcam.
        feed.rig.drain_media()
        feed.shared.readers = 0
        _sample(feed, 6)
        _sample(feed, 8)
        assert feed.rig.idle_since == .1 and not feed.rig.drive
        assert len(media.received) == 6
    assert len(backend.calls) == 3


@pytest.mark.parametrize("burst", [False, True])
def test_private_odin_socket_buffers_a_discovery_stall_but_keeps_hard_cap(burst):
    """Reproduce the 333 ms ROS discovery pause without any actual DDS participant."""
    peer = None

    def spawn(name, argv, *, pass_fds):
        nonlocal peer
        peer = socket.fromfd(pass_fds[0], socket.AF_UNIX, socket.SOCK_SEQPACKET)
        peer.send(b"ready")

    publisher = Publisher(SimpleNamespace(spawn=spawn), burst=burst)
    observation = ({"pose": [0] * 6, "velocity": [0] * 3, "gyro": [0] * 3}, {})
    with peer, publisher.channel:
        # No peer read for ceil(0.333 * 400) samples. The old socket stalled at 70.
        for i in range(134):
            publisher.submit(i, observation, [])
        for i in range(MAX_PENDING):
            if i >= 134:
                publisher.submit(i, observation, [])
            assert MEASUREMENT.unpack(peer.recv(MEASUREMENT.size))[0] == i
        with pytest.raises(RuntimeError, match="积压"):
            publisher.submit(MAX_PENDING, observation, [])
        for i in range(3):
            peer.send(RECEIPT.pack(i, i + 1, i + 2, i + 3))
        # A live poll must leave the outstanding samples intact.
        assert [r[0] for r in publisher.receipts()] == [0, 1, 2]
        assert len(publisher.pending) == MAX_PENDING - 3
        for i in range(3, MAX_PENDING):
            peer.send(RECEIPT.pack(i, i + 1, i + 2, i + 3))
            assert next(publisher.receipts(finish=True))[0] == i
        assert not publisher.pending
        publisher.submit(MAX_PENDING, observation, [])
        assert list(publisher.receipts()) == []
        peer.send(RECEIPT.pack(MAX_PENDING, 1, 2, 3) + b"x")
        with pytest.raises(RuntimeError, match="回执不完整"):
            list(publisher.receipts())


@pytest.mark.parametrize("backend", [
    "egl",
    pytest.param("ue", marks=pytest.mark.skipif(sys.platform != "linux", reason="UE direct video requires Linux")),
])
def test_direct_rig_keeps_one_common_photo_and_only_gray_outside_the_movie(monkeypatch, tmp_path, backend):
    from visual_simulation.inspection_media.handoff import navigation_receipt, video_receipt

    class Texture(_Egl):
        def capture(self, pose, t, drive, poses, *, video, **kwargs):
            result = {}
            for name, (read, first, mono, record) in video.items():
                payload = {"_gray": np.full((96, 160), 24, "u1") if mono else None}
                if record:
                    payload.update(_h264=b"packet", keyframe=first)
                result[name] = (np.full((96, 160, 3), 52, "u1") if read else None, payload)
            return result

        def submit(self, frame, pose, t, drive, captures, gyro, *, gimbals):
            jobs = {c["camera_id"]: tuple(c["gpu_video"][k] for k in ("jpeg", "first", "gray", "record"))
                    for c in captures}
            results = {}
            for name, (image, diagnostics) in self.capture(pose, t, drive, {}, video=jobs).items():
                jpeg = b"" if image is None else cv2.imencode(".jpg", image)[1].tobytes()
                results[name] = Future()
                results[name].set_result((jpeg, diagnostics))
            return results

    def share(row, data, *, gray):
        assert (gray == 24).all()
        delivered.append(row["seq"])
        return True

    def offer(row, jpeg):
        assert row.pop("_h264") == b"packet" and video_receipt(row)
        assert bool(jpeg) == (row["exposure_ns"] == 33333333)
        posted.append((row["camera_id"], row["seq"], row["keyframe"]))

    rig = _rig()
    rig["instances"][0]["fps"] = 60
    cfg = _config(rig, backend, shared_camera=True, rig_video="nvenc", rig_retention="checkpoints")
    delivered, posted = [], []
    with _feed(monkeypatch, tmp_path, cfg, Texture()) as (feed, media, _):
        feed.shared = SimpleNamespace(readers=1, offer=share)
        feed.rig.channels["down"].topics = None
        media.offer, media.round = offer, 1
        media.capture_ns = feed.rec.started_ns - 2_000_000_000 + 1
        media.active = False
        _sample(feed, 0)
        media.active = True
        for i in (1, 2, 3, 4):
            _sample(feed, i)
        feed.rig.drain_media()
        assert not feed.error and not media.dropped
        assert len(posted) == len(media.expected) == 8
        assert sorted((name, seq) for name, seq, first in posted if first) == [
            ("down", 1), ("gimbal_left", 1), ("gimbal_right", 1)]
    assert delivered == list(range(5))
    rows = [json.loads(line) for line in (tmp_path / "exposures.jsonl").read_text().splitlines()]
    assert sum(bool(row["jpeg_bytes"]) for row in rows) == 3
    assert sum(navigation_receipt(row) for row in rows) == 1
    assert sum(video_receipt(row) for row in rows) == 8
    assert not list(tmp_path.rglob("*.jpeg"))


def test_direct_video_never_silently_bypasses_full_or_lens_effects():
    assert load_experiment("inspection04-nvenc")["rig_video"] == "nvenc"
    for backend in ("egl", "ue"):
        for retention in ("full", "events"):
            with pytest.raises(ValueError, match="显卡直通"):
                load_experiment("inspection04-nvenc", backend=backend, rig_retention=retention)
    rig = _rig()
    rig["instances"][1]["effects"] = {"noise_std": 1}
    with pytest.raises(ValueError, match="镜头处理"):
        _config(rig, shared_camera=True, rig_video="nvenc", rig_retention="checkpoints")
