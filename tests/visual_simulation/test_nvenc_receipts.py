"""CPU-only inspection of direct-video receipts, with no renderer or hardware codec."""

import hashlib
import json
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from visual_simulation import capacity, experiment, preflight
from visual_simulation.camera_rig import ExposureClock, editable_rig
from visual_simulation.inspection_media.handoff import (
    direct_video, jpeg_receipt, navigation_allowed, navigation_ranges, video_receipt,
)
from visual_simulation.inspection_media.rig_review import _check_exposures, _frames
from visual_simulation.inspection_review import _media, camera_stats, exposures
from visual_simulation.ue import record


@pytest.fixture
def lane():
    camera = dict(camera_id="down", role="navigation", output_mode="rectified", fps=30,
                  width=16, height=8, required=True, outputs=dict(codec="h264", record=True, snapshot=False))
    row = dict(camera_id="down", session_id="s", rig_hash="rig", seq=0, frame=10, t=0., status="ok",
               sample_ns=123, exposure_ns=0, source_s=0., source_ns=0, sample_delta_ns=0,
               path="frames/0000001.jpeg", width=16, height=8, rectified=True, pts_ms=0,
               retention="checkpoints", encoding="h264", h264_sha256="a" * 64, h264_bytes=73,
               keyframe=True, jpeg_bytes=0, sha256=None, T_world_camera=np.eye(4).tolist())
    return camera, row


@pytest.fixture
def cfg():
    return dict(inspection=True, shared_camera=True, video={"backend": "egl"},
                rig_retention="checkpoints", rig_video="nvenc")


def test_direct_receipt_never_relaxes_jpeg_or_full(lane, cfg):
    _, row = lane
    assert direct_video(cfg, cfg) and video_receipt(row) and not jpeg_receipt(row)
    assert direct_video(dict(cfg, video={"backend": "ue"}), cfg)
    for change in (dict(rig_video="jpeg"), dict(rig_retention="full"), dict(video={"backend": "opencv"}),
                   dict(shared_camera=False)):
        with pytest.raises(ValueError):
            direct_video(dict(cfg, **change), cfg)
    with pytest.raises(ValueError):
        direct_video(cfg, {})
    for key in ("sha256", "jpeg_bytes", "h264_sha256", "h264_bytes", "keyframe", "encoding"):
        assert not video_receipt({k: v for k, v in row.items() if k != key})
    for change in (dict(sha256="b" * 64), dict(jpeg_bytes=1), dict(jpeg_bytes=False), dict(h264_bytes=True),
                   dict(keyframe=1), dict(h264_sha256="bad"), dict(retention="full"), dict(encoding="jpeg")):
        assert not video_receipt(dict(row, **change))


def test_ue_direct_preserves_native_optics_and_reports_its_backend(monkeypatch):
    monkeypatch.setattr(experiment, "sys", SimpleNamespace(platform="linux"))
    cfg = experiment.load_experiment("inspection04-nvenc", backend="ue")
    legacy = experiment.load_experiment("inspection04-ue")
    assert cfg == dict(legacy, rig_video="nvenc")
    assert direct_video(cfg, cfg)
    camera, calibration = experiment.navigation_lenses(cfg)
    spec = dict(mode="sitl", scene={"name": "test"}, experiment=cfg, seed=1,
                camera=camera, calibration=calibration)
    monkeypatch.setattr(capacity, "storage_summary", lambda *_a, **_k: "")
    assert "本机 Linux UE 纹理直通 NVENC" in preflight.describe(spec, missing=[])
    experiment.sys.platform = "win32"
    with pytest.raises(ValueError, match="Linux"):
        experiment.load_experiment("inspection04-nvenc", backend="ue")
    assert experiment.load_experiment("inspection04-ue") == legacy and direct_video(cfg, cfg)


def test_ue_direct_checks_each_lens_without_changing_legacy_fps(monkeypatch):
    monkeypatch.setattr(experiment, "sys", SimpleNamespace(platform="linux"))
    rig = editable_rig("04-ue")
    fields = dict(base="inspection04", camera_rig=rig, video={"backend": "ue"})
    lens = rig["instances"][-1]
    lens["fps"] = 29.97
    assert experiment.load_experiment(fields)["camera_rig"]
    fields["rig_video"] = "nvenc"
    with pytest.raises(ValueError, match="fps"):
        experiment.load_experiment(fields)
    lens["fps"] = 30.0
    lens["outputs"]["bitrate_bps"] = 2**31
    with pytest.raises(ValueError, match="bitrate_bps"):
        experiment.load_experiment(fields)
    lens["outputs"]["bitrate_bps"] -= 1
    assert experiment.load_experiment(fields)["rig_video"] == "nvenc"
    with pytest.raises(ValueError, match="共享下视"):
        experiment.load_experiment(dict(fields, shared_camera=False))
    lens["outputs"]["codec"] = "mjpeg"
    with pytest.raises(ValueError, match="H.264"):
        experiment.load_experiment(fields)
    lens["outputs"]["codec"] = "h264"
    lens["output_size"] = [159, 96]
    with pytest.raises(ValueError, match="偶数宽高"):
        experiment.load_experiment(fields)
    lens.pop("output_size")
    lens["effects"] = {"rolling_shutter_s": .001}
    with pytest.raises(ValueError, match="滚动快门"):
        experiment.load_experiment(fields)


def test_movie_and_exposure_bind_the_same_packet(tmp_path, lane):
    camera, row = lane
    specs = {"down": camera}
    summary = dict(rig_video="nvenc", rig_retention="checkpoints", rig_hash="rig",
                   per_camera={"down": dict(missing=0, first_seq=0, last_seq=0, direct_video=True,
                                             codec="h264", encoder="h264_nvenc", h264_bytes=73)})
    frames = tmp_path / "frames.jsonl"
    frames.write_text(json.dumps(row) + "\n")
    index = {}

    def read(selected):
        return _frames(tmp_path, "down", camera, frames, summary, ExposureClock(specs),
                       selected, {}, "s", index, None)

    assert read({}) == ([0], "s")
    for change in ({}, dict(h264_bytes=74), dict(h264_sha256="b" * 64), dict(keyframe=False)):
        (tmp_path / "exposures.jsonl").write_text(json.dumps(dict(row, **change)) + "\n")
        args = (tmp_path, index.copy(), "s", "rig", specs)
        if change:
            with pytest.raises(ValueError, match="摘要"):
                _check_exposures(*args, legacy_events=False)
        else:
            _check_exposures(*args, legacy_events=False)
    with pytest.raises(ValueError, match="抓拍"):
        read({("down", 0): row})
    summary.pop("rig_video")
    with pytest.raises(ValueError, match="回执"):
        read({})


def test_replay_validates_only_selected_jpegs(tmp_path, lane):
    camera, row = lane
    row.update(dict.fromkeys(record.PHYSICS, 0))
    stats = dict(events_only=0, ok=0, verified_originals=0)
    args = (row, camera, ExposureClock({"down": camera}), row, {"down": np.eye(4)},
            tmp_path, stats, None, "checkpoints")
    with pytest.raises(ValueError, match="回执"):
        record._validate(*args)
    record._validate(*args, photos={})
    with pytest.raises(ValueError, match="抓拍"):
        record._validate(*args, photos={("down", 0): row})
    jpeg = cv2.imencode(".jpg", np.zeros((8, 16, 3), np.uint8))[1].tobytes()
    row.update(jpeg_bytes=len(jpeg), sha256=hashlib.sha256(jpeg).hexdigest())
    record._validate(*args, photos={})  # A spare capture JPEG need not be persisted.
    path = tmp_path / row["path"]
    path.parent.mkdir()
    path.write_bytes(jpeg)
    record._validate(*args, photos={("down", 0): row})
    assert stats == dict(events_only=3, ok=3, verified_originals=0)
    path.write_bytes(jpeg[:-1])
    with pytest.raises(ValueError, match="摘要"):
        record._validate(*args, photos={("down", 0): row})


def test_review_uses_video_without_inventing_an_original(tmp_path, lane):
    camera, row = lane
    specs = {"down": camera}
    (tmp_path / "exposures.jsonl").write_text(json.dumps(row) + "\n")
    args = (tmp_path, tmp_path, specs, "rig", "s", True, "checkpoints", [])
    assert exposures(*args)["down"][0].error
    cap, = exposures(*args, ranges=("down", [(0, 0)]))["down"]
    folder = tmp_path / "media"
    directory = folder / "cameras/down"
    directory.mkdir(parents=True)
    event = dict(event_id="x", waypoint_index=1, point_no=1, photo_no="p", exposure_ns=0,
                 rig_hash="rig", images={"down": row})
    (folder / "events.jsonl").write_text(json.dumps(event) + "\n")
    # The page validates the file digest. Full decoding belongs to the video verifier.
    (directory / "video.mp4").write_bytes(b"movie")
    data = dict(expected=1, received=1, written=1, decoded=1, codec="h264",
                direct_video=True, encoder="h264_nvenc", h264_bytes=73,
                video_sha256=hashlib.sha256(b"movie").hexdigest(),
                video_path="cameras/down/video.mp4", frames_path="cameras/down/frames.jsonl")
    summary = dict(rig_video="nvenc", per_camera={"down": data})
    stamps = {0: [(0, 0., {"down": cap})]}
    for bad in (True, False):
        index = dict(row, keyframe=not bad)
        (directory / "frames.jsonl").write_text(json.dumps(index) + "\n")
        events, products = _media(tmp_path, folder, tmp_path, summary, specs, "rig", None, stamps, [])
        assert events[0]["errors"] and not events[0]["images"]
        assert bool(products["down"]["issues"]) == bad
        assert bool(cap.video) != bad
    assert cap.video and cap.pts_ms == 0 and cap.path is cap.digest is None


def test_gray_receipts_only_outside_all_recording_intervals(tmp_path, lane, cfg):
    camera, row = lane
    specs = {"down": camera}
    for key in ("h264_bytes", "h264_sha256", "keyframe", "pts_ms"):
        row.pop(key)
    row.update(encoding="mono8", retention="navigation", gray_bytes=128, gray_sha256="d" * 64)
    summaries = [dict(cfg, per_camera={"down": dict(first_seq=i, last_seq=i+1, expected=2)}) for i in (1, 4)]
    ranges = navigation_ranges(cfg, summaries, specs)
    assert [i for i in range(7) if navigation_allowed(dict(row, seq=i), ranges)] == [0, 3, 6]
    for change in (dict(camera_id="side"), dict(seq=False), dict(h264_bytes=1), dict(sha256="a" * 64),
                   dict(gray_bytes=127), dict(gray_sha256="bad"), dict(retention="full")):
        assert not navigation_allowed(dict(row, **change), ranges)
    with pytest.raises(ValueError, match="边界"):
        navigation_ranges(cfg, summaries[::-1], specs)
    (tmp_path / "exposures.jsonl").write_text(json.dumps(row) + "\n")
    args = (tmp_path, tmp_path, specs, "rig", "s", True, "checkpoints", [])
    assert exposures(*args)["down"][0].error
    cap, = exposures(*args, ranges=ranges)["down"]
    assert not cap.error and not cap.matches(row) and not cap.retained_event
    assert {"video", "path"}.isdisjoint(cap.preview(0))
    stats = camera_stats([cap])
    assert stats["navigation_only"] == 1 and stats["available"] == stats["originals"] == 0
    row.update(dict.fromkeys(record.PHYSICS, 0))
    counts = dict(ok=0, verified_originals=0)
    args = (row, camera, ExposureClock(specs), row, {"down": np.eye(4)}, tmp_path, counts, None, "checkpoints")
    record._validate(*args, photos={}, ranges=ranges)
    assert counts == dict(ok=1, navigation_only=1, verified_originals=0)
    with pytest.raises(ValueError, match="灰度"):
        record._validate(*args, photos={("down", 0): row}, ranges=ranges)
    with pytest.raises(ValueError, match="灰度"):
        record._validate(*args, photos={}, ranges=("down", [(0, 1)]))
