"""Exposure clock provenance, station cuts and calibrated CPU video comparisons."""

import csv
import json
import math

import numpy as np
import pytest

from ground_station_core.models import VehicleSnapshot
from ground_station_core.qt_ui.twin_telemetry import project
from visual_simulation.camera_rig import CameraRig, ExposureClock
from visual_simulation.recording import sha256
from visual_simulation.scene import load_scene
from visual_simulation.twin.assets import scene_digest
from visual_simulation.twin.video import (
    Optics,
    _angle,
    _delivery,
    _image_difference,
    _native,
    _station,
    analyze,
)
from visual_simulation.twin.video_sync import (
    PoseTrack,
    convert_clock,
    fit_clock,
    synchronize,
)
from visual_simulation.ue.StrawberrySim.Source.storage_guard import reserve


def test_offset_drift_splits_and_one_nanosecond_at_unix_epoch():
    epoch = 1_799_999_999_999_999_999
    pairs = [(epoch + 1_000_000_000*i, 2_000_000_001 + 1_000_020_000*i) for i in range(4)]
    pairs += [(epoch + 4_000_000_000, 7_000_000_001), pairs[0], pairs[1]]
    result = fit_clock(pairs)
    assert [s["cause"] for s in result] == ["start", "step", "rollback"]
    assert result[0]["drift_ppm"] == pytest.approx(20)
    assert result[0]["max_ns"] == 0
    assert convert_clock(result[0], epoch + 1) == 2_000_000_002
    assert convert_clock(result[0], epoch - 1) is None
    assert convert_clock(result[1], pairs[4][0]) is None
    assert next(synchronize([{"exposure_ns": epoch}], [], fits=result))["reason"] == "missing_clock_segment"
    with pytest.raises(ValueError, match="整数"):
        fit_clock([(1.5, epoch)])


def test_interpolation_wrap_relocation_clock_rollback_and_missing_exposure():
    a = {"stamp_ns": 1, "pose": [0., 0., 1., 0., 0., math.radians(179)]}
    b = {"stamp_ns": 100_000_001, "pose": [1., 0., 1., 0., 0., math.radians(-179)]}
    mid = 50_000_001
    match = PoseTrack([a, b]).query(mid)
    assert match["pose"][0] == .5 and abs(match["pose"][5]) == pytest.approx(math.pi)
    for end in (dict(b, stamp_ns=400_000_001), dict(b, valid=False), dict(b, lane=1),
                dict(b, pose=[3., 0., 1., 0., 0., 0.]), dict(b, segment="new"), dict(b, origin_id="reset")):
        assert PoseTrack([a, end]).query(mid)["reason"] == "pose_break"
    assert PoseTrack([a, {}, b]).query(mid)["reason"] == "no_bracket"
    assert PoseTrack([a, b, a, b]).query(mid)["reason"] == "ambiguous_pose_clock"
    rows = [{"stamp_ns": mid, "arrival_ns": mid, "ground_receive_ns": mid},
            {"exposure_ns": mid}, {"exposure_ns": mid-1}, {"exposure_ns": mid+1}]
    first, second, third, fourth = synchronize(rows, [a, b], same_clock=True)
    assert first == {"reason": "missing_exposure"}
    assert second["fraction"] == .5
    assert third["reason"] == fourth["reason"] == "exposure_rollback"
    assert next(synchronize(rows[1:], [a, b]))["reason"] == "missing_clock_fit"
    delayed = {"exposure_ns": a["stamp_ns"], "clock_segment": 1}
    match = next(synchronize([delayed], [dict(a, clock_segment=0)], same_clock=True))
    assert match["reason"] == "clock_segment_mismatch" and "pose" not in match


def test_gimbal_is_measured_at_exposure_and_projection_is_forward_only():
    rig = CameraRig("04")
    scene = load_scene("strawberry_fuyang")
    match = {"pose": [-.1, 0, 1.25, 0, 0, 0]}
    for name in ("gimbal_left", "gimbal_right"):
        c = rig.cameras[name]
        lens = Optics({"camera_id": name}, scene, rig, None)
        image = np.zeros((c["height"], c["width"], 3), np.uint8)
        missing, preview = lens.compare(image, {}, match)
        assert preview is None and missing["reason"] == "missing_gimbal"
        measured = {"gimbal_source": "feedback", "gimbals": {c["mount_id"]: [0, 0, 0]}}
        assert lens.compare(image, dict(measured, gimbal_source="command"), match)[0]["reason"] == "missing_gimbal"
        result, preview = lens.compare(image, measured, match)
        assert preview.shape == image.shape
        assert [p["id"] for p in result["plates"]] == ([1] if name == "gimbal_left" else [])
        assert not any(p["detected"] for p in result["plates"])
        assert lens.compare(image, dict(measured, rectified=False), match)[0]["reason"] == "calibration_mismatch"
    assert _angle([(1, 10, 1, 2)], [{"pixels": [[0, 0], [0, 20]]}]) == pytest.approx(0)


def test_verified_paired_source_to_joint_playback_and_boundaries(tmp_path, monkeypatch):
    """Recorded source clocks stay exact. Bad evidence leaves holes in playback and CSV."""
    monkeypatch.setattr("visual_simulation.twin.video.LOCAL", tmp_path)
    scene = load_scene("strawberry_fuyang")
    rig = CameraRig("04", "down")
    renderer = Optics({"camera_id": "down"}, scene, rig, None).renderer
    binding = {"session_id": "flight", "layout_hash": scene_digest(scene), "rig_hash": rig.rig_hash,
               "origin_id": "1234567890abcdef",
               "aircraft_id": "04", "frame_id": "odom", "map_id": ""}
    profile = {"version": 1, "binding": binding, "method": "manual", "yaw_deg": 0, "translation_m": [0, 0, .25]}
    with reserve([(tmp_path, 2_000_000)]):
        source = tmp_path / "camera.json"
        jpeg = tmp_path / "test.jpeg"
        jpeg.write_bytes(renderer.jpeg([0, 0, 1.25, 0, 0, 0]))
        base = {"path": jpeg.name, "sha256": sha256(jpeg), "ground_receive_ns": 730_000_000}
        poses = [{"stamp_ns": ns, "publish_ns": ns+17, "pose": [0, 0, 1, 0, 0, 0]}
                 for ns in (100_000_000, 200_000_000, 600_000_000)]
        data = {"version": 1, "session_id": "flight", "camera_id": "down", "scene": scene, "frame_id": "odom",
                "origin_id": binding["origin_id"],
                "camera_rig": rig.snapshot, "registration": profile, "poses": poses,
                "clocks": {"exposure_ns": "trigger", "pose_ns": "fcu", "publish_ns": "fcu", "ground_receive_ns": "gs"},
                "anchor_source": "synthetic", "pairs": [[0, 100_000_000], [500_000_000, 600_000_000]],
                "frames": [dict(base, seq=1, exposure_ns=50_000_000), dict(base, seq=2),
                           dict(base, seq=3, exposure_ns=500_000_000), dict(base, seq=4, sha256="wrong")]}
        source.write_text(json.dumps(data))
        output = tmp_path / "preview"
        summary = analyze(source, output)
        assert summary["matched"] == 1 and summary["frames"] == 4
        assert summary["metrics"]["tag_corner_px"]["median"] < 1
        with (output / "pairs.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        assert [r["reason"] for r in rows] == ["", "missing_exposure", "registration_expired", "unavailable_image"]
        assert rows[0]["query_ns"] == "150000000" and rows[0]["before_publish_ns"] == "100000017"
        assert rows[1]["ground_receive_ns"] == "730000000" and rows[1]["tag_corner_px"] == ""
        assert all((output / r["preview"]).is_file() for r in rows)
        assert "pair-000003.jpg" in (output / "index.html").read_text()
        assert sha256(jpeg) == base["sha256"]
        data["frames"].append(dict(base, seq=5, exposure_ns=50_000_000))
        source.write_text(json.dumps(data))
        assert analyze(source, tmp_path / "seek", start=5)["rejected"] == {"exposure_rollback": 1}
        binding["session_id"] = "another-flight"
        source.write_text(json.dumps(data))
        with pytest.raises(ValueError, match="配准版本"):
            analyze(source, tmp_path / "rejected")
        assert not (tmp_path / "rejected").exists()
        with pytest.raises(ValueError, match="原记录目录之外"):
            analyze(source, tmp_path.parent / "forbidden")


def test_ue_time_requires_an_exact_frame_and_time_pair(tmp_path):
    with reserve([(tmp_path, 4096)]):
        (tmp_path / "delivery.csv").write_text(
            "sensor,frame,t,request_s,done_s\ndown,11,2.0,3.1,3.2\ndown,12,1.0,3.2,3.3\n"
        )
        rows = [{"seq": 11, "t": 2.}, {"seq": 12, "t": 2.1}]
        _delivery(tmp_path, "down", rows, None)
        assert rows[0]["ue"] == {"request_s": 3.1, "done_s": 3.2}
        assert rows[1]["ue"] == {"reason": "unverified_delivery"}


def test_p8_snapshots_are_measured_on_source_clock_and_bound_to_layout(tmp_path):
    path = tmp_path / "station.jsonl"
    status = VehicleSnapshot(onboard_available=True, connected=True, local_position_valid=True, x=0, y=0, z=1)
    rows = []
    for i in range(3):
        now = 11. + i / 10
        telemetry = project(status, [(now, 123_456_789 + i*100_000_000, status)], now + .05)
        rows.append({"t": i / 10, "now": now + .05, "session_id": "flight", "telemetry": telemetry,
                     "layout_hash": "site", "model": "04", "rig_hash": "rig", "camera_ids": ["down"]})
    with reserve([(tmp_path, 65536)]):
        path.write_text("".join(json.dumps(row) + "\n" for row in rows))
        data = {"session_id": "flight", "pose_sha256": sha256(path), "camera_id": "down",
                "pose_path": path.name, "clocks": {"pose_ns": "ros_status"}}
        binding = {"layout_hash": "site", "rig_hash": "rig", "frame_id": "odom", "map_id": "", "aircraft_id": "04"}
        samples = _station(tmp_path / "video.json", data, binding)
        assert samples[1]["stamp_ns"] == 223_456_789 and samples[1]["received"] == 11.1
        with pytest.raises(ValueError, match="装配"):
            _station(tmp_path / "video.json", data, dict(binding, rig_hash="another"))
        with pytest.raises(ValueError, match="定位原点"):
            _station(tmp_path / "video.json", data, dict(binding, origin_id="1234567890abcdef"))
        calibrated = "1234567890abcdef"
        for i, sample in enumerate(rows):
            sample["telemetry"]["origin_id"] = calibrated if i < 2 else "fedcba0987654321"
        path.write_text("".join(json.dumps(row) + "\n" for row in rows))
        relocated = _station(tmp_path / "video.json", dict(data, pose_sha256=sha256(path)),
                             dict(binding, origin_id=calibrated))
        assert [r["segment"] for r in relocated] == [0, 0, 1]
        assert PoseTrack(relocated).query(273_456_789)["reason"] == "pose_break"
        assert PoseTrack(relocated).query(323_456_789)["pose_epoch"] == 1
        for sample in rows:
            sample.update(model="", model_choice="04", video_hint="03")
        path.write_text("".join(json.dumps(row) + "\n" for row in rows))
        with pytest.raises(ValueError, match="机型来源冲突"):
            _station(tmp_path / "video.json", dict(data, pose_sha256=sha256(path)), binding)


def test_native_rig_keeps_scheduled_and_measured_exposure_separate(tmp_path):
    name = "gimbal_left"
    rig = CameraRig("04", [name])
    scheduled = ExposureClock(rig.cameras).time_ns(name, 2)
    sample, stamp = scheduled + 10_000, 1_800_000_000_000_000_001
    manifest = {"schema": 1, "mode": "sitl", "status": "complete", "scene": {},
                "rig_pipeline": {"session_id": "flight"}, "rig_capture": {"origin_source_ns": 0},
                "experiment": {"camera_rig": rig.snapshot, "sensors": [name], "video": {"backend": "egl"}}}
    exposure = {"session_id": "flight", "seq": 2, "frame": 17, "t": .1, "rig_hash": rig.rig_hash,
                "camera_id": name, "exposure_ns": scheduled, "sample_ns": stamp, "stamp_ns": stamp + 50_000,
                "source_s": sample / 1e9, "source_ns": sample, "sample_delta_ns": 10_000}
    truth = {"stream": "truth", "seq": 17, "t": .1, "stamp_ns": stamp, "source_s": sample / 1e9}
    joint = {"stream": "rig", "frame": 17, "t": .1, "source_s": sample / 1e9, "gimbals": {"gimbal2": [0, 0, .1]}}
    with reserve([(tmp_path, 500_000)]):
        (tmp_path / "manifest.json").write_text(json.dumps(manifest))
        (tmp_path / "timeline.jsonl").write_text(json.dumps(truth) + "\n" + json.dumps(joint) + "\n")
        index = tmp_path / "exposures.jsonl"
        index.write_text(json.dumps(exposure) + "\n")
        row = _native(tmp_path, name, "truth", 2, 1)[1][0]
        assert row["exposure_ns"] == stamp and row["scheduled_ns"] == scheduled
        assert row["gimbals"] == joint["gimbals"] and row["stamp_ns"] != stamp
        index.write_text(json.dumps(dict(exposure, seq=3)) + "\n")
        with pytest.raises(ValueError, match="原始曝光"):
            _native(tmp_path, name, "truth", 2, 1)


def test_two_detectors_pair_only_common_prints_and_measured_line_spans():
    corners = [[10, 10], [20, 10], [20, 20], [10, 20]]
    original = {"detections": {1: corners, 3: corners}, "plate_detections": {7: [50, 70]},
                "segments": [[1, 0, 1, 20]]}
    redraw = {"detections": {1: (np.array(corners) + [3, 4]).tolist(), 4: corners},
              "plate_detections": {7: [50, 74]}, "segments": [[2, 20, 2, 0]]}
    delta = _image_difference(original, redraw)
    assert delta["tag_px"] == 5. and delta["panel_px"] == 4.
    assert delta["tag_ids"] == [1] and delta["panel_ids"] == [7]
    assert delta["lateral_px"] == 1. and delta["angle_deg"] == pytest.approx(0.)
    absent = _image_difference(original, {"detections": {4: corners}})
    assert absent["tag_ids"] == [] and absent["panel_ids"] == []
    assert all(absent[k] is None for k in ("tag_px", "panel_px", "lateral_px", "angle_deg"))


def test_offline_redraw_dispatch_unauthorized_images_never_enter_backend(tmp_path, monkeypatch):
    """Only a validated original reaches the down-facing renderer. Camera and UE clocks stay separate."""
    from types import SimpleNamespace

    from visual_simulation.camera import Renderer, image_camera, load_camera
    from visual_simulation.twin import video, video_ue

    scene = load_scene("strawberry_fuyang")
    lens = image_camera(load_camera(), {"rectify": True, "residual_px": 0})
    pose = [0, 0, 1.25, 0, 0, 0]
    jpeg = Renderer(scene, lens).jpeg(pose)
    source = tmp_path / "run"
    output = tmp_path / "redraw"
    seen = []

    class Captured:
        def __init__(self, scene, sensor, folder, dual):
            self.factory = SimpleNamespace(motion=None)
            self.gpu_times = {}
            self.folder = folder

        def prepare(self):
            return "test"

        def expose(self, number, body, t):
            seen.append((number, body, t))
            return jpeg

        def close(self):
            (self.folder / "delivery.csv").write_text(
                "sensor,frame,t,request_s,done_s\ndown,1,.1,3.1,3.2\n"
            )

    monkeypatch.setattr(video_ue, "Downcam", Captured)
    monkeypatch.setattr(video_ue, "Backend", None)
    monkeypatch.setattr(video, "LOCAL", tmp_path)
    with reserve([(tmp_path, 2_000_000)]):
        source.mkdir()
        (source / "frame.jpeg").write_bytes(jpeg)
        base = {"stream": "frames", "t": .1, "path": "frame.jpeg", "sha256": sha256(source / "frame.jpeg")}
        records = [{"stream": "ekf", "pose": pose, "t": .1, "stamp_ns": 1},
                   dict(base, frame=7, sample_ns=1), dict(base, frame=8, arrival_ns=1)]
        m = {"schema": 1, "mode": "sitl", "status": "complete", "scene": scene, "image_camera": lens,
             "experiment": {"video": {"backend": "ue"}}}
        (source / "manifest.json").write_text(json.dumps(m))
        (source / "timeline.jsonl").write_text("".join(json.dumps(r) + "\n" for r in records))
        (source / "delivery.csv").write_text("sensor,frame,t,request_s,done_s\ndown,7,.1,1.2,1.3\n")
        report = video._analyze(source, output, camera="down", pose="ekf", start=0, count=2,
                                step_ns=1000, renderer=video_ue.Redraw)
        assert seen == [(1, pose, .1)] and report["redraw"]["verified"] == 1
        with (output / "pairs.csv").open() as stream:
            recorded, gap = list(csv.DictReader(stream))
        assert recorded["ue_done_s"] == "1.3" and recorded["redraw_done_s"] == "3.2"
        assert (output / recorded["redraw_path"]).read_bytes() == jpeg
        assert recorded["redraw_line_status"] == recorded["line_status"]
        assert recorded["pair_tag_px"] and float(recorded["pair_tag_px"]) == pytest.approx(0.)
        assert report["metrics"]["pair_tag_px"]["samples"] == 1
        assert not gap["redraw_line_status"] and not gap["pair_tag_px"]
        assert gap["reason"] == "missing_exposure" and not gap["redraw_path"]


def test_v2_redraw_uses_measured_pose_and_relative_integer_exposure(tmp_path, monkeypatch):
    """No network or viewer. Validate the V2 event and reject a mismatched native receipt."""
    from concurrent.futures import Future
    from types import SimpleNamespace

    import cv2 as cv

    from visual_simulation.twin import video_ue

    name = "gimbal_left"
    rig = CameraRig("04", [name])
    scene = load_scene("strawberry_fuyang")
    meta = {"camera_id": name, "clocks": {}}
    optics = Optics(meta, scene, rig, None)
    lens = rig.cameras[name]
    image = np.zeros((lens["height"], lens["width"], 3), np.uint8)
    jpeg = cv.imencode(".jpeg", image)[1].tobytes()
    events = []

    class Captured:
        def __init__(self, scene, snapshot, names, output, session):
            assert names == [name] and snapshot["rig_hash"] == rig.rig_hash
            self.motion = None
            self.mux = SimpleNamespace(statistics=lambda: {
                "received": {name: len(events)}, "outstanding": 0,
                "required_errors": {}, "optional_errors": {}, "session_errors": {},
            })

        def prepare(self):
            return "test"

        def submit(self, number, pose, t, drive, captures, gyro, *, gimbals):
            assert gimbals == {"gimbal2": [0., 0., .2]}
            events.extend(captures)
            future = Future()
            future.set_result((jpeg, {}))
            return {name: future}

        def close(self):
            pass

    monkeypatch.setattr(video_ue, "Backend", Captured)
    monkeypatch.setattr(video_ue, "Downcam", None)
    with reserve([(tmp_path, 1_000_000)]):
        redraw = video_ue.Redraw(tmp_path / "external.json", tmp_path, scene, rig, meta)
        for seq in (10, 11):
            row = {"seq": seq, "gimbal_source": "encoder", "gimbals": {"gimbal2": [0., 0., .2]}}
            match = {"pose": [-.1, 0, 1.25, 0, 0, 0], "query_ns": 1_800_000_000_000_000_001 + seq}
            result, _ = optics.compare(image.copy(), row, match, redraw)
            assert result["T_world_camera"] == events[-1]["T_world_camera"]
        redraw.close()
        assert [e["exposure_ns"] for e in events] == [0, 1]
        (redraw.folder / "captures.csv").write_text(
            "session_id,rig_hash,camera_id,seq,frame,exposure_ns,request_s,done_s\n"
            f"wrong,{rig.rig_hash},{name},1,1,0,2,3\n"
        )
        with pytest.raises(ValueError, match="错路"):
            redraw.verify([{"seq": 10, "reason": ""}, {"seq": 11, "reason": ""}])


def test_ue_installation_environment_is_private_to_child(tmp_path, monkeypatch):
    """No process is started by this test, including when unrelated UE overrides are set."""
    import os
    from types import SimpleNamespace

    from visual_simulation.twin import video_ue

    monkeypatch.setenv("VISUAL_SIM_UE", "original")
    options = {"VISUAL_SIM_UE": "verified", "VISUAL_SIM_UE_DATA": "bundle"}
    monkeypatch.setattr(video_ue, "installed_sensor", lambda _: options)

    def run(args, **kw):
        assert os.environ["VISUAL_SIM_UE"] == "original"
        assert all(kw["env"][key] == expected for key, expected in options.items())
        assert args[3] == "visual_simulation.twin.video_ue"
        assert json.loads(args[4])["count"] == 2
        return SimpleNamespace(returncode=0, stderr="")

    monkeypatch.setattr(video_ue.subprocess, "run", run)
    with reserve([(tmp_path, 8192)]):
        index = tmp_path / "video.json"
        index.write_text(json.dumps({"scene": {"world": {"crop": {"site": "fuyang"}}}}))
        (tmp_path / "summary.json").write_text('{"verified":2}')
        assert video_ue.isolated(index, tmp_path, count=2)["verified"] == 2
        assert os.environ["VISUAL_SIM_UE"] == "original"


def test_archive_clock_holes_keep_the_originals_without_inventing_exposure(tmp_path, monkeypatch):
    import cv2 as cv

    from visual_simulation.twin import video

    monkeypatch.setattr(video, "LOCAL", tmp_path)
    with reserve([(tmp_path, 64_000)]):
        index = tmp_path / "frames.csv"
        data = cv.imencode(".jpeg", np.zeros((120, 160, 3), np.uint8))[1].tobytes()
        (tmp_path / "flight.mjpeg").write_bytes(data * 2)
        index.write_text("sequence,stamp_ns,mono_ns,offset,bytes\n"
                         f"10,172,70,0,{len(data)}\n11,,,{len(data)},{len(data)}\n")
        out = tmp_path / "out"
        result = video.analyze(index, out)
        assert result["rejected"] == {"missing_exposure": 2}
        assert len(list(out.glob("pair-*.jpg"))) == 2
        assert "时间不连续" in (out / "index.html").read_text()
