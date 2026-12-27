"""Sensor injection, delivery order, deployment boundaries and reproducibility."""

import json
from math import pi, radians

import numpy as np
import pytest
import yaml

from visual_simulation.__main__ import run_experiment
from visual_simulation.camera import load_camera
from visual_simulation.camera_rig import editable_rig, load_rig, save_rig
from visual_simulation.example import replay
from visual_simulation.experiment import (
    inspection04_imaging,
    load_experiment,
    rig_differences,
)
from visual_simulation.frames import inputs, read_results
from visual_simulation.recording import Recording
from visual_simulation.scene import load_scene
from visual_simulation.sensors import Exposures, Odin


@pytest.mark.parametrize(
    "value",
    [
        {"video": {"fps": 0}},
        {"video": {"rectify": "false"}},
        {"video": {"residual_px": -0.1}},
        {"video": {"residual_px": np.nan}},
        {"video": {"fps_changes": [[2, 5], [1, 10]]}},
        {"odin": {"outages": [[1, 1]]}},
        {"odin": {"jumps": [[1, 1]]}},
        {"odin": {"noise": [0, 0, -1]}},
        {"odin": {"bias": [0, 0, np.nan]}},
        {"shove": [1, 0.1, 0.1]},
        {"metrics": ["unknown"]},
        {"correction": "unknown"},
        {"odin": {"wave": {"period_s": 0, "amplitude": [1, 0, 0]}}},
    ],
)
def test_invalid_experiment(value):
    with pytest.raises(ValueError):
        load_experiment(value)


def test_backend_change_matches_standard_mission_and_manual_imaging():
    egl = load_experiment("inspection04")
    ue = load_experiment("inspection04-ue")
    assert egl["rig_retention"] == ue["rig_retention"] == "checkpoints"
    assert load_experiment("inspection04", backend="ue") == load_experiment(egl, backend="ue") == ue
    assert load_experiment("inspection04-ue", backend="egl") == load_experiment(ue, backend="egl") == egl
    for backend, preset in (("egl", egl), ("ue", ue)):
        manual = load_experiment(inspection04_imaging(backend))
        assert manual["rig_retention"] == "full"
        assert not manual["inspection"] and not rig_differences(preset)
        assert manual["video"] == preset["video"] and manual["camera_rig"] == preset["camera_rig"]


def test_daily_retention_keeps_explicit_choices_and_legacy_snapshots(tmp_path):
    daily = load_experiment("inspection04")
    full = load_experiment("inspection04", rig_retention="full")
    assert full == dict(daily, rig_retention="full")
    assert load_experiment({"base": "inspection04", "rig_retention": "events"}) == dict(daily, rig_retention="events")
    assert load_experiment({"base": "inspection04", "inspection": False})["rig_retention"] == "full"
    assert load_experiment({k: v for k, v in daily.items() if k != "rig_retention"}) == full
    (tmp_path / "manifest.json").write_text("{}")
    profile = tmp_path / "experiment.yaml"
    profile.write_text("base: inspection04\n")
    assert load_experiment(profile) == full


def test_comparison_and_frozen_mount_are_explicit_and_not_replaced(tmp_path):
    comparison = load_experiment("inspection04", backend="ue", camera_rig="04")
    assert comparison["camera_rig"] == load_rig("04")
    assert "8333.333 µs，标准 2564.884 µs" in " ".join(rig_differences(comparison))
    assert "MegaLights 关闭" in " ".join(rig_differences(comparison))
    full_grid = load_experiment(comparison)
    full_grid["video"]["ue_mega"] = 0
    assert "MegaLights 0" in " ".join(rig_differences(full_grid))
    assert load_experiment(comparison, backend="ue") == comparison
    draft = editable_rig("04-ue")
    draft["mounts"][0]["T_parent_mount"][0][3] += .002
    edited = save_rig(draft, tmp_path / "rig.json")
    previous = load_experiment("inspection04-ue", camera_rig=tmp_path / "rig.json")
    switched = load_experiment(previous, backend="egl")
    assert previous["camera_rig"] == switched["camera_rig"] == edited
    assert "ue_mega" not in switched["video"]
    assert "belly · body ΔXYZ (2, 0, 0) mm" in " ".join(rig_differences(switched))
    assert "2564.884 µs，标准 8333.333 µs" in " ".join(rig_differences(switched))
    previous["camera_rig"]["instances"][0]["exposure_us"] = 4000
    with pytest.raises(ValueError, match="resolved|rig_hash"):
        load_experiment(previous, backend="egl")


def test_odin_turn_distance_time_jump_wave_and_outage():
    settings = {
        "bias": [0.02, 0.04, 1],
        "drift_s": [0.001, 0.002, 0.1],
        "drift_m": [0.01, -0.01, 0.2],
        "turn_rad": [0, 0.01, 0.5],
        "outages": [[0.5, 1.0]],
        "jumps": [[1, 0.1, 0.2, -3]],
        "wave": {"amplitude": [0.02, 0.03, 2], "period_s": 4},
    }
    sensor = Odin(load_experiment({"odin": settings}), 42)
    initial = [0, 0, 1.5, 0.1, -0.1, radians(179)]
    raw, data = sensor.sample(0, initial, [0, 0, 0])
    assert data["bias"] == pytest.approx([0.02, 0.04, radians(1)])
    assert raw["pose"] == pytest.approx([-0.065, 0.0715, 1.44, 0.1, -0.1, -pi])
    assert sensor.sample(0.5, [3, 0, 1, 0, 0, radians(-179)], [0] * 3) is None
    end = [3, 4, 1.5, 0, 0, radians(-175)]
    raw, data = sensor.sample(1, end, [1, 0, 0], [0.1, 0.2, 0.3])
    assert data["distance_m"] == pytest.approx(7)
    assert data["accumulated_turn_rad"] == pytest.approx(radians(6))
    assert data["bias"] == pytest.approx([0.211, 0.202 + 0.01 * radians(6), radians(1.5 + 0.5 * radians(6))])
    assert raw["gyro"] == [0.1, 0.2, 0.3]
    assert end == [3, 4, 1.5, 0, 0, radians(-175)]
    assert initial == [0, 0, 1.5, 0.1, -0.1, radians(179)]


def test_fps_changes_no_backfill_and_randomness():
    options = load_experiment(
        {
            "video": {"fps": 10, "fps_changes": [[0.5, 20]], "delay_s": 0.02, "jitter_s": 0.01, "drop": 0.4},
            "odin": {"noise": [0.01, 0.01, 0.1]},
        }
    )

    def sequence(seed):
        odin, camera = Odin(options, seed), Exposures(options["video"], seed)
        samples = [odin.sample(t, [0] * 6, [0] * 3) for t in range(6)]
        return samples, [camera.due(t) for t in [0, 0.05, 0.31, 0.5, 0.55, 0.6]]

    samples, frames = sequence(42)
    assert frames[1] is None and frames[2]["missed"] == 2 and frames[-1]["frame"] == 7
    assert frames[3]["fps"] == 20
    assert all(0.01 <= f["delay_s"] <= 0.03 for f in frames if f)
    assert (samples, frames) == sequence(42) and samples != sequence(43)[0]
    assert len({f["lost"] for f in frames if f}) == 2


def test_same_physical_frame_with_independent_odin_and_calibration(tmp_path):
    scene = load_scene("standard")
    scene["configured_tags"] = [{"id": 0, "size": 0.15, "x": -0.1, "y": 0}]
    calibration = load_camera("standard")
    calibration["K"][0][0] = 704
    base = {
        "sample": {"pose": [0, 0, 1.5, 0.01, -0.02, -0.1], "hold_s": 0.32},
        "video": {"effects": {"noise_std": 1, "jpeg_quality": 90}},
    }
    variant = dict(base, odin={"bias": [0.12, 0.20, -3]}, calibration=calibration)
    for name, settings in [("control", base), ("variant", variant)]:
        assert run_experiment("sample", scene, "standard", settings, tmp_path / name, 42) == 0
    a, b = [Recording(tmp_path / name) for name in ("control", "variant")]
    for row in a.streams["frames"]:
        assert (a.path / row["path"]).read_bytes() == (b.path / row["path"]).read_bytes()
    frames = list(inputs(b))
    first = frames[0]
    assert first.encoding == "jpeg" and first.clock == "sample" and first.rectified
    assert first.calibration["K"][0][0] == 704 and b.manifest["camera"]["K"][0][0] == 640
    assert first.local_z_m == pytest.approx(1.5) and first.extnav is not None and first.ekf is None
    assert len(first.configured_tags) == 1 and first.configured_tags[0]["x"] == -0.1
    assert not {"annotations", "truth", "scene", "bias", "error", "camera"}.intersection(vars(first))
    assert set(first.raw) == {"stamp_ns", "arrival_ns", "valid", "pose", "velocity", "gyro"}
    first.raw["pose"][0] = 100
    assert next(inputs(b)).raw["pose"][0] == pytest.approx(0.035)
    assert load_scene(b.path / "scene.yaml") == b.manifest["scene"]
    snapshot = load_experiment(b.path / "experiment.yaml")
    assert load_camera(snapshot["calibration"]) == b.manifest["calibration"]
    with pytest.raises(FileExistsError):
        run_experiment("sample", scene, "standard", settings, b.path, 42)


@pytest.mark.parametrize("rectify", [True, False])
def test_lens_output_and_algorithm_calibration_round_trip(tmp_path, rectify):
    opts = {"video": {"rectify": rectify}, "sample": {"pose": [0, 0, 1, 0, 0, 0], "hold_s": .04}}
    run_experiment("sample", "tag13", "refresh", opts, tmp_path, 42)
    rec = Recording(tmp_path)
    first = next(inputs(rec))
    assert first.rectified is rectify
    lens = load_camera("refresh")
    assert first.calibration == load_camera(tmp_path / "calibration.yaml")
    assert first.calibration["D"] == ([0.] * 5 if rectify else lens["D"])
    assert "residual_px" not in first.calibration and first.calibration["K"] == lens["K"]
    assert rec.manifest["camera"] == lens
    if rectify:
        assert rec.manifest["image_camera"]["residual_px"] == pytest.approx(.25)
        assert any(rec.manifest["image_camera"]["D"])
    snapshot = tmp_path / "experiment.yaml"
    assert load_camera(load_experiment(snapshot)["calibration"]) == lens
    if not rectify:
        old = yaml.safe_load(snapshot.read_text())
        del old["video"]["rectify"]
        snapshot.write_text(yaml.safe_dump(old))
        assert not load_experiment(snapshot)["video"]["rectify"]


def test_delivery_match_and_sidecar(tmp_path):
    options = {
        "sample": {"pose": [0, 0, 1.5, 0, 0, 0], "hold_s": 0.51},
        "odin": {"delay_s": 0.03},
        "video": {"fps": 10},
    }
    run_experiment("sample", "standard", "standard", options, tmp_path / "r", 42)
    r = Recording(tmp_path / "r")
    rows = r.streams["frames"]
    assert all(f.reason == "no_synchronized_odometry" for f in inputs(r))
    for row in rows:
        row["arrival_ns"] += 40_000_000
    assert all(f.raw["stamp_ns"] == f.stamp_ns for f in inputs(r))
    # Frame 2 arrives after 3, frame 4 repeats 3, frame 6 is stale.
    rows[1]["arrival_ns"] += 110_000_000
    rows[3]["stamp_ns"] = rows[2]["stamp_ns"]
    rows[-1]["arrival_ns"] += 201_000_000
    r.streams["raw"][40]["valid"] = False
    frames = list(inputs(r))
    assert [f.frame for f in frames] == [1, 3, 5, 6]
    assert frames[2].reason == "no_synchronized_odometry"
    assert frames[-1].reason == "expired_frame" and frames[-1].raw is None
    path = tmp_path / "example.jsonl"
    replay(r, path)
    sidecar = read_results(r, path)
    assert [e["frame"] for e in sidecar] == [1, 3, 5, 6]
    assert sidecar[0]["source_t"] == 0 and sidecar[0]["kind"] == "brightness"
    assert not sidecar[-1]["valid"] and sidecar[-1]["reason"] == "expired_frame"
    with pytest.raises(FileExistsError):
        replay(r, path)
    path.write_text(json.dumps(dict(sidecar[0], stamp_ns=0)))
    with pytest.raises(ValueError, match="时间戳"):
        read_results(r, path)
