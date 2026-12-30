"""Streaming records, metrics, directed alignment and offline CLI smoke tests."""

import json
import os
import stat
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from visual_simulation.__main__ import _batch, run_experiment
from visual_simulation.camera import load_camera
from visual_simulation.comparison import _fingerprint, _verdict
from visual_simulation.experiment import load_experiment
from visual_simulation.metrics import aligned_time, evaluate, export, series, truth_xy
from visual_simulation.recording import (
    ROOT,
    Recorder,
    Recording,
    iter_streams,
    output_directory,
    write_json,
)
from visual_simulation.scene import load_scene


def _recorder(path):
    profile = load_camera("standard")
    return Recorder(path, load_scene("broken"), profile, profile, load_experiment(), 42, "sample")


def _archive_mount(monkeypatch, archive, *, mounted=True, separate=True):
    """Model the two mount checks independently without changing the host filesystem."""
    original = Path.stat

    def fake_stat(path, **kwargs):
        info = original(path, **kwargs)
        if path != archive or not separate:
            return info
        fields = list(info)
        fields[stat.ST_DEV] += 1
        return os.stat_result(fields)

    monkeypatch.setattr(Path, "stat", fake_stat)
    monkeypatch.setattr(os.path, "ismount", lambda path: mounted and path == archive)


def test_rig_archive_mount_rechecked_before_recording(tmp_path, monkeypatch):
    archive = tmp_path / "rig_frames"
    archive.mkdir()
    _archive_mount(monkeypatch, archive)
    cfg = {"camera_rig": "04", "video": {"backend": "egl"}}

    def launch(spec, *, batch=None):
        assert batch is None
        # An unexpected writer arrived after CLI validation, before the worker opened the recording.
        (archive / "prior").write_bytes(b"keep")
        Recorder(**spec)

    # The fake worker only writes a recording, so it needs neither a local overlay nor EGL.
    monkeypatch.setattr("visual_simulation.__main__.resources", lambda _: [])
    monkeypatch.setattr("visual_simulation.sitl.isolation.launch", launch)
    with pytest.raises(FileExistsError, match="记录目录非空"):
        run_experiment("sitl", "factory", "refresh", cfg, tmp_path, 42)
    assert list(tmp_path.iterdir()) == [archive] and (archive / "prior").read_bytes() == b"keep"
    (archive / "prior").unlink()
    rec = Recorder(tmp_path, load_scene("broken"), {}, {}, load_experiment(cfg), 42, "sitl")
    rec.close("complete")
    assert (tmp_path / "manifest.json").is_file() and not any(archive.iterdir())


@pytest.mark.parametrize("case", ["unmounted", "same_device", "file", "link", "alias", "wrong_name", "extra",
                                  "sample", "flight", "single"])
def test_rig_archive_mount_rejects_other_outputs(tmp_path, monkeypatch, case):
    folder = tmp_path / "output"
    folder.mkdir()
    archive = folder / ("Rig_frames" if case == "wrong_name" else "rig_frames")
    if case == "link":
        (tmp_path / "empty").mkdir()
        archive.symlink_to(tmp_path / "empty")
    elif case == "file":
        archive.touch()
    else:
        archive.mkdir()
    if case == "extra":
        (folder / ".hidden").touch()
    if case == "alias":
        (tmp_path / "alias").symlink_to(folder)
        folder = tmp_path / "alias"
    _archive_mount(monkeypatch, archive, mounted=case != "unmounted", separate=case != "same_device")
    mode = case if case in ("sample", "flight") else "sitl"
    with pytest.raises(FileExistsError, match="实验目录非空"):
        output_directory(folder, mode, {} if case == "single" else {"camera_rig": "04"})


def test_navigation_archive_requires_a_distinct_empty_mount(tmp_path, monkeypatch):
    """The navigation and auxiliary mounts may share storage but never the same directory."""
    down, side = tmp_path / "frames", tmp_path / "rig_frames"
    down.mkdir()
    config = {"camera_rig": "04", "video": {"backend": "egl"}}
    _archive_mount(monkeypatch, down)
    with pytest.raises(FileExistsError):
        output_directory(tmp_path, "sitl", config)
    side.mkdir()
    _archive_mount(monkeypatch, side)
    # The two directories still need independent mounts.
    with pytest.raises(FileExistsError):
        output_directory(tmp_path, "sitl", config)
    monkeypatch.setattr(os.path, "ismount", lambda path: path in (down, side))
    assert output_directory(tmp_path, "sitl", config) == tmp_path
    with monkeypatch.context() as patch:
        real_stat = Path.stat

        def aliased(path, **kwargs):
            return real_stat(side if path == down else path, **kwargs)

        patch.setattr(Path, "stat", aliased)
        with pytest.raises(FileExistsError):
            output_directory(tmp_path, "sitl", config)
    (down / "prior").write_bytes(b"keep")
    with pytest.raises(FileExistsError):
        Recorder(tmp_path, load_scene("broken"), {}, {}, load_experiment(config), 42, "sitl")
    assert (down / "prior").read_bytes() == b"keep"
    (down / "prior").unlink()
    rec = Recorder(tmp_path, load_scene("broken"), {}, {}, load_experiment(config), 42, "sitl")
    rec.close("complete")
    assert not any(down.iterdir()) and not any(side.iterdir())


def test_incremental_reader_ties_incomplete_and_invalid_rows(tmp_path):
    rec = _recorder(tmp_path)
    rec.append("s", 0.2, key="last")
    reader = Recording(tmp_path / "manifest.json")
    rec.append("s", 0.1, key="early")
    rec.append("s", 0.2, key="replacement")
    rec.append("s", 0.3, valid=False)
    rec.close("complete")
    timeline = tmp_path / "timeline.jsonl"
    with timeline.open("ab") as out:
        out.write(b'{"stream":"s","t":0.4')
        out.flush()
        reader.refresh()
        assert len(reader.streams["s"]) == 4
        assert reader.at("s", 0.05) is None
        assert reader.at("s", 0.1)["key"] == "early"
        assert reader.at("s", 0.2)["key"] == "replacement"
        assert reader.at("s", 0.35) is None
        out.write(b"}\n")
    reader.refresh().refresh()
    assert len(reader.streams["s"]) == 5 and reader.at("s", 0.4) == {"t": 0.4}
    assert reader.at("s", 2) is None
    assert reader.manifest["status"] == "complete"
    write_json(tmp_path / "manifest.json", {"schema": 999})
    with pytest.raises(ValueError, match="版本"):
        Recording(tmp_path)


def test_selected_streams_keep_file_order_and_skip_partial_tail(tmp_path):
    timeline = tmp_path / "timeline.jsonl"
    timeline.write_text('{"stream":"raw_held","t":1}\n{"stream":"raw","t":0.2}\n'
                        '{"t":0.1, "stream": "raw"}\n{"stream":"raw","t":0.3')
    assert list(iter_streams(tmp_path, {"raw"})) == [
        {"stream": "raw", "t": 0.2}, {"stream": "raw", "t": 0.1}]
    assert list(iter_streams(timeline, {"raw_held"})) == [{"stream": "raw_held", "t": 1}]


def test_compact_sitl_metrics_preserve_exact_stamps_invalid_rows_and_all_samples(tmp_path):
    profile = load_camera("standard")
    rec = Recorder(tmp_path, load_scene("standard"), profile, profile, load_experiment("single"), 7, "sitl")
    rec.event("session", "new", t=0, valid=False)
    rec.event("leg", "first", t=0, waypoint=0)
    for i in (0, 2, 1, 3):
        t = i * 0.01
        stamp = rec.started_ns + i * 10_000_000 + 1
        xy = [t, -t, 1.25]
        angles = [0.0, 0.0, -0.3 * t]
        clock = {"stamp_ns": stamp, "arrival_ns": stamp + 119}
        obs = dict(**clock, pose=xy + angles)
        moving = dict(**obs, velocity=[1, -1, 0], gyro=[0, 0, -0.3])
        rec.append("truth", t, **moving, source_s=t, monotonic_ns=stamp + 11)
        rec.append("raw", t, **moving, valid=True, bias=[t, 0, 0], published_ns=stamp + 128)
        rec.append("corrected", t, **moving)
        rec.append("extnav", t, **obs)
        rec.append("ekf", t, **obs)
        rec.append("reference", t, **obs, waypoint=0, seq=i, calibration=False)
        rec.append("control", t, **clock, position=xy, attitude=angles, monotonic_s=t, dt_s=0.01, pose_age_s=t,
                   thrust=0.3, roll=0.2, pitch=0.1, yaw=0.4, velocity=[1, -1, 0], dob=[0, 0, 0])
        rec.append("drive", t, pose=xy + angles)
    rec.append("raw", 0.015, stamp_ns=rec.started_ns + 15_000_000, valid=False)
    rec.event("leg", "second", t=0.031, waypoint=1)
    rec.append("frames", 0.03, frame=1, stamp_ns=stamp + 1, sample_ns=stamp, render_s=0.02, latency_s=0.025,
               physics_ms=2., physics_cpu_ms=1.5, ue_pack_ms=1., ue_roundtrip_ms=16.,
               fdm_arrival_ns=stamp, queued_ns=stamp + 500_000,
               received_ns=stamp + 20_000_000, validated_ns=stamp + 23_000_000)
    rec.append("matches", 0.03, job="a", image_stamp_ns=stamp + 1, source="header", match_ms=1e-6)
    rec.close("complete")
    compact, full = Recording(tmp_path, metrics_only=True), Recording(tmp_path)
    assert "drive" not in compact.streams and len(full.streams["drive"]) == 4
    assert compact.at("truth", 0.03)["stamp_ns"] == stamp
    assert compact.at("raw", 0.015) is None
    summary = evaluate(compact)
    assert summary == evaluate(full)
    camera = summary["camera"]
    assert camera["fdm_to_queue_ms"]["median"] == .5 and camera["validation_ms"]["max"] == 3.
    assert camera["ue_roundtrip_ms"]["p95"] == 16. and camera["ue_pack_cpu_ms"] is None
    assert camera["physics_cpu_ms"]["median"] == 1.5 and camera["physics_ms"]["median"] == 2.
    assert series(compact) == series(full)
    export(compact, tmp_path / "analysis")
    assert json.loads((tmp_path / "analysis/metrics.json").read_text()) == summary
    assert summary["synchronization"]["unresolved"] == 0
    assert summary["errors"]["raw"]["xy_m"]["samples"] == 4
    assert summary["invariants"]["corrected"]["matched"] == 4
    assert summary["control"]["controller_period_ms"]["p99"] == 10.0


def test_truth_interpolation_gaps_angles_and_cross_track_toggle(tmp_path):
    rec = _recorder(tmp_path)
    for t, x, yaw in [(0, 0, 179), (0.02, 2, -179), (0.2, 3, 0)]:
        rec.append("truth", t, pose=[x, 0.5, 1, 0, 0, np.deg2rad(yaw)])
        rec.append("reference", t, pose=[x, 0, 1, 0, 0, 0], waypoint=1)
    # A missing stretch of truth must not be scored using stale physical position.
    rec.append("reference", 0.1, pose=[2, 0, 1, 0, 0, 0], waypoint=1)
    for t in (0.01, 0.1, 0.3):
        rec.append("raw", t, pose=[0.915, 0.5315, 0.94, 0, 0, np.pi])
    rec.append("raw", 0.2, valid=False)
    rec.close("complete")
    r = Recording(tmp_path)
    assert truth_xy(r, 0.01) == pytest.approx([1, 0.5])
    assert truth_xy(r, 0.1) is None and truth_xy(r, 0.3) is None and truth_xy(r, -0.01) is None
    curves = series(r)
    assert curves["local_xy"][0][1] == pytest.approx(0)
    assert curves["raw_yaw"][0][1] == pytest.approx(0)
    assert all(e is None for _, e in curves["raw_xy"][1:])
    original = evaluate(r)
    assert original["errors"]["ekf"]["xy_m"] is None and "cross_track" not in original
    r.manifest["experiment"]["metrics"] = ["cross_track"]
    assert evaluate(r)["cross_track"] == {"samples": 3, "p95_m": 0.5}
    assert evaluate(Recording(tmp_path)) == original
    export(r, tmp_path / "data")
    assert json.loads((tmp_path / "data/metrics.json").read_text()) == evaluate(r)
    assert all(
        (tmp_path / "data" / name).is_file() for name in ("series.csv", "trajectories.csv", "events.csv")
    )


def test_time_and_progress_alignment_respects_return_and_bounds(tmp_path):
    for name, speed in [("A", 1), ("B", 2)]:
        rec = _recorder(tmp_path / name)
        for leg, t in [(1, 1), (2, 4)]:
            for p in [0, 0.25, 0.75, 1]:
                rec.append("reference", speed * (t + p), waypoint=leg, progress=p)
                rec.append("truth", speed * (t + p))
        rec.close("complete")
    a, b = Recording(tmp_path / "A"), Recording(tmp_path / "B")
    assert aligned_time(a, b, 1.25) is None
    assert aligned_time(a, b, 4.25) == 4.25
    assert aligned_time(a, b, 4.25, True) == 8.5
    assert aligned_time(a, b, 1.75, True) == 3.5
    a.streams["reference"][1]["progress"] = 0.5
    assert aligned_time(a, b, 1.25, True) == 3
    a.manifest["scene"]["waypoints"][1]["x"] = -13
    assert aligned_time(a, b, 4.25, True) is None


def test_progress_uses_each_submitted_route_and_its_execution_order(tmp_path):
    outbound = [{"x": x, "y": 0, "z": 1.25} for x in (0, 4)]
    inbound = list(reversed(outbound))
    for name, speed, first_ticket in (("a", 1, 3), ("b", 2, 9)):
        rec = _recorder(tmp_path / name)
        for n, points in enumerate((outbound, inbound, outbound)):
            rec.event("submitted", "route", t=10 * n * speed, points=points, ticket=first_ticket + n)
            for p in (0, 0.5, 1):
                rec.append("reference", (10 * n + p) * speed, waypoint=1, progress=p)
        rec.close("complete")
    a, b = Recording(tmp_path / "a"), Recording(tmp_path / "b")
    assert aligned_time(a, b, 10.5, True) == 21
    assert aligned_time(a, b, 20.5, True) == 41
    b.streams["events"][1]["points"].reverse()
    assert aligned_time(a, b, 10.5, True) is None
    b.streams["events"].pop()
    b.streams["reference"] = b.streams["reference"][:-3]
    assert aligned_time(a, b, 20.5, True) is None


def test_sub_resolution_repeat_spread_and_unmatched_route():
    rows = [
        {
            "endpoint_xy_m": end,
            "xy_budget_m": 0.005,
            "hold_peak_xy_m": peak,
            "hold_peak_yaw_deg": yaw,
            "angle_budget_deg": 0.11,
        }
        for end, peak, yaw in (
            (0.2, 0.005, 0.005),
            (0.196, 0.003, 0.006),
            (0.188, 0.03, 0.008),
            (0.02, 0.1, 0.8),
            (0.04, 0.2, 0.9),
        )
    ]
    _verdict(rows, ["a", "a", "b", "c", "d"], [1, 1, 1, 1, 2])
    assert rows[2]["discrimination_m"] == pytest.approx(0.014)
    assert rows[2]["judgement"] == "无法判定"
    assert rows[2]["hold_xy_judgement"] == "悬停峰值位移增大"
    assert rows[2]["hold_yaw_judgement"] == "无法判定"
    assert rows[3]["judgement"] == "终点误差减小" and rows[4]["judgement"] == "无法判定"


def test_repeat_uses_resolved_calibration_and_texture_content(tmp_path):
    rec = _recorder(tmp_path)
    rec.close("complete")
    original = Recording(tmp_path).manifest
    original["scene"]["background"]["texture"] = "old.png"
    original["assets"] = {"old.png": "same-content"}
    repeat = json.loads(json.dumps(original))
    repeat["experiment"]["calibration"] = str(tmp_path / "calibration.yaml")
    repeat["scene"]["background"]["texture"] = "moved.png"
    repeat["assets"] = {"moved.png": "same-content"}
    assert _fingerprint(original) == _fingerprint(repeat)
    assert repeat["scene"]["background"]["texture"] == "moved.png"
    repeat["assets"]["moved.png"] = "changed-content"
    assert _fingerprint(original) != _fingerprint(repeat)
    repeat["assets"]["moved.png"] = "same-content"
    repeat["calibration"]["K"][0][0] += 1
    assert _fingerprint(original) != _fingerprint(repeat)


def test_batch_resume_requires_unchanged_plan_and_completed_cases(tmp_path):
    plan = tmp_path / "plan.yaml"
    cases = {
        "defaults": {
            "camera": "standard",
            "experiment": {"sample": {"hold_s": 0.01, "pose": [0, 0, 1.5, 0, 0, 0]}},
        },
        "cases": [{"name": "first"}, {"name": "second"}],
    }
    plan.write_text(yaml.safe_dump(cases))
    output = tmp_path / "batch"
    assert _batch(plan, output) == 0
    manifest = output / "first/manifest.json"
    before = manifest.read_bytes()
    assert _batch(plan, output, True) == 0 and manifest.read_bytes() == before
    cases["defaults"]["seed"] = 123
    plan.write_text(yaml.safe_dump(cases))
    with pytest.raises(ValueError, match="计划"):
        _batch(plan, output, True)
    del cases["defaults"]["seed"]
    plan.write_text(yaml.safe_dump(cases))
    write_json(manifest, {"status": "cancelled"})
    with pytest.raises(ValueError, match="未完成"):
        _batch(plan, output, True)


def test_clean_process_offline_core_without_private_inputs(tmp_path):
    """No sourced overlays, display, user profiles, live services or aircraft data."""
    code = """
import sys
from visual_simulation.__main__ import main
from visual_simulation.ue.StrawberrySim.Source import storage_guard
from visual_simulation.recording import Recording
from visual_simulation.metrics import evaluate
from pathlib import Path
import json
base = Path(sys.argv[1])
storage_guard.LOCAL = base
storage_guard.DB = base / "test.sqlite3"
folder = base/'sample'
assert main(['run', '--camera', 'standard', '--scene', 'broken', '--output', str(folder)]) == 0
assert main(['replay', '--record', str(folder), '--output', str(base/'observations.jsonl')]) == 0
assert main(['export', '--record', str(folder), '--output', str(base/'export')]) == 0
assert main(['variants','--seed','5','6','--output',str(base/'variants')]) == 0
r = Recording(folder)
assert r.manifest['assets'] == {}
assert json.loads((base/'export/metrics.json').read_text()) == evaluate(r)
assert not set(sys.modules).intersection({'rclpy','pymavlink','PySide6','matplotlib','av','correction_service'})
"""
    subprocess.run(
        [sys.executable, "-c", code, str(tmp_path)],
        check=True,
        cwd=ROOT,
        env={"PATH": "/usr/bin:/bin", "LANG": "C.UTF-8", "HOME": str(tmp_path)},
    )
    assert (tmp_path / "observations.jsonl").stat().st_size > 0
    assert (
        load_scene(tmp_path / "variants/5.yaml")["lines"] != load_scene(tmp_path / "variants/6.yaml")["lines"]
    )
