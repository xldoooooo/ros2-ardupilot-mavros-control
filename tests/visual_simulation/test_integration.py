"""Cross-session, batch and independent geometry tests. No transport or aircraft required."""

import json
from dataclasses import asdict
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from ground_station_core.models import FlightMode, VehicleSnapshot
from ground_station_core.waypoint_io import load_waypoint_file
from visual_simulation import __main__ as cli
from visual_simulation.camera import load_camera, scene_camera
from visual_simulation.disturbances import Schedule
from visual_simulation.experiment import load_experiment
from visual_simulation.recording import ROOT, write_json
from visual_simulation.scanner import clearance, first_hits, planned_clearance, scan
from visual_simulation.scene import load_scene
from visual_simulation.session import Session, decode_snapshot
from visual_simulation.sitl.station_link import route_rows


def test_inspection_csv_and_camera_distinct_from_estimator():
    scene = load_scene("fuyang")
    points = load_waypoint_file(ROOT / "visual_simulation/scenes/fuyang.csv")
    assert len(points) == 10 and all(p.is_inspection for p in points)
    for item, target in zip(route_rows(points), scene["waypoints"], strict=True):
        assert all(item[k] == v for k, v in target.items())
    assert [p.calibration_tag_id for p in points if p.is_calibration] == [0, 2, 4]
    assert [p.continue_window for p in points[:3]] == [False, True, True]
    scene["configured_tags"][0]["x"] += 1
    assert scene["tags"][0]["x"] == -0.05
    camera = load_camera("refresh")
    scene["world"]["cameras"]["down"]["offset"][0] = 0.3
    assert scene_camera(scene, camera)["T_fcu_camera"][0][3] == 0.3
    assert camera["T_fcu_camera"][0][3] != 0.3


def test_station_draft_is_not_a_command(tmp_path):
    s = Session(tmp_path)
    s.id, s.path, s.draft, s.revision = "session", tmp_path, None, 0
    snapshot = decode_snapshot(json.loads(json.dumps(asdict(VehicleSnapshot()), default=list)))
    assert isinstance(snapshot.active_mode, FlightMode)
    for selected in (1, 1, None):
        s.observe(load_waypoint_file(ROOT / "visual_simulation/scenes/fuyang.csv"), selected, (), {})
    draft = json.loads((tmp_path / "draft.json").read_text())
    assert draft["revision"] == 2 and draft["selected"] is None
    assert not s.worker and not s.number and not s.ready
    with pytest.raises(ValueError, match="未就绪"):
        s.request_land()
    with pytest.raises(ValueError, match="ground_station"):
        Session(tmp_path, experiment={"inspection": True, "correction": "multi"})
    with pytest.raises(ValueError, match="native_planner"):
        load_experiment({"strategy": "avoid"})


def test_first_return_extrinsics_and_registration_are_separate():
    far = {"center": [0, 5, 1], "size": [3, 1, 3]}
    near = {"center": [0, 3, 1], "size": [1, 1, 1]}
    hits = first_hits([0, 0, 1], np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]), [far, near])
    assert hits[0] == 2.5 and np.isinf(hits[1])
    mount = {"offset": [0, 0.2, 0], "rpy_deg": [0, 0, 90], "range_m": 3, "noise_m": 0}
    xyz = scan(
        [0, 0, 1, 0, 0, 0],
        [1, 0, 1, 0, 0, 0],
        np.array([[1.0, 0.0, 0.0]]),
        [near, far],
        mount,
        np.random.default_rng(1),
    )
    np.testing.assert_allclose(xyz, [[1, 2.5, 1]])


def test_center_clear_but_rotor_grazes_between_samples():
    box = {"id": "rail", "center": [0, 0.32, 1], "size": [0.02, 0.08, 0.1]}
    truth = [{"t": t, "pose": [x, 0, 1, 0, 0, 0]} for x, t in ((-1, 0), (1, 1))]
    result = clearance(truth, [box])
    assert result["center_m"] == pytest.approx(0.28)
    assert result["collision"] and result["part"].startswith("rotor")
    assert result["clearance_m"] == pytest.approx(-0.02) and 0 < result["t"] < 1
    segment = {"x": [-1, 2, 0, 0], "y": [0] * 4, "z": [1, 0, 0, 0], "duration": 1}
    plans = [{"ready": True, "sequence": 1, "t": 1.0, "segments": [segment]}]
    assert planned_clearance(plans, [box])["center_m"] == pytest.approx(0.28)
    assert planned_clearance(plans, [dict(box, active_s=[0, 1])]) is None


def test_disturbance_clock_does_not_extend_on_each_tick():
    events = []
    plan = [
        {"action": "odin_freeze", "waypoint": 2, "duration_s": 1},
        {"action": "camera_stop", "event": "start", "duration_s": 0.1},
    ]
    rec = SimpleNamespace(
        manifest={"experiment": load_experiment({"disturbances": plan})},
        event=lambda *a, **kw: events.append((a, kw)),
        stages=set(),
    )
    scheduler = Schedule(rec)
    scheduler.tick(0.1, 0.2, 0)
    assert not scheduler.until
    scheduler.tick(1.0, 2.0, 1)
    scheduler.odin(({"pose": "a"}, {}))
    rec.stages.add("start")
    scheduler.inject("hide_tags", 0.5)
    scheduler.tick(1.25, 2.25, 1)
    assert scheduler.odin(({"pose": "b"}, {}))[0]["pose"] == "a"
    assert set(scheduler.until) == {"hide_tags", "odin_freeze", "camera_stop"}
    scheduler.tick(2.0, 3.0, 1)
    assert not scheduler.until and not scheduler.pending
    assert [kw["replay"]["at_s"] for a, kw in events if a[0] == "manual_injection"] == [1.25]
    with pytest.raises(ValueError, match="之一"):
        load_experiment({"disturbances": [dict(plan[0], at_s=1)]})


def test_batch_checkpoint_navigation_requires_matching_capture_index(tmp_path):
    row = {
        "status": "ok", "camera_id": "down", "seq": 7, "t": 11.25, "exposure_ns": 200, "sample_ns": 301,
        "source_s": 10, "source_ns": 210, "sample_delta_ns": 10, "frame": 82, "session_id": "one", "rig_hash": "rig",
        "path": "frames/0000008.jpeg", "retention": "checkpoints", "jpeg_bytes": 800, "sha256": "f" * 64,
    }
    frame = dict(row, source_frame=82, frame=8)
    (tmp_path / "exposures.jsonl").write_text(json.dumps(row)+"\n")
    summary = {"camera": {"frames": 1}}
    for bad, scope in [(False, "checkpoints"), (True, "checkpoints"), (False, "full")]:
        nav = dict(stream="frames", **frame)
        if bad:
            nav["source_frame"] += 1
        (tmp_path / "timeline.jsonl").write_text(json.dumps(nav, separators=(",", ":"))+"\n")
        issues = cli._missing_evidence(tmp_path, summary, {"rig_retention": scope}, True)
        assert bool(issues) == (bad or scope == "full")


@pytest.mark.parametrize("layer, field, value", [("defaults", "camera_rig", "04"), ("case", "sensors", "all")])
def test_batch_cannot_silently_ignore_a_camera_selection(layer, field, value, tmp_path):
    plan = {"defaults": {"experiment": "inspection04", "backend": "ue"}, "cases": [{"name": "one"}]}
    target = plan["defaults"] if layer == "defaults" else plan["cases"][0]
    target[field] = value
    with pytest.raises(ValueError, match=f"overrides.{field}"):
        list(cli._expand(plan))
    target["overrides"] = {field: target.pop(field)}
    case, = cli._expand(plan)
    experiment = cli._resolve(tmp_path / "plan.yaml", case)[0]["experiment"]
    assert experiment[field] == load_experiment("inspection04")[field]


def test_batch_retention_survives_matrix_expansion_and_backend_change(tmp_path):
    path = tmp_path / "plan.yaml"
    path.write_text("defaults: {mode: sitl, experiment: inspection04, overrides: {rig_retention: events}}\n"
                    "matrix: {backend: [ue, egl], seed: [31, 42]}\ncases: [{name: one}]")
    _, _, cases, _ = cli._batch_plan(path)
    for case in cases:
        values, _, _ = cli._resolve(path, case)
        assert values["experiment"]["rig_retention"] == "events"
    case = {"name": "daily", "experiment": "inspection04", "mode": "sitl"}
    daily = cli._resolve(path, case)
    full = cli._resolve(path, dict(case, rig_retention="full"))
    assert daily[0]["experiment"]["rig_retention"] == "checkpoints"
    assert full[0]["experiment"]["rig_retention"] == "full" and full[2] != daily[2]


def test_batch_retention_has_one_precedence_for_both_spellings(tmp_path):
    plan = {
        "defaults": {"experiment": "inspection04", "overrides": {"rig_retention": "full"}},
        "cases": [
            {"name": "daily", "rig_retention": "checkpoints"},
            {"name": "other", "overrides": {"sensors": "all"}},
            {"name": "vision", "overrides": {"rig_retention": "events"}},
        ],
    }

    def policies():
        return [cli._resolve(tmp_path / "plan.yaml", c)[0]["experiment"]["rig_retention"] for c in cli._expand(plan)]

    assert policies() == ["checkpoints", "full", "events"]
    plan["matrix"] = {"rig_retention": ["events"]}
    assert policies() == ["events"] * 3
    plan["cases"][2]["rig_retention"] = "full"
    with pytest.raises(ValueError, match="不一致"):
        policies()


def test_retention_only_case_keeps_control_overrides(tmp_path):
    plan = {
        "defaults": {"experiment": "inspection04", "overrides": {"strategy": "straight"}},
        "cases": [
            {"name": "top", "rig_retention": "events"},
            {"name": "nested", "overrides": {"rig_retention": "events"}},
            {"name": "clear", "rig_retention": "events", "overrides": {}},
        ],
    }
    cases = [cli._resolve(tmp_path / "plan.yaml", c) for c in cli._expand(plan)]
    assert [v["experiment"]["strategy"] for v, _, _ in cases] == ["straight", "straight", "line"]
    assert cases[0][2] == cases[1][2] != cases[2][2]


def test_relative_experiment_and_retention_file_are_resolved_beside_plan(tmp_path):
    (tmp_path / "rig.yaml").write_text("base: inspection04\n")
    (tmp_path / "keep.yaml").write_text("rig_retention: full\n")
    path = tmp_path / "batch.yaml"
    path.write_text("cases: [{name: trial, experiment: rig.yaml, overrides: keep.yaml}]")
    case, = cli._batch_plan(path)[2]
    assert cli._resolve(path, case)[0]["experiment"]["rig_retention"] == "full"
    with pytest.raises(ValueError, match="rig_retention"):
        cli._resolve(path, dict(case, rig_retention=None))


def test_resume_after_interrupt_keeps_evidence(tmp_path, monkeypatch):
    plan = tmp_path / "plan.yaml"
    output = tmp_path / "out"
    plan.write_text(yaml.safe_dump({"matrix": {"seed": [3, 4]}, "cases": [{"name": "case"}]}))
    seen = []

    def fake(mode, scene, camera, experiment, folder, seed, *, batch):
        assert batch.jobs == 1
        seen.append(seed)
        folder.mkdir()
        status = "cancelled" if len(seen) == 2 else "complete"
        summary = {"status": status, "seed": seed, "mode": mode}
        write_json(folder / "manifest.json", summary)
        write_json(folder / "metrics.json", dict(summary, camera={"frames": 1}))
        (folder / "frames").mkdir()
        (folder / "frames/one.jpeg").write_bytes(b"frame")
        (folder / "timeline.jsonl").write_text('{"stream":"frames","path":"frames/one.jpeg"}\n')
        return 130 if status == "cancelled" else 0

    monkeypatch.setattr(cli, "run_experiment", fake)
    assert cli._batch(plan, output) == 130
    assert cli._batch(plan, output, resume=True) == 0
    assert seen == [3, 4, 4]
    assert (output / "case-seed-4.attempt-2").is_dir()
    assert "cancelled" in (output / "case-seed-4/manifest.json").read_text()
    assert json.loads((output / "summary.json").read_text())["completed"] == 2
    plan.write_text("cases: [{name: changed}]")
    with pytest.raises(ValueError, match="不一致"):
        cli._batch(plan, output, resume=True)


def test_flight_split_requires_independent_arm_intervals(monkeypatch, tmp_path):
    from visual_simulation import fidelity
    from visual_simulation.flight import Flight

    path = tmp_path / "same.BIN"
    path.write_bytes(b"copy")
    other = tmp_path / "other.BIN"
    other.write_bytes(path.read_bytes())
    rows = [
        {"source_us": i * 500000, "pose": [0, 0, z, 0, 0, 0], "velocity": [0] * 3, "lane": 0}
        for i, z in enumerate((0.0, 0.1, 0.5))
    ]
    flights = [Flight(0, 1100000, ekf=rows)]
    monkeypatch.setattr(fidelity, "read_flights", lambda _: flights)
    evidence = fidelity.describe(flights[0])
    assert evidence["rise_10_to_50_cm_s"] == 0.5
    assert evidence["rise_10_to_90_cm_s"] is None and evidence["visp_interval_ms"] is None
    with pytest.raises(ValueError, match="复用"):
        fidelity.review([f"{path}#1"], [f"{other}#1"], [])


def test_recovery_cannot_reuse_delayed_pre_outage_image():
    from visual_simulation.metrics import _camera_recovery

    streams = {
        "events": [{"stage": "disturbance_end", "detail": "camera_stop", "t": 2.0}],
        "results": [{"valid": True, "t": 2.1, "source_t": 0.5}],
    }
    assert not _camera_recovery(streams)[0]["fresh"]
    streams["results"][0]["source_t"] = 2.05
    assert _camera_recovery(streams)[0]["fresh"]


def test_ground_station_refuses_busy_owner_and_reopens_original_window(monkeypatch, tmp_path):
    from tests.support.qt import _close_window, _window
    from visual_simulation import station

    owner, ros = _window(VehicleSnapshot())
    started = []

    def approve(dialog):
        confirm = dialog.findChild(station.QDialogButtonBox).button(station.QDialogButtonBox.StandardButton.Ok)
        confirm.click()
        assert "启动" in confirm.text() and not started and not dialog.result()
        assert owner.isVisible() and owner.isEnabled()
        confirm.click()
        return dialog.result()

    monkeypatch.setattr(station.QDialog, "exec", approve)
    monkeypatch.setattr(station, "resources", lambda _spec, *, manual: [])
    monkeypatch.setattr(station, "ROOT", tmp_path)
    monkeypatch.setattr(station.StationWindow, "_initialize_simulation", lambda w: started.append(w.session))
    try:
        with pytest.raises(ValueError, match="会话"):
            station.choose_session(owner)
        assert owner.isVisible() and not started
        ros.ready = False
        owner.auto_connect_checkbox.setChecked(False)
        station.choose_session(owner)
        child = owner._inspection_window
        assert child.isVisible() and not owner.isEnabled() and len(started) == 1
        assert not child.session.number and not child.session.worker
        assert child._upstream.snapshot().state == "离线仿真"
        assert child._upstream._thread is None and not child._auto_connect_timer.isActive()
        assert owner._upstream.calls[-1] == ("mode", "offline")
        child._on_shutdown_done(child.finalize_process_exit())
        assert owner.isVisible() and owner.isEnabled() and owner._inspection_window is None
        assert owner._upstream.calls[-1] == ("mode", "normal")
        assert not any(name == "stop" for name, _ in owner._upstream.calls)
    finally:
        _close_window(owner)


def test_resume_rejects_missing_delivery_even_when_summary_survives(tmp_path):
    plan = tmp_path / "plan.yaml"
    output = tmp_path / "out"
    plan.write_text("cases: [{name: view, experiment: {sample: {pose: [0,0,1.25,0,0,0], hold_s: 0.1}}}]")
    assert cli._batch(plan, output) == 0
    next((output / "view/frames").iterdir()).unlink()
    with pytest.raises(ValueError, match="证据"):
        cli._batch(plan, output, resume=True)


def test_matrix_inherits_checks_on_run_and_resume(tmp_path):
    plan, output = tmp_path / "plan.yaml", tmp_path / "output"
    plan.write_text(
        "defaults: {mode: sample, check: {fused: 3}}\n"
        "matrix: {seed: [42, 43]}\n"
        "cases: [{name: camera, experiment: {sample: {hold_s: 0.1, pose: [0,0,1.25,0,0,0]}}}]"
    )
    assert cli._batch(plan, output) == 1
    rows = json.loads((output / "batch.json").read_text())
    assert len(rows) == 2 and all(row["unmet"] == {"fused": 3} for row in rows)
    # A prior release could mark a case passed despite missing the default check.
    rows[0]["passed"] = True
    write_json(output / "batch.json", rows)
    with pytest.raises(ValueError, match="证据"):
        cli._batch(plan, output, resume=True)
    plan.write_text("defaults: {expect: failed}\ncases: [{name: missing-cause}]")
    with pytest.raises(ValueError, match="reason"):
        cli._batch(plan, tmp_path / "invalid")


def test_resume_rejects_changed_external_inputs(tmp_path):
    plan = tmp_path / "plan.yaml"
    settings = tmp_path / "params.yaml"
    settings.write_text("sample: {pose: [0, 0, 1, 0, 0, 0]}")
    plan.write_text("cases: [{name: single, experiment: params.yaml}]")
    output = tmp_path / "run"
    assert cli._batch(plan, output) == 0
    settings.write_text("sample: {pose: [0, 0, 2, 0, 0, 0]}")
    for preflight in (True, False):
        with pytest.raises(ValueError, match="不一致"):
            cli._batch(plan, output, resume=True, preflight=preflight)
