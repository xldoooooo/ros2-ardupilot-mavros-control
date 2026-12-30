"""Lightweight offline report and batch evidence regression checks."""

import json
from pathlib import Path

import pytest

from visual_simulation.__main__ import _batch, _expand, _resolve
from visual_simulation.campaign import GROUPS, plan
from visual_simulation.report import generate
from visual_simulation.scene import load_scene


def test_campaign_uses_resolved_batch_inputs():
    trials = plan([g.__name__ for g in GROUPS], [42, 43])
    names = set()
    for case in _expand(trials):
        assert case["name"] not in names
        names.add(case["name"])
        values, scene, digest = _resolve(Path("plan.yaml"), case)
        assert values["mode"] == "sitl" and len(digest) == 64
        load_scene(scene)
    assert len(names) == 2 * len(trials["cases"])


def test_report_preserves_missing_and_escapes_user_text(tmp_path):
    batch = tmp_path / "local files"
    path = tmp_path / "single.yaml"
    path.write_text(
        "cases: [{name: ok, experiment: {sample: {pose: [0, 0, 1, 0, 0, 0]}}}]"
    )
    assert _batch(path, batch) == 0
    evidence = batch / "batch.json"
    rows = json.loads(evidence.read_text())
    rows.append({"name": "missing", "error": "</script><input>", "status": "failed"})
    evidence.write_text(json.dumps(rows))
    output = tmp_path / "index.html"
    good, bad = generate([batch], output)["cases"]
    assert good["verdict"] == "completed" and good["path"] == "local%20files/ok"
    assert bad["verdict"] == "incomplete" and bad["missing"]
    assert "</script><input>" not in output.read_text()
    evidence.write_text(json.dumps(rows[:1]))
    frame = next((batch / "ok/frames").iterdir())
    frame.write_bytes(b"short but not empty")
    with pytest.raises(ValueError, match="不一致"):
        _batch(path, batch, resume=True)


def test_archive_drains_in_order_and_surfaces_failure(tmp_path):
    from types import SimpleNamespace

    from visual_simulation.frames import FrameArchive

    events = []

    def record(stream, **row):
        assert (tmp_path / row["path"]).read_bytes() == b"frame"
        events.append((stream, row["path"]))

    recorder = SimpleNamespace(path=tmp_path, append=record)
    archive = FrameArchive(recorder)
    for i in range(24):
        archive.submit({"path": f"{i}.jpeg"}, b"frame")
    archive.close()
    assert events == [("frames", f"{i}.jpeg") for i in range(24)]
    broken = FrameArchive(recorder)
    broken.submit({"path": "missing/camera.jpeg"}, b"frame")
    with pytest.raises(RuntimeError, match="下视存档失败"):
        broken.close()


def test_resume_legacy_fingerprint_and_incomplete_attempt(tmp_path):
    from visual_simulation.__main__ import _case_result

    batch = tmp_path / "legacy"
    path = tmp_path / "experiment.yaml"
    config = tmp_path / "sample.yaml"
    config.write_text("sample: {pose: [0, 0, 1, 0, 0, 0]}")
    path.write_text("cases: [{name: ok, experiment: sample.yaml}]")
    assert _batch(path, batch) == 0
    results = batch / "batch.json"
    rows = json.loads(results.read_text())
    rows[0].pop("input_sha256")
    results.write_text(json.dumps(rows))
    assert _batch(path, batch, resume=True) == 0
    results.write_text(json.dumps(rows))
    config.write_text("sample: {pose: [0, 0, 2, 0, 0, 0]}")
    with pytest.raises(ValueError, match="不一致"):
        _batch(path, batch, resume=True)
    (batch / "ok/metrics.json").write_text("{")
    row = _case_result({"name": "ok"}, batch / "ok", 0)
    assert not row["passed"] and row["missing"] and row["outcome"] == "incomplete"


def test_unfinished_worker_does_not_leave_a_running_record(tmp_path, monkeypatch):
    from visual_simulation.__main__ import run_experiment
    from visual_simulation.recording import Recorder
    from visual_simulation.sitl import isolation

    def exited(spec, *, batch=None):
        assert batch is None
        rec = Recorder(**spec)
        rec.close("running")
        return -11

    monkeypatch.setattr("visual_simulation.__main__.resources", lambda _: [])
    monkeypatch.setattr(isolation, "launch", exited)
    assert (
        run_experiment("sitl", "standard", "refresh", {}, tmp_path / "exit", 42) == -11
    )
    result = json.loads((tmp_path / "exit/manifest.json").read_text())
    assert result["status"] == "interrupted" and "-11" in result["error"]


def test_completed_case_requires_matching_mode_and_camera_metrics(tmp_path):
    from visual_simulation.__main__ import _case_result

    state = {"status": "complete", "mode": "sample"}
    (tmp_path / "manifest.json").write_text(json.dumps(state))
    for metrics in (state, dict(state, camera={"frames": None}), dict(state, mode="flight", camera={"frames": 0})):
        (tmp_path / "metrics.json").write_text(json.dumps(metrics))
        (tmp_path / "timeline.jsonl").touch()
        result = _case_result({"name": "broken"}, tmp_path, 0, recheck=True)
        assert not result["passed"] and result["outcome"] == "incomplete"


@pytest.mark.parametrize("scope", ["full", "events"])
def test_batch_kept_navigation_frame_still_requires_exposure_index(tmp_path, scope):
    from visual_simulation.__main__ import _case_result
    from visual_simulation.recording import sha256, write_json

    image = tmp_path / "frames/0000008.jpeg"
    image.parent.mkdir()
    image.write_bytes(b"frame")
    row = {"status": "ok", "camera_id": "down", "seq": 7, "frame": 82, "t": 2,
           "exposure_ns": 200, "sample_ns": 310, "session_id": "one", "rig_hash": "rig",
           "path": "frames/0000008.jpeg", "sha256": sha256(image)}
    index = tmp_path / "exposures.jsonl"
    index.write_text(json.dumps(row) + "\n")
    frame = {"stream": "frames", **row, "source_frame": 82, "frame": 8}
    (tmp_path / "timeline.jsonl").write_text(json.dumps(frame, separators=(",", ":")) + "\n")
    writer = {"written_bytes": index.stat().st_size, "accepted": 1, "written": 1}
    state = {"mode": "sitl", "status": "complete"}
    manifest = dict(state, rig_hash="rig", run_id="run", preflight={"ready": True},
                    experiment={"rig_retention": scope}, rig_capture={"session_id": "one", "exposure_writer": writer})
    write_json(tmp_path / "manifest.json", manifest)
    write_json(tmp_path / "metrics.json", dict(state, camera={"frames": 1, "dropped": 0},
                                                instances=[], sessions=[], waypoints=[]))
    case = {"name": "rig"}
    assert _case_result(case, tmp_path, 0, recheck=True)["passed"]
    if scope == "full":
        legacy = dict(manifest, experiment={}, rig_capture={"session_id": "one"})
        legacy.pop("run_id")
        write_json(tmp_path / "manifest.json", legacy)
        result = _case_result(case, tmp_path, 0)
        assert result["passed"] and result["evidence"]["exposure_warning"]
        write_json(tmp_path / "manifest.json", manifest)
    index.write_text(json.dumps(dict(row, frame=83)) + "\n")
    assert not _case_result(case, tmp_path, 0, recheck=True)["passed"]
    index.unlink()
    assert not _case_result(case, tmp_path, 0)["passed"]


def test_replay_extrapolates_only_active_motion_and_checks_scan_registration(tmp_path):
    import numpy as np

    from visual_simulation.report import _crossing
    from visual_simulation.scanner import planned_clearance

    box = {
        "id": "cart",
        "center": [1, -1, 1],
        "size": [0.2, 0.2, 2],
        "velocity_m_s": [0, 1, 0],
        "active_s": [1, 3],
    }
    # A unit-speed trajectory along X crosses the moving box exactly at t=2.
    plan = {
        "t": 1,
        "request": 2,
        "sequence": 3,
        "status": 2,
        "ready": True,
        "detail": "end",
        "segments": [{"duration": 2, "x": [0, 1], "y": [0, 0], "z": [1, 0]}],
    }
    assert planned_clearance([plan], [box])["center_m"] == pytest.approx(0.9)
    expired = dict(box, active_s=[1, 1.5])
    assert planned_clearance([plan], [expired], extrapolate=True)["center_m"] > 0
    (tmp_path / "scans").mkdir()
    np.save(tmp_path / "scans/1.npy", np.array([[1.1, 0, 1]], dtype="<f4"))
    truth = [
        {"t": t, "pose": [t - 1, 0, 1, 0, 0, 0], "velocity": [1, 0, 0]} for t in [1, 2]
    ]
    scans = [
        {"t": t, "path": "scans/1.npy", "estimate": truth[-1]["pose"]} for t in [1, 2]
    ]
    events = [{"stage": "command", "detail": "避障制动等待", "t": 1.8}]
    out = _crossing(
        tmp_path,
        {"boxes": [box], "lidar": {"noise_m": 0}},
        {"truth": truth, "scans": scans, "plans": [plan], "events": events},
    )
    assert out["waits"][0]["speed"] == 1
    assert out["extrapolated"]["center_m"] == pytest.approx(-0.1)
    obj = out["objects"][0]
    assert obj["hits"] == obj["scans"] == 1
    assert obj["entry"] == obj["exit"] == obj["first"] == 2


def test_landing_requires_disarm_and_distinguishes_cleanup():
    from visual_simulation.report import _landing

    states = [{"armed": True, "autopilot": "LAND", "t": 1}]
    events = [{"stage": "failed", "t": 0.9}]
    assert _landing(states, events, {})["label"] == "未确认落地"
    states.append({"armed": False, "on_ground": True, "t": 2})
    assert _landing(states, events, {})["label"] == "自主 LAND"
    events.append({"command": "land", "t": 1.1})
    assert _landing(states, events, {})["label"] == "有降落命令"


def test_line_recovery_cannot_use_a_stale_frame_or_another_leg():
    from visual_simulation.line.collect import reacquisitions

    first = {
        "stage": "line_first",
        "frame": 1,
        "source_t": 1,
        "t": 1.1,
        "session": "a",
        "task": 1,
        "segment": 1,
        "revision": 0,
    }
    lost = dict(
        first, stage="line_extension", frame=2, source_t=2, t=2.1, detail="未见黑线"
    )
    found = dict(first, stage="line_reacquired", frame=3, source_t=3, t=3.1)
    assert list(reacquisitions([first, lost, found])) == [
        {"lost_s": 2.1, "adopted_s": 3.1, "lost_frame": 2, "adopted_frame": 3}
    ]
    for changed in (
        dict(found, source_t=1),
        dict(found, frame=2),
        dict(found, task=2),
        dict(found, revision=1),
        dict(found, segment=2),
        dict(found, session="b"),
    ):
        assert not list(reacquisitions([first, lost, changed]))
    assert not list(
        reacquisitions([first, lost, {"stage": "line_calibration_hold"}, found])
    )
    assert not list(
        reacquisitions([first, dict(lost, detail="采集时刻缺少同步 raw 位姿"), found])
    )


def test_delivery_bursts_and_sampler_outages_are_visible():
    from visual_simulation.report import _cadence, _usage

    assert _cadence([]) is None and _cadence([0, None]) is None
    sample = _cadence([0, 90_000_000, 95_000_000, 100_000_000])
    assert sample["hz"] == 30 and sample["interval_ms"]["max"] == 90
    usage = _usage(
        [{"unix_ns": t * 10**9, "cpu_pct": t} for t in (0, 1, 2, 10, 13)],
        {"started_ns": 10**9, "finished_ns": 12 * 10**9},
    )
    assert usage["cpu_pct"]["samples"] == 3 and usage["longest_gap_s"] == 8


def test_projection_does_not_replace_service_observation():
    from visual_simulation.report import _prechecks

    message = {
        "tag_id": 1,
        "frame": 5,
        "stamp_ns": 42,
        "t": 1.2,
        "visible": False,
        "phase": "recheck",
    }
    reply = dict(message, t=1.3, visible=True, stamp_ns=43)
    frame = {"t": 1.1, "path": "frames/5.jpeg", "tags": [{"id": 1, "in_frame": True}]}
    (result,) = _prechecks([message, reply], {(5, 42): frame})
    assert result["detected"] == result["full"] == result["linked"] == 1
    assert result["replies"] == 2 and not result["visible"]
    assert result["path"] == frame["path"]
