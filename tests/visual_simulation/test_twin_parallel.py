"""Offline pairing on native clocks, independently known geometry and missing evidence."""

import hashlib
import json
import math

import pytest

from ground_station_core.models import VehicleSnapshot
from ground_station_core.qt_ui.twin_telemetry import project
from visual_simulation.twin import parallel
from visual_simulation.twin.registration import Alignment
from visual_simulation.twin.replay import Replay

# Exercise nanosecond differences without converting the two absolute stamps to float first.
STAMP = 1_800_000_000_000_000_123


def _record(path, start, *, changed=False, faster=False, holes=False, route_end=0., calibration=False):
    """A westbound reference, analytically prescribed FDM, EKF drift and controller error."""
    route = [{"x": x, "y": 0., "z": 1.} for x in (1., route_end)]
    manifest = {
        "schema": 1, "mode": "sitl", "scene": {"waypoints": []}, "started_ns": STAMP,
        "experiment": {"video": {"backend": "none"}, "offset": [0., 0., 0.]}, "status": "complete",
        "task_results": [{"command": "waypoints", "ticket": 3, "final": True, "success": True,
                          "number": 2, "lease_generation": 7}],
        "code": {"git": "test-b" if changed else "test-a"},
    }
    rows = [{"stream": "events", "t": start, "stage": "submitted", "points": route, "ticket": 3,
             "request": {"number": 2, "lease_generation": 7, "navigation": ["odom", ""]}}]
    for i in range(101):
        dt = i / 100
        x = 1. - dt
        stamp = STAMP + i * 10_000_000
        base = {"t": start + dt, "stamp_ns": stamp, "arrival_ns": stamp + 500}
        pose = [x, 0., 1., 0., 0., math.radians(179.)]
        if changed:
            pose = [x + .03 + dt**2 / 2, .04, 1., 0., 0., math.radians(-179.)]
        if not holes or not 25 <= i <= 40:
            rows.append(dict(base, stream="truth", pose=pose, clock="SITL", source_s=dt,
                             valid=not (holes and i == 50), velocity=[dt - 1. if changed else -1., 0., 0.]))
        rows.append(dict(base, stream="ekf", pose=[pose[0] + dt / 10, *pose[1:]]))
        rows.append(dict(base, stream="reference", pose=[x, 0., 1., 0., 0., 0.], seq=i,
                         waypoint=1, progress=min(1., dt * (2 if faster else 1)), calibration=calibration))
        control = dict(base, stream="control", position=[x + .02, 0., 1.], attitude=[0., 0., 0.])
        if i == 50:
            control["seq"] = i + 1
        if i == 55:
            control["arrival_ns"] += 1
        rows.append(control)
    if calibration:
        for stage, when, data in (
            ("job", .1, {"tag_id": 0}),
            ("active", .2, {"session": "one", "revision": 1, "valid": True}),
            ("final_sample", .3, {"final_available": True, "final_valid": True, "final_session": "one",
                                  "final_revision": 1}),
            ("fused", .4, {}),
        ):
            rows.append(dict(stream="events", job=1, stage=stage, t=start + when, **data))
    path.mkdir()
    (path / "manifest.json").write_text(json.dumps(manifest))
    (path / "timeline.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    return path


def _station(path, *, rotated=False, discontinuity=False, missing=False):
    """A different display lag and monotonic offset must not change source-time pairing."""
    rows = []
    for i in range(6):
        pose = {"y": 1 + i / 10, "z": 2., "yaw": math.pi / 2, "vy": 1.} if rotated else {"x": i / 10, "vx": 1.}
        status = VehicleSnapshot(onboard_available=True, connected=True, local_position_valid=True, **pose)
        received = (200 if rotated else 100) + i / 10
        now = received + (.03 if rotated else .15)
        stamp = 0 if missing else STAMP + i * 100_000_000
        samples = ((received, stamp, status),)
        data = project(status, samples, now)
        rows.append({"session_id": "new" if discontinuity and i > 2 else "old",
                     "t": i / 10, "now": now, "telemetry": data})
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    return path


def test_submitted_event_uses_actual_route_and_source_specific_metrics(tmp_path):
    a = _record(tmp_path / "a", 1, calibration=True)
    b = _record(tmp_path / "b", 8, changed=True)
    report, rows = parallel.compare(a, b)
    assert report["matched"] == report["requested"] == 21
    assert report["a"]["anchor_s"] == 1 and report["b"]["anchor_s"] == 8
    assert any("code" in s for s in report["warnings"])
    assert rows[0]["position_m"] == pytest.approx(.05)
    assert rows[0]["along_m"] == pytest.approx(-.03)
    assert rows[0]["left_m"] == pytest.approx(-.04)
    assert rows[0]["yaw_deg"] == pytest.approx(2.)
    assert rows[0]["attitude_deg"] == pytest.approx(2.)
    assert rows[10]["velocity_m_s"] == pytest.approx(.5)
    assert rows[10]["acceleration_m_s2"] == pytest.approx(1.)
    assert rows[0]["b_reference_m"] == pytest.approx(.05)
    assert rows[0]["a_tracking_m"] == pytest.approx(.02)
    assert "a_tracking_m" not in rows[10]  # Same time but wrong control sequence.
    assert "a_tracking_m" not in rows[11]  # A different callback with the same header.
    assert rows[10]["b_drift_xy_m"] == pytest.approx(.05)
    assert report["metrics"]["left_m"]["p95"] == pytest.approx(.04)
    assert report["metrics"]["left_m"]["mean"] == pytest.approx(-.04)
    job, = report["a"]["calibration"]
    assert job["tag_id"] == 0 and job["identity_matched"] and job["after"]["ekf"]
    json.dumps(report, allow_nan=False)


def test_visual_disagreement_uses_distinct_exposures_and_bound_sources(tmp_path):
    a = _record(tmp_path / "a", 1)
    b = _record(tmp_path / "b", 8, changed=True)

    def clip(record, start, offsets, tag):
        path = tmp_path / ("video-" + record.name)
        path.mkdir()
        details = path / "details.jsonl"
        with details.open("w") as stream:
            for i, offset in enumerate(offsets):
                image = {"t": start + offset, "seq": i, "exposure_ns": STAMP + int(offset * 1e9), "fps": 10}
                result = {"detections": {tag: []}, "line_status": "no_line"}
                if i == 2:
                    result["reason"] = "missing_measurement"
                print(json.dumps({"image": image, "result": result, "match": {}}), file=stream)
        meta = {"source": "sitl", "camera_id": "down", "pose_stream": "ekf",
                    "index_sha256": parallel.file_digest(record / "manifest.json"),
                    "details_sha256": parallel.file_digest(details)}
        (path / "summary.json").write_text(json.dumps(meta))
        return path

    left = clip(a, 1., [.1, .2, .3, .4, .8], "1")
    right = clip(b, 8., [.12, .35, .37, .45, .7], "2")
    result = parallel.compare(a, b, vision=[left, right])[0]["vision"]
    # .4 is equidistant from .35 and .45. .8 is outside half a frame of .7.
    assert result["matched"] == 1 and result["unpaired"] == [3, 3]
    assert result["pairs"][0]["delta_ms"] == pytest.approx(20.)
    assert result["counts"]["tags"]["different"] == result["counts"]["line"]["compared"] == 1
    assert result["counts"]["panels"]["compared"] == 0
    with pytest.raises(ValueError, match="摘要"):
        parallel.compare(a, b, vision=[right, left])
    with pytest.raises(ValueError, match="event"):
        parallel.compare(a, b, vision=[left, right], align="progress")
    (right / "details.jsonl").write_text("")
    with pytest.raises(ValueError, match="摘要"):
        parallel.compare(a, b, vision=[left, right])


def test_progress_pairs_first_crossings_and_rejects_different_submissions(tmp_path):
    a = _record(tmp_path / "a", 1)
    b = _record(tmp_path / "b", 5, faster=True)
    report, rows = parallel.compare(a, b, align="progress")
    assert report["coverage"] == 1
    assert rows[10]["b_t_s"] == pytest.approx(5.25)
    reverse, _ = parallel.compare(b, a, align="progress")
    assert reverse["gaps"]["repeat_progress"] == 10
    with pytest.raises(ValueError, match="实际提交"):
        parallel.compare(a, _record(tmp_path / "other", 1, route_end=2.))
    with pytest.raises(ValueError, match="执行序号"):
        parallel.compare(a, b, execution=2)


def test_terminal_evidence_follows_request_and_lease_and_clock_steps_abort(tmp_path):
    a, b = _record(tmp_path / "a", 0), _record(tmp_path / "b", 1)
    path = b / "manifest.json"
    manifest = json.loads(path.read_text())
    result = manifest["task_results"][0]
    manifest["task_results"].append(dict(result, lease_generation=6, success=False))
    path.write_text(json.dumps(manifest))
    report, _ = parallel.compare(a, b)
    assert report["b"]["terminal_success"] is True
    result["success"] = False
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="终态失败"):
        parallel.compare(a, b)
    with (a / "timeline.jsonl").open("a") as stream:
        stream.write('{"stream":"events","t":0.1,"stage":"clock_step"}\n')
    with pytest.raises(ValueError, match="时钟跳变"):
        parallel.compare(a, b)


def test_invalid_rows_or_gaps_never_interpolate_hold_or_bridge_drift(tmp_path):
    a = _record(tmp_path / "a", 1)
    b = _record(tmp_path / "b", 2, holes=True)
    report, rows = parallel.compare(a, b)
    assert 0 < report["coverage"] < 1 and report["b"]["segments"] > 1
    assert rows[6]["gap"] == rows[10]["gap"] == "missing_b"
    assert "position_m" not in rows[6] and "acceleration_m_s2" not in rows[6]
    assert "b_drift_xy_m" not in rows[9] and "b_drift_xy_m" not in rows[11]
    assert report["metrics"]["acceleration_m_s2"]["coverage"] < report["coverage"]


def test_station_measured_samples_keep_source_time_identity_and_invalidations(tmp_path):
    path = _station(tmp_path / "station.jsonl")
    packets = [json.loads(s) for s in path.read_text().splitlines()]
    packets[1]["telemetry"] = packets[0]["telemetry"]  # Same status in two display packets.
    packets[3]["telemetry"] = project(VehicleSnapshot(), (), packets[3]["now"])
    for packet in packets:
        packet.update(model="02", scene_key="test", route=[[1, 2, 3]])
    path.write_text("".join(json.dumps(r) + "\n" for r in packets))
    replay = Replay(path)
    rows, cuts, identity = replay.station_samples()
    assert identity == ("old", "odom", "") and cuts == {2}
    assert [r["t"] for r in rows] == [0., .2, .4, .5]
    assert rows[2]["stamp_ns"] == STAMP + 400_000_000 and rows[2]["received"] == 100.4
    assert replay.binding["model"] == "02" and replay.at(.1)["route"] == [[1, 2, 3]]
    with pytest.raises(ValueError, match="地面站"):
        Replay(_record(tmp_path / "run", 0)).station_samples()


def test_station_requires_explicit_basis_and_one_localization_frame(tmp_path):
    a = _station(tmp_path / "a.jsonl", rotated=True)
    b = _station(tmp_path / "b.jsonl")
    transform = Alignment((0., 1., 2.), math.pi / 2)
    options = {"align": "anchors", "anchors": (0., 0.), "b_to_a": transform}
    with pytest.raises(ValueError, match="时间锚点"):
        parallel.compare(a, b)
    with pytest.raises(ValueError, match="依据"):
        parallel.compare(a, b, **options)
    options["basis"] = "共用合成源时钟与已知九十度安装方位"
    report, rows = parallel.compare(a, b, **options)
    assert report["matched"] == 11 and report["a"]["kind"] == "station_estimate"
    assert report["metrics"]["position_m"]["max"] < 1e-9
    assert report["metrics"]["velocity_m_s"]["max"] < 1e-9
    assert report["metrics"]["a_ekf_xy_m"] is None and report["metrics"]["along_m"] is None
    assert rows[1]["a_lo_ns"] == str(STAMP) and rows[1]["a_fraction"] == pytest.approx(.5)
    with pytest.raises(ValueError, match="跨会话"):
        parallel.compare(a, _station(tmp_path / "changed.jsonl", discontinuity=True), **options)
    with pytest.raises(ValueError, match="有效源戳"):
        parallel.compare(a, _station(tmp_path / "missing.jsonl", missing=True), **options)


def test_export_keeps_inputs_and_refuses_overwrite(tmp_path, monkeypatch, capsys):
    a, b = _record(tmp_path / "a", 0), _record(tmp_path / "b", 1)
    out = tmp_path / "evidence"
    monkeypatch.setattr(parallel, "LOCAL", tmp_path)
    assert parallel.main([str(a), str(b), "--out", str(out)]) == 0
    assert json.loads(capsys.readouterr().out)["matched"] == 21
    report = json.loads((out / "summary.json").read_text())
    assert hashlib.sha256((out / "pairs.csv").read_bytes()).hexdigest() == report["csv_sha256"]
    assert hashlib.sha256((a / "timeline.jsonl").read_bytes()).hexdigest() == report["a"]["source_sha256"]["timeline.jsonl"]
    with pytest.raises(FileExistsError):
        parallel.export({}, [], out)
    with pytest.raises(ValueError, match="原记录目录之外"):
        parallel.export({}, [], a / "nested")
