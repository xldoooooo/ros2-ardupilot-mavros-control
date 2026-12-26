"""Offline clock identities, signed legs and repeated measurement decisions."""

import json
from copy import deepcopy

import numpy as np
import pytest

from visual_simulation.flight_audit import _matches, _settled, audit
from visual_simulation.flight_comparison import compare
from visual_simulation.recording import write_json


def _record(root):
    """Two legs, a shared image, a reused stamp and a single legacy photo event."""
    base = 1_798_269_000_000_000_001
    limits = {"waypoint_tolerance": 0.3, "waypoint_arrival_speed_tolerance": 0.15, "waypoint_hold_seconds": 0.03}
    waypoints = [{"index": 1, "x": 1, "y": 0, "z": 1}, {"index": 2, "x": 0, "y": 0, "z": 1}]
    write_json(root / "manifest.json", {
        "schema": 1, "mode": "sitl", "status": "complete", "started_ns": base, "seed": 7,
        "scene": {"name": "test", "background": {}, "tags": [], "waypoints": waypoints},
        "experiment": {"video": {"backend": "egl"}, "shared_camera": True},
        "camera": {}, "calibration": {}, "inspection": {"directory": "media", "terminal": "08"},
        "preflight": {"onboard": limits},
    })
    write_json(root / "metrics.json", {
        "status": "complete", "jobs": [], "landed": True, "resolution": {"alignment_s": 0.001, "xy_m": 0.004},
    })
    metadata = {"sequence": 7, "mission_sequence": 3, "waypoint_index": 2, "photo_no": "photo-A",
                "arrival_ns": base + 269_000_000}
    (root / "media").mkdir()
    photo = dict(metadata, command_id="test-command", exposure={"frame": 1, "t": 0.27})
    write_json(root / "media/inventory.json", [{"kind": "image", "metadata": photo}])
    with (root / "timeline.jsonl").open("w") as out:
        def emit(name, t, **fields):
            out.write(json.dumps(dict(stream=name, t=t, **fields)) + "\n")

        def event(t, stage, **fields):
            emit("events", t, stage=stage, detail=stage, **fields)

        event(0.0, "submitted", ticket=3, profile=[3, 2, 1])
        event(0.0, "leg", command="waypoints", waypoint=0, sequence=3)
        event(0.1, "leg", command="waypoints", waypoint=1, sequence=3)
        event(0.269, "gimbal_capture", **metadata)
        event(0.3, "command", command="waypoints", sequence=3, final=True)
        emit("status", 0.04, locked=True, strategy=3, locked_generator=2, locked_tracker=1, armed=True)
        emit("status", 0.35, on_ground=True, armed=False)
        for i in range(36):
            t = i / 100
            clock = {"stamp_ns": base + i * 10_000_000, "arrival_ns": base + i * 10_000_000 + 11}
            x = max(0.0, min(1.0, (20 - i) / 10))
            emit("truth", t, **clock, pose=[x, 0.04, 1, 0, 0, 0], velocity=[0, 0, 0], source_s=t)
            emit("raw", t, **clock, valid=True)
            emit("corrected", t, **clock)
            if i == 0:
                emit("corrected", t, **clock)
            emit("control", t, **clock, monotonic_s=t, dt_s=0.01)
            emit("reference", t, **clock, seq=i, pose=[x, 0.0, 1, 0, 0, 0], waypoint=int(t >= 0.1))
        stamp = base + 270_000_000
        emit("frames", 0.27, stamp_ns=stamp, frame=1, shared=True, mono_ns=5, latency_s=0.01, render_s=0.005)
        emit("line_image", 0.27, frame=1, stamp_ns=stamp, metrics={"sequence": 1, "mono_ns": 5})
        emit("results", 0.28, frame=1, stamp_ns=stamp, quality={"sequence": 1, "mono_ns": 6})
        emit("line", 0.28, frame_ns=stamp, segment=2, event="observed")


def test_unique_epoch_stamp_matching_and_discontinuous_hold():
    source = np.array([10, 10, 11, 12, 13], dtype=np.int64) + 1_800_000_000_000_000_000
    query = source[[0, 2, 3, 2, 4]]
    a, b = _matches(source, query)
    assert a.tolist() == [3, 4] and b.tolist() == [2, 4]
    limits = {"waypoint_tolerance": 0.3, "waypoint_arrival_speed_tolerance": 0.15, "waypoint_hold_seconds": 0.03}
    args = (np.zeros((5, 3)), np.zeros(5), [0, 0, 0], limits)
    assert _settled(np.array([0.0, 0.01, 0.1, 0.11, 0.12]), *args) is None
    assert _settled(np.arange(5) / 100, *args) == 0.0


def test_legacy_exposure_directed_axis_reader_mismatch_and_lock(tmp_path):
    _record(tmp_path)
    report = audit(tmp_path)
    json.dumps(report, allow_nan=False)
    leg = report["executions"][0]["segments"][1]
    assert report["executions"][0]["lock_verified"]
    assert leg["lateral_signed_mean_m"] == pytest.approx(-0.04)
    assert leg["tracking"]["xy_m"]["rms"] == pytest.approx(0.04)
    assert leg["first_fresh_line_s"] == pytest.approx(0.18)
    assert report["localization"]["raw_to_corrected"]["unresolved"] == 2
    assert report["readers"]["line_sample_overlap"] == 1
    assert report["readers"]["results"]["wrong_clock"] == 1
    assert report["captures"][0]["error"]["xy_m"] == pytest.approx(0.04)
    assert report["captures"][0]["request_to_exposure_ms"] == 1.0
    assert report["dataflash"]["errors"] and not report["dataflash"]["flights"]
    # An otherwise valid trigger and image cannot be linked by approximate time.
    inventory = tmp_path / "media/inventory.json"
    contents = json.loads(inventory.read_text())
    contents[0]["metadata"]["exposure"]["t"] = 0.270001
    write_json(inventory, contents)
    assert not audit(tmp_path)["captures"][0]["resolved"]


def test_segment_ekf_and_reacquisition_require_aligned_evidence(tmp_path):
    _record(tmp_path)
    with (tmp_path / "timeline.jsonl").open("a") as out:
        def emit(**row):
            out.write(json.dumps(row) + "\n")

        # FDM is at (0.75, 0.04, 1) between the 120 and 130 ms samples.
        emit(stream="ekf", t=0.125, pose=[0.75, 0.12, 1.05, 0, 0, np.radians(359)])
        emit(stream="ekf", t=0.135, valid=False)
        for segment, start, loss, recovered in ((2, 0.04, 0.09, 0.11), (2, 0.12, 0.14, 0.19),
                                                 (1, 0.21, 0.22, 0.28)):
            for stage, t in (("line_first", start), ("line_extension", loss), ("line_reacquired", recovered)):
                emit(stream="events", stage=stage, detail="未见黑线", t=t, source_t=t - 0.005,
                     task=1, session="test", revision=2, segment=segment, frame=round(t * 100))

    report = audit(tmp_path)
    first, second = report["executions"][0]["segments"]
    assert first["line_reacquisition_s"] is None and "ekf" not in first
    assert len(report["reacquisitions"]) == 3
    gap = second["line_reacquisition_s"]
    assert gap["samples"] == 1 and gap["max_t_s"] == 0.19
    assert gap["median"] == pytest.approx(0.05)
    ekf = second["ekf"]
    assert ekf["ekf_samples"] == 2 and ekf["unresolved"] == 1
    assert ekf["xy_m"]["rms"] == pytest.approx(0.08)
    assert ekf["height_abs_m"]["p95"] == pytest.approx(0.05)
    assert ekf["yaw_abs_deg"]["max"] == pytest.approx(1)
    assert second["tracking"]["xy_m"]["rms"] == pytest.approx(0.04)

    runs = [deepcopy(report) for _ in range(4)]
    for i, run in enumerate(runs):
        run["identity"]["started_ns"] += i
    prefix = "execution.1.waypoint.2."
    metrics = compare(runs[:2], runs[2:])["metrics"]
    assert metrics[prefix + "ekf.height_abs_m.p95"]["discrimination"] == 2 * report["resolution"]["z_m"]
    key = prefix + "line_reacquisition_s.max"
    assert metrics[key]["discrimination"] == 2 * report["resolution"]["alignment_s"]
    # A duplicate adoption stamp and frame cannot establish a unique leg.
    with (tmp_path / "timeline.jsonl").open("a") as out:
        emit(stream="events", stage="line_reacquired", segment=1, frame=19, t=0.19, source_t=0.185)
    repeated = audit(tmp_path)
    assert repeated["executions"][0]["segments"][1]["line_reacquisition_s"] is None
    runs[-1]["executions"] = repeated["executions"]
    assert compare(runs[:2], runs[2:])["metrics"][key]["change"] == "not_comparable"


def test_group_requires_distinct_like_inputs_and_both_resolution_budgets(tmp_path):
    _record(tmp_path)
    one = audit(tmp_path)
    with pytest.raises(ValueError, match="重复"):
        compare([one, deepcopy(one)], [])
    runs = [deepcopy(one) for _ in range(6)]
    for i, run in enumerate(runs):
        run["identity"]["started_ns"] += i
        run["captures"][0]["error"]["xy_m"] = [0.02, 0.022, 0.021, 0.026, 0.027, 0.028][i]
        run["control"]["controller_period_ms"]["p95"] = [10, 10.1, 10, 11, 11.1, 11.05][i]
    combined = compare(runs[:3], runs[3:])
    capture = combined["metrics"]["execution.1.waypoint.2.capture.xy_m"]
    assert capture["change"] == "within_spread_or_resolution"
    assert capture["discrimination"] == pytest.approx(0.012)
    assert combined["metrics"]["control.controller_period_ms.p95"]["change"] == "increase"
    runs[-1]["identity"]["inputs"]["scenario"] = "edited"
    result = compare(runs[:3], runs[3:])
    assert result["input_mismatches"] == ["scenario"]
    assert set(result["changes"]) == {"not_comparable"}
