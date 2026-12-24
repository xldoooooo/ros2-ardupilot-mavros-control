"""Offline evidence check for the actual compressed-frame, raw-geometry and control interfaces."""

import copy
import csv
import json
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from tests.waypoints.test_line_geometry import MOUNT, SHAPE, K, state
from tests.waypoints.test_line_worker import packet
from visual_simulation.camera import load_camera
from visual_simulation.experiment import load_experiment
from visual_simulation.line.audit import residual
from visual_simulation.line.collect import append_line
from visual_simulation.line.compare import (
    _trials,
    compare,
    profile,
    report,
    stream_timing,
)
from visual_simulation.line.overlay import image_result, status, virtual_segment
from visual_simulation.line.plan import expand
from visual_simulation.line.replay import verify
from visual_simulation.line.ros_input import Inputs, observe, pipeline
from visual_simulation.line.score import KEYS, coverage
from visual_simulation.recording import Recorder, Recording
from visual_simulation.scene import load_scene, validate_scene


def test_pairing_uses_selected_attempt_without_renaming_a_case(tmp_path):
    for name in ("aisle-straight", "aisle-line", "aisle-line.attempt-2"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "metrics.json").touch()
    assert len(list(_trials(tmp_path))) == 3
    index = tmp_path / "batch.json"
    cases = [{"name": "aisle-straight"}, {"name": "aisle-line", "record": "aisle-line.attempt-2"}]
    index.write_text(json.dumps(cases))
    assert list(_trials(tmp_path)) == [
        ("aisle-straight", tmp_path / "aisle-straight"),
        ("aisle-line", tmp_path / "aisle-line.attempt-2"),
    ]
    cases[1]["record"] = "../stale"
    index.write_text(json.dumps(cases))
    with pytest.raises(ValueError, match="记录目录"):
        list(_trials(tmp_path))


def test_delivery_gap_can_be_invisible_in_source_time():
    """A backlog can be drained in a burst with intact timestamps and out-of-order arrivals."""
    start = 1_700_000_000_000_000_000
    ekf = [
        {"t": t * 1e-3, "arrival_ns": start + receipt * 1_000_000}
        for t, receipt in [(0, 0), (1000, 1002), (1010, 1337), (1020, 1336)]
    ]
    raw = [
        {"t": 1.0, "stamp_ns": start + 1_000_000_000, "arrival_ns": start + 1_001_000_000},
        {"t": 1.01, "stamp_ns": start + 1_010_000_000, "arrival_ns": start + 1_012_000_000},
    ]
    result = stream_timing({"raw": raw, "ekf": ekf}, start, 1.0, 2.0)
    assert result["ekf_gap_max_ms"] == pytest.approx(10)
    assert result["ekf_arrival_gap_max_ms"] == pytest.approx(334)
    assert result["ekf_arrival_gap_start_s"] == pytest.approx(1.002)
    assert result["raw_publish_gap_max_ms"] == pytest.approx(11)
    assert result["raw_publish_delay_max_ms"] == pytest.approx(2)
    assert "reference_arrival_gap_max_ms" not in result


@pytest.mark.parametrize("plan,rectified", [("line-pairs", False), ("line-rectified", True)])
def test_same_platform_inputs_and_only_deliberate_faults(plan, rectified):
    path = Path(__file__).resolve().parents[2] / f"visual_simulation/experiments/{plan}.yaml"
    source = yaml.safe_load(path.read_text())
    straight, line = [expand(source, side)["cases"] for side in ("straight", "line")]
    for a, b in zip(straight, line, strict=True):
        assert a["mode"] == b["mode"] == "sitl"
        assert a["name"][:-9] == b["name"][:-5]
        for c in (a, b):
            c["experiment"] = load_experiment(c["experiment"])
            assert c["experiment"]["video"]["rectify"] is rectified
            c["scene"] = load_scene(c["scene"]) | c.get("replace", {})
            c["calibration"] = load_camera(c["camera"])
            validate_scene(c["scene"])
        assert profile(a) == profile(b) and a.get("replace") == b.get("replace")
    a["preflight"] = {"sources": {"sitl": {"pid": 1, "sha256": "same"}}}
    b["preflight"] = {"sources": {"sitl": {"pid": 2, "sha256": "same"}}}
    assert profile(a) == profile(b)
    b["preflight"]["sources"]["sitl"]["sha256"] = "different"
    assert profile(a) != profile(b)
    with pytest.raises(ValueError):
        load_experiment({"strategy": "straight", "line_exit_after_s": 2})
    with pytest.raises(ValueError):
        expand({"defaults": {}, "cases": [{"name": "test", "candidate": {"seed": 100}}]}, "both")


@pytest.mark.parametrize("expired,width", [(False, 15), (True, 15), (False, 48)])
def test_replay_confirmed_geometry_and_source_link(tmp_path, expired, width):
    """Use the common estimator. File input is independent of ROS or the simulation labels."""
    camera = load_camera("standard")
    camera.update(K=K.tolist(), D=[0.0] * 5, T_fcu_camera=MOUNT.tolist(), height=SHAPE[0], width=SHAPE[1])
    writer = Recorder(
        tmp_path, load_scene("broken"), camera, camera, load_experiment({"strategy": "line"}), 42, "sample"
    )
    logs = tmp_path / "logs"
    logs.mkdir()
    frames = {}
    geometry = None
    with (logs / "line-input.jsonl").open("w") as stream:
        if width != 15:
            writer.update(line_settings={"tape_width_mm": width})
        log = Inputs(pipeline(camera, writer.manifest.get("line_settings")), stream)
        log.write(event="open", ns=writer.started_ns)
        for i, visible in enumerate([True, True, False], 1):
            stamp = writer.started_ns + i * 100_000_000
            t = writer.seconds(stamp)
            data = state(stamp)
            if geometry:
                data["seed"] = geometry
            log.push(data)
            jpeg = packet(visible, width)
            name = f"frames/{i}.jpeg"
            (tmp_path / name).write_bytes(jpeg)
            writer.append("frames", t, frame=i, stamp_ns=stamp, encoding="jpeg", path=name)
            frames[stamp] = i, t
            if expired:
                log.write(stamp_ns=stamp, ready_ns=stamp + 160_000_000, reason="图像过期或时钟异常", sent=False)
                continue
            reply, metrics = observe(log.vision, data, jpeg, stamp)
            log.write(stamp_ns=stamp, ready_ns=stamp + 1, reply=reply, metrics=metrics, sent=True)
            geometry = reply.get("geometry", geometry)
            writer.append("raw", t, pose=[0, 0, 1.025, 0, 0, 0])
            writer.append("truth", t, pose=[0, 0, 1.025, 0, 0, 0])
            writer.append("reference", t, waypoint=1, calibration=False)
    if expired:
        append_line(writer, frames)
        writer.close("complete")
        check = verify(Recording(tmp_path))
        assert check["skipped"] == 3 and not check.get("matched") and not check.get("proposals")
        return
    assert geometry
    observation = {
        "time_ns": geometry["stamp_ns"] + 2,
        "frame_ns": geometry["stamp_ns"],
        "raw_point": geometry["point"],
        "raw_direction": geometry["direction"],
        "event": "observed",
        "task": 1,
        "segment": 2,
        "session": "odin-a",
        "revision": 0,
        "camera": "ok",
    }
    (logs / "onboard-control-diagnostics-test.log").write_text(
        "[LINE_FOLLOW] " + json.dumps(observation) + "\n"
    )
    append_line(writer, frames)
    writer.close("complete")
    record = Recording(tmp_path)
    check = verify(record)
    assert (check["matched"], check["proposals"], check["seeds"]) == (3, 1, 1)
    assert check["reasons"]["未见黑线"] == 1
    assert record.streams["events"][-1]["source_t"] == pytest.approx(0.2)
    frame = record.streams["frames"][-1]
    drawn = image_result(record, frame)
    assert not drawn["valid"] and drawn["estimate"]["extension"]
    assert drawn["estimate"]["track_confidence"] > 0 and not drawn["estimate"]["segments"]
    assert "观测质量" not in drawn["reason"]
    confirmed = record.streams["frames"][-2]
    assert "观测质量" in image_result(record, confirmed)["reason"]
    record.streams["line_image"][-2]["metrics"]["assisted"] = True
    assert "历史辅助" in image_result(record, confirmed)["reason"]
    # The optical lens can be distorted while the recorded image is already rectified.
    assert record.manifest["image_camera"]["rectified"]
    record.manifest["camera"]["D"][0] = .25
    assert image_result(record, frame)["estimate"]["extension"] == drawn["estimate"]["extension"]
    assert virtual_segment(record, 0.50) is None
    record.streams["line"][0]["event"] = "applied"
    assert "控制采用 m" not in status(record, 0.25)
    assert virtual_segment(record, 0.25) is None
    (tmp_path / "frames/2.jpeg").write_bytes(packet(False))
    with pytest.raises(ValueError, match="复放帧 2"):
        verify(record)


@pytest.mark.parametrize("angle", [0.0, 0.1, -0.1])
def test_reexpress_at_station_without_rotating_a_translation(angle):
    row = {
        "station_m": 1.0,
        "span_m": 1.0,
        "qualities": [1.0, 1.0],
        "raw_point": [0, 0.2],
        "raw_direction": [-math.cos(angle), math.sin(angle)],
    }
    actual = residual(row, [0.0, 0.0], [3.0, 0.0], [0.085, -0.15, angle])
    assert actual == pytest.approx((0.2 * math.cos(angle) - 0.15, 0.0))
    assert residual(row, [3.0, 0.0], [0.0, 0.0], [0.085, -0.15, angle])[0] == pytest.approx(-actual[0])


def test_missing_evidence_and_loss_outrank_mean_gain(tmp_path):
    frames = [
        {"t": i / 10, "fps": 10, "annotations": {"valid": True, "lines": [1] if i != 1 else []}}
        for i in range(3)
    ]
    assert list(coverage(frames, np.array([0.02, 0.12, 0.25, 0.6]))) == [
        "visible",
        "gap",
        "recovery",
        "unknown",
    ]
    frames.append({**frames[-1], "t": 0.59})
    assert list(coverage(frames, np.array([0.59, 0.61]))) == ["recovery", "visible"]
    baseline = {
        "name": "a",
        "status": "complete",
        "strategy": "straight",
        "correction": "off",
        "profile": "same",
        "verified": True,
        "resolution": dict.fromkeys(KEYS, 0.005),
        "groups": {"all": dict.fromkeys(KEYS, 0.20), "gap": dict.fromkeys(KEYS, 0.20)},
    }
    candidate = copy.deepcopy(baseline)
    candidate["strategy"] = "line"
    repeats = [[baseline] * 3] * 2
    candidate["controller_sha256"] = "different"
    with pytest.raises(ValueError, match="配对条件"):
        compare(baseline, candidate, repeats)
    del candidate["controller_sha256"]
    candidate["groups"]["all"]["rms_m"] = 0.01
    candidate["groups"]["all"]["max_m"] = 0.215
    assert compare(baseline, candidate, repeats)["all"]["verdict"] == "退化"
    candidate["groups"]["all"]["max_m"] = 0.20
    candidate["groups"]["gap"]["max_m"] = 0.215
    report({"case": (baseline, candidate)}, repeats, tmp_path)
    with (tmp_path / "pairs.csv").open() as stream:
        result = next(csv.DictReader(stream))
    assert result["route"] == "改善" and result["verdict"] == "退化"
    assert result["local_losses"] == "gap:max_m"
    candidate["groups"]["recovery"] = {"samples": 12, "rms_m": 0.048}
    missing = compare(baseline, candidate, repeats)["recovery"]
    assert missing["verdict"] == "无法判定" and missing["line_n"] == 12
    assert missing["rms_m_line"] == 0.048 and "rms_m_straight" not in missing
    assert "rms_m_limit" not in missing
    candidate["verified"] = False
    assert compare(baseline, candidate, repeats)["all"]["verdict"] == "无法判定"
