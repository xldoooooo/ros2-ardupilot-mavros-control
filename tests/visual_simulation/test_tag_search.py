"""Paired SITL inputs, motion scoring, and search fault isolation without ROS traffic."""

from itertools import groupby

import numpy as np
import pytest

from visual_simulation.camera import load_camera
from visual_simulation.experiment import load_experiment
from visual_simulation.line.audit import camera_window
from visual_simulation.scene import load_scene
from visual_simulation.search.plan import plan
from visual_simulation.search.score import (
    _axis,
    _bounds,
    _image_timing,
    _stops,
    dynamics,
)


def test_shared_stream_survives_the_hold_but_line_control_pauses():
    """An image can be shared while applying a correction remains exclusive."""
    hold = {"event": "calibration_hold", "t": 1}
    rows = [hold, {"event": "observed", "t": 1.5}]
    assert camera_window(rows, [(0, 5)], 2, 3, 4, None)[1:] == (True, True, 0, 1)
    rows.append({"event": "observed", "t": 2.5})
    assert camera_window(rows, [(0, 5)], 2, 3, 4, None)[3] == 1
    assert not camera_window(rows, [(0, 1), (4, 5)], 2, 3, 4, None)[2]
    legacy = [{"event": "released", "t": 1}]
    assert camera_window(legacy, [(0, 1), (4, 5)], 2, 3, 4, 4)[1:] == (
        False,
        True,
        0,
        0,
    )
    assert not camera_window(legacy, [(0, 5)], 2, 3, 4, 4)[2]


def test_search_comparison_preserves_the_leg_and_input_conditions():
    matrix = plan(["legacy", "off", "continuous", "stops"])
    assert matrix["defaults"] == {"mode": "sitl", "seed": 42, "scene": "tag13"}
    cases = matrix["cases"]
    assert len({row["name"] for row in cases}) == len(cases) == 24
    for _, rows in groupby(cases, lambda c: c["name"].split("-")[0]):
        rows = list(rows)
        assert all(r["replace"] == rows[0]["replace"] and r["camera"] == "refresh" for r in rows)
        before, off, continuous, stops = [load_experiment(r["experiment"]) for r in rows]
        assert before == off and not off["tag_search"]
        assert continuous == dict(off, tag_search=True, search_forward_clearance_m=0.6)
        assert stops == dict(continuous, search_step_m=0.15, search_dwell_s=0.5)
    for row in plan(["extra"])["cases"]:
        settings = load_experiment(row["experiment"])
        view = load_camera(row["camera"])
        scene = load_scene(dict(load_scene("tag13"), **row["replace"]))
        assert view["width"] == 1920 and view["height"] == 1200
        assert settings["tag_search"] == (row["name"] != "wide-short-off")
        assert len(scene["waypoints"]) >= 1
        if row.get("expect") == "failed":
            assert row["reason"] and "fused" in row["check"]


@pytest.mark.parametrize(
    "change",
    [
        {"generator": "unknown"},
        {"tracker": "unknown"},
        {"tag_search": "no"},
        {"search_forward_clearance_m": -1},
        {"search_step_m": 0.1},
        {"tag_search": True, "search_step_m": 0.1, "search_dwell_s": 0},
        {"fault": "search_camera"},
        {"tag_search": True, "fault": "blocked"},
        {"tag_search": True, "correction": "off"},
    ],
)
def test_invalid_search_experiments(change):
    with pytest.raises(ValueError):
        load_experiment(dict({"correction": "single"}, **change))


def test_expected_protection_can_still_exceed_the_physical_limit():
    data = {
        "expected": True,
        "directions": "backward",
        "max_m": 0.6,
        "ref_max_m": 0.54,
        "controller_max_m": 0.56,
    }
    assert _bounds(data)["limit_exceeded"] is None
    assert _bounds(dict(data, fdm_max_m=0.62)) == {
        "ref_exceeded": False,
        "controller_exceeded": False,
        "fdm_exceeded": True,
        "limit_exceeded": True,
    }
    assert _bounds(dict(data, fdm_max_m=0.60))["limit_exceeded"] is False


def test_result_rate_counts_each_source_frame_once():
    rows = [{"stamp_ns": t, "arrival_ns": t + 5_000_000} for t in (0, 100_000_000, 100_000_000)]
    assert _image_timing(rows, "formal") == {"formal_hz": 10.0, "formal_age_p95_ms": 5.0}


def test_signed_motion_and_stops_on_return_leg():
    axis = _axis([{"x": 2, "y": 0}, {"x": 0, "y": 0}])
    assert _axis([{"x": 2, "y": 0}] * 2) is None
    assert np.allclose(axis, [-1, 0])
    samples = [{"t": t / 100, "source_s": t / 100, "velocity": [-t / 100, 1.0, 0]} for t in range(4)]
    assert dynamics(samples, axis, "fdm") == pytest.approx(
        {"fdm_v_mps": 0.03, "fdm_a_mps2": 1.0, "fdm_jerk_mps3": 0.0}
    )
    samples[-1]["source_s"] = 1.0
    samples[-1]["velocity"][0] = -5.0
    assert dynamics(samples, axis, "fdm")["fdm_a_mps2"] == pytest.approx(1.0)
    phases = [{"phase": p, "t": i} for i, p in enumerate(("backward", "braking", "recheck"))]
    streams = {
        "reference": [{"t": i, "pose": [x, 0], "velocity": [0, 0]} for i, x in enumerate([0.0, 0.2, 0.23])],
        "truth": [{"t": i, "pose": [x, 0]} for i, x in enumerate([1.0, 1.18, 1.25])],
    }
    assert _stops(streams, phases, [0.0, 0], [1.0, 0], axis) == pytest.approx(
        {
            "ref_brake_m": 0.03,
            "fdm_brake_m": 0.07,
            "ref_overshoot_m": 0.0,
            "fdm_overshoot_m": 0.02,
        }
    )
    streams["truth"].append({"t": 2.4, "pose": [1.29, 0]})
    streams["reference"].append({"t": 2.42, "pose": [0.24, 0], "velocity": [0.1, 0]})
    phases.append({"phase": "forward", "t": 2.5})
    streams["truth"].append({"t": 2.7, "pose": [1.31, 0]})
    overshoot = _stops(streams, phases, [0.0, 0], [1.0, 0], axis, end=3.0)
    assert overshoot["fdm_overshoot_m"] == pytest.approx(0.06)
    assert overshoot["ref_overshoot_m"] == pytest.approx(0.0)
