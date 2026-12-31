"""Offline checks for the paired path-following experiment and its controller evidence."""

from types import SimpleNamespace

import numpy as np
import pytest

from ground_station_core.config import INTERFACE_VERSION, LINE_FOLLOW_PROTOCOL
from ground_station_core.models import VehicleSnapshot
from visual_simulation import __main__ as cli
from visual_simulation.disturbances import Schedule
from visual_simulation.experiment import EXPERIMENTS, load_experiment
from visual_simulation.path_follow import _guard_evidence, score
from visual_simulation.sitl import station_link as link


def test_path_follow_matrix_changes_only_the_generator_for_each_pair():
    path, _, cases, _ = cli._batch_plan(EXPERIMENTS / "path-follow.yaml")
    assert len(cases) == 8
    for left, right in zip(cases[::2], cases[1::2]):
        baseline, scene, _ = cli._resolve(path, left)
        path_follow, other, _ = cli._resolve(path, right)
        assert scene == other
        assert baseline["experiment"].pop("generator") == "trapezoidal_profile"
        assert path_follow["experiment"].pop("generator") == "path_follow"
        assert baseline["experiment"] == path_follow["experiment"]
    assert load_experiment()["generator"] == "trapezoidal_profile"


def test_guard_matrix_repeats_the_baseline_with_only_guard_changed():
    assert load_experiment()["motion_guard"] == "monitor"
    for invalid in ({"motion_guard": False}, {"motion_guard": "unknown"},
                    {"motion_guard": "enforce", "strategy": "hover_on_obstacle"}):
        with pytest.raises(ValueError, match="motion_guard|运动保护"):
            load_experiment(invalid)
    path, _, cases, _ = cli._batch_plan(EXPERIMENTS / "motion-guard.yaml")
    base, _, baseline, _ = cli._batch_plan(EXPERIMENTS / "path-follow.yaml")
    assert len(cases) == 3 * len(baseline) == 24
    for i, case in enumerate(cases):
        cfg, scene, _ = cli._resolve(path, case)
        original, strip, _ = cli._resolve(base, baseline[i // 3])
        assert scene == strip
        assert cfg["experiment"] == dict(original["experiment"], motion_guard=("monitor", "off", "enforce")[i % 3])
        assert case.get("expect") == baseline[i // 3].get("expect")
    path, _, cases, _ = cli._batch_plan(EXPERIMENTS / "motion-guard-short.yaml")
    assert len(cases) == 8
    assert all(cli._resolve(path, case)[0]["experiment"]["motion_guard"] == "enforce" for case in cases)


def test_smooth_position_rejoin_does_not_interpolate_velocity_or_change_truth():
    item = {"action": "odin_freeze", "at_s": 0, "duration_s": 0.8, "resume_s": 4}
    with pytest.raises(ValueError, match="resume_s"):
        load_experiment({"disturbances": [dict(item, action="camera_stop")]})
    rec = SimpleNamespace(manifest={"experiment": load_experiment({"disturbances": [item]})},
                          event=lambda *a, **kw: None)
    schedule = Schedule(rec)
    for t, x in ((0, 0), (0.79, 0), (0.8, 0), (2.8, 2.4), (4.8, 4.8)):
        schedule.tick(t, t, 1)
        raw = {"pose": [t, 0, 1, 0, 0, 0], "velocity": [1 + t, 0, 0]}
        reported, _ = schedule.odin((raw, {}))
        assert reported["pose"][0] == pytest.approx(x) and raw["pose"][0] == t
        assert reported["velocity"][0] == (1 if t < 0.8 else 1 + t)


@pytest.mark.parametrize("expected, mode", [("monitor", 0), ("enforce", 2)])
def test_guard_evidence_distinguishes_monitor_from_braking(expected, mode):
    states = (1, 2, 3, 4, 3, 1)
    controls = [
        {"t": t, "stamp_ns": t * 10**9, "motion_guard": mode, "motion_guard_state": state,
         "along_track_braking": mode == 2 and state in (3, 4),
         "acceleration": [-1, 0], "position": [t, 0], "velocity": [4 - t, 0]}
        for t, state in enumerate(states)
    ]
    truth = [{"t": t, "source_s": t, "pose": [t, 0, 0, 0, 0, 0], "velocity": [4 - t, 0]}
             for t in np.arange(0, 6, .01)]
    refs = [dict(r, seq=i, pose=r["position"]) for i, r in enumerate(controls)]
    streams = {"control": controls, "truth": truth, "reference": refs}
    statuses = [{"locked_motion_guard": mode}]
    freeze = {"disturbance": {"t": 1}, "disturbance_end": {"t": 3}}
    origin, axis = np.zeros(2), np.array([1.0, 0.0])
    stats = _guard_evidence(streams, statuses, 0, 6, freeze, expected, origin, axis)
    assert stats["verified"] and stats["triggers"] == 1 and stats["false_triggers"] == 0
    assert stats["trigger_delay_s"] == 1 and stats["recovery_delay_s"] == 2
    assert stats["brakes"] == int(mode == 2)
    assert stats["first_brake_s"] == (3 if mode == 2 else None)
    assert stats["triggered_fdm_dv_m_s"] == pytest.approx(-2.99)
    assert stats["triggered_control_positive_longest_s"] == 0
    assert _guard_evidence(streams, statuses, 0, 6, {}, expected, origin, axis)["false_triggers"] == 1
    assert not _guard_evidence(streams, statuses, 0, 6, freeze, "off", origin, axis)["verified"]
    controls[3]["motion_guard_state"] = 1
    if mode == 2:
        assert not _guard_evidence(streams, statuses, 0, 6, freeze, expected, origin, axis)["verified"]
    controls[3]["along_track_braking"] = False
    retry = _guard_evidence(streams, statuses, 0, 6, freeze, expected, origin, axis)
    assert retry["triggers"] == 2
    assert retry["recovery_delay_s"] == 0 and retry["final_recovery_delay_s"] == 2


def test_path_follow_station_and_experiment_agree_on_supported_profiles():
    snapshot = VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
        line_follow_protocol=LINE_FOLLOW_PROTOCOL,
        path_follow_available=True,
    )
    for name, strategy in (
        ("straight", link.Strategy.STRAIGHT),
        ("line", link.Strategy.LINE_FOLLOW),
        ("hover_on_obstacle", link.Strategy.HOVER_ON_OBSTACLE),
    ):
        allowed = {name: strategy}
        for tracker in link.Tracker:
            options = {"strategy": name, "tracker": tracker.name.lower(), "generator": "path_follow"}
            profile = (strategy, link.Generator.PATH_FOLLOW, tracker)
            if strategy.requires_avoidance or tracker == link.Tracker.POSITION_PD_DOB:
                with pytest.raises(ValueError, match="路径跟随"):
                    load_experiment(options)
                with pytest.raises(ValueError, match="路径跟随"):
                    link.check_profile(profile, allowed, snapshot)
            else:
                assert load_experiment(options)["generator"] == "path_follow"
                assert link.check_profile(profile, allowed, snapshot) == strategy
                with pytest.raises(ValueError, match="路径跟随"):
                    link.check_profile(profile, allowed, VehicleSnapshot())


def test_freeze_delay_uses_actual_leg_entry_on_the_fdm_clock():
    item = {"waypoint": 2, "delay_s": 5, "action": "odin_freeze", "duration_s": 3}
    with pytest.raises(ValueError, match="delay_s"):
        load_experiment(
            {"disturbances": [{"action": "odin_freeze", "at_s": 1, "delay_s": 5, "duration_s": 3}]}
        )
    rec = SimpleNamespace(manifest={"experiment": {"disturbances": [item]}}, event=lambda *a, **kw: None)
    schedule = Schedule(rec)
    schedule.tick(0, 0, 0)
    schedule.tick(20, 23, 1)
    schedule.tick(24.9, 29, 1)
    assert not schedule.until
    schedule.tick(25, 30, 1)
    assert schedule.until == {"odin_freeze": 28}
    schedule.tick(28, 33, 1)
    assert not schedule.until and not schedule.pending


def test_freeze_separates_fdm_motion_control_output_and_recovery():
    manifest = {
        "mode": "sitl",
        "status": "complete",
        "scene": {"waypoints": [{"x": 0, "y": 0}, {"x": 0, "y": 4.8}]},
        "experiment": load_experiment(
            {"disturbances": [{"action": "odin_freeze", "at_s": 1, "duration_s": 3}]}
        ),
    }
    # Legacy records must not be reported as successful monitor-only runs.
    manifest["experiment"].pop("motion_guard")
    events = [
        {"t": 0, "stage": "leg", "waypoint": 1},
        {"t": 1, "stage": "disturbance", "detail": "odin_freeze", "source_s": 1},
        {"t": 4, "stage": "disturbance_end", "detail": "odin_freeze", "source_s": 4},
        {"t": 5, "stage": "command", "command": "waypoints", "final": True},
    ]
    raw = [
        {"t": t, "stamp_ns": t * 10**9, "velocity": [1, 0, 0], "pose": [0, 1, 0], "frozen": True}
        for t in (1, 2, 3)
    ]
    streams = {"events": events, "status": [], "truth": [], "raw": raw, "reference": [], "control": []}
    for i in range(500):
        t = i / 100
        streams["truth"].append({"t": t, "source_s": t, "velocity": [0, t, 0], "pose": [0.1, t, 0, 0, 0, 0]})
        stamp = i * 10_000_000
        streams["reference"].append({"t": t, "stamp_ns": stamp, "seq": i, "velocity": [0, 1], "pose": [0, t]})
        streams["control"].append(
            {"t": t, "stamp_ns": stamp, "velocity": [0, 1], "position": [0, 1], "acceleration": [0, 2]}
        )
    result = score(SimpleNamespace(manifest=manifest, streams=streams))
    assert "guard" not in result
    assert result["arrival_s"] == 5
    assert result["overshoot_m"] == pytest.approx(0.19)
    assert result["leg"]["cross_track_max_m"] == pytest.approx(0.1)
    assert result["freeze"]["fdm_a_peak_m_s2"] == pytest.approx(1)
    assert result["freeze"]["fdm_dv_m_s_thirds"] == pytest.approx([0.99] * 3)
    assert result["freeze"]["control_a_mean_m_s2_thirds"] == pytest.approx([2] * 3)
    assert result["freeze"]["control_positive_longest_s"] == pytest.approx(2.99)
    assert result["freeze"]["control_positive_dv_m_s"] == pytest.approx(5.98)
    assert result["freeze"]["raw_motion_m"] == 0
    assert result["freeze"]["measured_progress_m"] == 0
    assert result["freeze"]["ref_lead_peak_m"] == pytest.approx(2.99)
    assert result["recovery"]["fdm_v_peak_m_s"] == pytest.approx(4.99)
    assert result["recovery"]["fdm_v_peak_at_s"] == pytest.approx(0.99)
    assert result["recovery"]["measured_lag_peak_m"] == pytest.approx(3.99)
    assert result["recovery"]["control_a_until_v_peak_m_s2"] == pytest.approx(2)
    events[-1].update(stage="failed", t=4.001, detail="保护")
    events.append({"t": 4.8, "stage": "command", "command": "land"})
    aborted = score(SimpleNamespace(manifest=manifest, streams=streams))
    assert aborted["arrival_s"] is None and aborted["after_abort"]["fdm_v_peak_m_s"] == pytest.approx(4.79)
    assert aborted["freeze"]["fdm_v_peak_m_s"] == pytest.approx(3.99)
    assert aborted["abort_to_record_end"]["fdm_speed_xy_peak_m_s"] == pytest.approx(4.99)
    assert aborted["overshoot_m"] == 0 and aborted["abort_to_record_end"]["overshoot_m"] == pytest.approx(.19)
    events.pop()
    events[-1].update(stage="failed", t=3.5, detail="保护")
    partial = score(SimpleNamespace(manifest=manifest, streams=streams))
    assert partial["arrival_s"] is None and partial["error"] == "保护"
    assert partial["overshoot_m"] == 0
    assert "incomplete" in partial and "freeze" in partial and "recovery" not in partial
    raw.clear()
    assert "冻结样本" in score(SimpleNamespace(manifest=manifest, streams=streams))["incomplete"]
