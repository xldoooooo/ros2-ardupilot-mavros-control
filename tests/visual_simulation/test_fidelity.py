"""DataFlash split, timing and speed-band checks without requiring archived flights."""

import pytest

from visual_simulation import fidelity
from visual_simulation.flight import Flight


def motion(period_us=100_000):
    # Exact linear rise and fall; an estimator coordinate reset cannot change the speed integral.
    speeds = [0, .25, .5, .75, 1, .75, .5, .25, 0]
    rows = [
        {"source_us": i * period_us, "pose": [float(i >= 6), 0, 0, 0, 0, 0],
         "velocity": [-v, 0, 0], "lane": 0}
        for i, v in enumerate(speeds)
    ]
    return Flight(0, len(rows) * period_us, ekf=rows)


def test_complete_transitions_interpolate_crossings_and_integrate_speed():
    report = fidelity.describe(motion())["motion"]
    up, down = report["events"]
    assert up["phase"] == "accelerate" and down["phase"] == "brake"
    assert (down["start_s"], down["end_s"]) == pytest.approx((.46, .74))
    assert down["duration_bracket_s"] == pytest.approx([.2, .4])
    assert down["bracket_delta_xy_m"] == [1, 0]
    assert report["brake"]["distance_m"]["median"] == pytest.approx(.14)
    assert report["accelerate"]["duration_s"]["max"] == pytest.approx(.28)


@pytest.mark.parametrize("breakpoint", ["lane", "mode", "gap"])
def test_no_speed_integral_across_a_state_change_or_missing_sample(breakpoint):
    flight = motion()
    if breakpoint == "lane":
        for r in flight.ekf[6:]:
            r["lane"] = 1
    elif breakpoint == "mode":
        flight.events.append((600_000, "mode", 9))
    else:
        flight.ekf.pop(6)
    report = fidelity.describe(flight)["motion"]
    assert report["segment_breaks"] == 1
    assert report["brake"]["duration_s"] is None
    assert report["accelerate"]["duration_s"]["samples"] == 1


def test_visp_keeps_different_epochs_and_ignored_records_separate():
    flight = motion()
    for i, t in enumerate([0, 25_000, 51_000, 76_000, 156_000]):
        flight.extnav.append({"source_us": t, "remote_us": 10**15 + i * 25_000,
                              "valid": i != 2, "pose": [i, 0, 0], "reset": 1})
    data = fidelity.describe(flight)
    assert data["visp_invalid"] == 1
    timing = data["visp_timing"]
    assert timing["valid_adjacent"] == 2
    assert timing["longest_interval"]["interval_ms"] == 80
    assert timing["remote_interval_ms"]["max"] == 25
    assert timing["abs_interval_difference_ms"]["max"] == 55
    assert timing["over_two_periods"] == 1
    assert timing["reset_values"] == [1]
    assert fidelity.describe(motion())["visp_timing"]["longest_interval"] is None


def test_holdout_predictions_never_fit_validation_or_sitl(tmp_path, monkeypatch):
    path = tmp_path / "separate.BIN"
    path.write_bytes(b"sorties")
    monkeypatch.setattr(fidelity, "read_flights", lambda _: [motion(t) for t in (100_000, 200_000, 50_000)])
    report = fidelity.review([f"{path}#1"], [f"{path}#2"], [f"{path}#3"])
    durations = report["holdout"]["brake"]["duration_s"]
    assert durations["reference_median"] == pytest.approx(.28)
    assert durations["reference_abs_error"]["max"] == pytest.approx(.28)
    assert durations["profile_abs_error"]["samples"] == 1
    assert report["improvement"] is None and report["parameter_change"] is None
