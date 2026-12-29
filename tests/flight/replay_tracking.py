"""Explicit synthetic P4 tracking measurements. Use the private network in legacy-replays.md.

A candidate must remove spurious cruise feedforward, preserve geometry and position tracking,
and improve tracking without worsening peaks, jerk, saturation, arrival, or protection.
A negative result retains the original settings. Model outputs cannot establish flight safety.
"""
import subprocess
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture(scope="module")
def profile(tmp_path_factory):
    """Compile the actual generators, map join, arrival checks and controller with Eigen."""
    root = Path(__file__).resolve().parents[2]
    native = root / "src/onboard_control"
    probe = tmp_path_factory.mktemp("tracking") / "profile"
    subprocess.run(["g++", "-std=c++17", "-O2", "-I/usr/include/eigen3", "-I", native / "include",
                    root / "tests/support/tracking_profile.cpp", native / "src/reference_generator.cpp",
                    native / "src/dob_controller.cpp", "-o", probe], check=True)
    return probe


def series(probe, method, tracker, model, *, leg=(10, 0, 0), clock="uniform", shift=0., dob=True,
           limited=False):
    """Return aligned per-tick signals in FCU-local ENU, preserving full precision."""
    args = [method, tracker, int(dob), int(limited), model, *leg, clock, shift]
    raw = subprocess.check_output([probe, *map(str, args)])
    rows = np.fromstring(raw, sep=" ").reshape(2000, 28)
    assert np.isfinite(rows).all() and rows[-1, 0] == (20200 if clock == "gap" else 20000)
    keys = ("p", "v", "a", "measured", "speed", "applied", "output", "dob")
    vectors = dict(zip(keys, np.split(rows[:, 3:-1], len(keys), axis=1), strict=True))
    return dict(vectors, ms=rows[:, 0], finished=rows[:, 1], arrival=rows[:, 2], thrust=rows[:, -1])


def norm(values):
    """Use three-dimensional Euclidean magnitude at each tick."""
    return np.linalg.norm(values, axis=1)


def measure(name, s):
    """Separate reference, supplied or modelled state, and pre-thrust-clipping command."""
    dt = np.diff(s["ms"]) * .001
    errors = norm(s["p"] - s["measured"])
    assert s["finished"][-1]
    moving = np.flatnonzero(s["finished"] == 0)
    end = int(moving[-1] + 1) if moving.size else 0
    reached = np.flatnonzero(s["arrival"] == 2)
    output = s["output"]
    clipped = (norm(output[:, :2]) >= 4. - 1.e-9) | (np.abs(output[:, 2]) >= 4. - 1.e-9)
    cruise = (norm(s["v"][1:]) > 0.) & (norm(np.diff(s["v"], axis=0)) < 1.e-12)
    mismatch = cruise & (norm(s["a"][1:]) > 1.e-9)
    unsupported = norm(s["a"][1:])[mismatch].max(initial=0.)
    jump = norm(s["p"][end:end+1] - s["p"][end-1:end])[0] if end else 0.
    print(f"{name} ticks={end + 1} mismatch={mismatch.sum()} unsupported={unsupported:.6f} "
          f"jump={jump:.7f} error_at_end={errors[end]:.6f} "
          f"first_p/command={np.linalg.norm(s['p'][0] - (0., 0., 1.)):.6f}/"
          f"{np.linalg.norm(output[0]):.6f} "
          f"arrive_ms={int(s['ms'][reached[0]]) if reached.size else -1} "
          f"alarm_ticks={np.sum(s['arrival'] == 3)} gap_ms={max(dt)*1000:.2f} "
          f"error_rms/p95/max={np.sqrt(np.mean(errors**2)):.6f}/{np.percentile(errors,95):.6f}/"
          f"{max(errors):.6f} final={errors[-1]:.6f} v_error={max(norm(s['v'] - s['speed'])):.5f} "
          f"thrust={min(s['thrust']):.6f}/{max(s['thrust']):.6f} accel_limit_ticks={clipped.sum()} "
          f"dob={max(norm(s['dob'])):.6f} dob_limit_ticks={np.sum(np.abs(s['dob']).max(axis=1)>=3.)} "
          f"v_ref/model={max(norm(s['v'])):.6f}/{max(norm(s['speed'])):.6f}", end=" ")
    for field in ("a", "applied", "output"):
        jerk = norm(np.diff(s[field], axis=0)) / dt
        print(f"{field}/jerk={max(norm(s[field])):.6f}/{max(jerk):.6f}", end=" ")
    print()


@pytest.mark.parametrize("model", ["fixed", "mass", "delay"])
def test_original_profile(profile, model):
    """Measure the original simulation profile before changing one factor at a time."""
    for method in range(4):
        for tracker in range(2):
            s = series(profile, method, tracker, model)
            measure(f"{model} m={method} tracker={tracker}", s)
            np.testing.assert_allclose(s["p"][-1], (10., 0., 1.), atol=1.e-10)
            assert s["finished"][-1] and s["arrival"][-1] == 2


# Keep each geometric or timing perturbation independent of controller selection.
ENDPOINTS = {"short": {"leg": (1, 0, 0)}, "xyz": {"leg": (8, -6, 2)}, "uneven": {"clock": "uneven"},
             "positive": {"shift": .12}, "negative": {"shift": -.12}}


def test_original_endpoints(profile):
    """Observe short-segment snap, mixed-axis braking, uneven timing and both join signs."""
    for label, options in ENDPOINTS.items():
        s = series(profile, 1, 1, "mass", **options)
        measure(label, s)
        assert s["finished"][-1] and s["arrival"][-1] == 2


@pytest.mark.parametrize("model", ["fixed", "mass", "delay"])
def test_limited_feedforward(profile, model):
    """Change only the second-order feedforward. Preserve the same recording or plant inputs."""
    for label, options in {"long": {}, **ENDPOINTS}.items():
        for tracker in (0, 1):
            old = series(profile, 1, tracker, model, **options)
            new = series(profile, 1, tracker, model, limited=True, **options)
            for key in ("ms", "p", "v", "finished"):
                np.testing.assert_array_equal(old[key], new[key])
            if model == "fixed":
                for key in ("measured", "speed", "applied"):
                    np.testing.assert_array_equal(old[key], new[key])
            if tracker == 0:
                for key in old.keys() - {"a"}:
                    np.testing.assert_array_equal(old[key], new[key])
                continue
            # The correction has analytical derivatives. The final tolerance snap resets velocity.
            if "shift" not in options:
                moving = new["finished"][1:] == 0
                dv_dt = np.diff(new["v"], axis=0) * 1000. / np.diff(new["ms"])[:, None]
                np.testing.assert_allclose(new["a"][1:][moving], dv_dt[moving], atol=1.e-10)
            measure(f"{model}/{label} original", old)
            measure(f"{model}/{label} limited", new)


@pytest.mark.parametrize("model", ["fixed", "mass", "delay"])
def test_observer_and_map_join(profile, model):
    """Test a matched gain ablation and isolate analytical join derivatives from the base profile."""
    for method in range(4):
        for tracker in (0, 1):
            old = series(profile, method, tracker, model)
            off = series(profile, method, tracker, model, dob=False)
            joined = series(profile, method, tracker, model, shift=.12)
            for key in ("ms", "p", "v", "a", "finished"):
                np.testing.assert_array_equal(old[key], off[key])
            if model == "fixed":
                for key in ("measured", "speed", "applied"):
                    np.testing.assert_array_equal(old[key], off[key])
            assert not off["dob"].any()
            assert max(norm(joined["v"] - old["v"])) == pytest.approx(.225)
            # This peak is sampled every 10 ms, so it falls just short of the analytic maximum.
            assert max(norm(joined["a"] - old["a"])) == pytest.approx(.6927984)
            np.testing.assert_allclose(joined["p"][-1] - old["p"][-1], (.12, 0., 0.), atol=1.e-12)
            measure(f"{model} m={method} tracker={tracker} dob_off", off)
            measure(f"{model} m={method} tracker={tracker} joined", joined)


def test_interrupted_join(profile):
    """Inject one 210 ms interval while reprojecting. Keep the map and model clocks in real time."""
    for method in range(4):
        for tracker in (0, 1):
            for limited in ((False, True) if method == 1 else (False,)):
                s = series(profile, method, tracker, "mass", clock="gap", shift=.12, limited=limited)
                measure(f"gap m={method} tracker={tracker} limited={limited}", s)
                assert max(np.diff(s["ms"])) == 210
                assert s["arrival"][-1] == 2
                np.testing.assert_allclose(s["p"][-1], (10.12, 0., 1.), atol=1.e-10)
