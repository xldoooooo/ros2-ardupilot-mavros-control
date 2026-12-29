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


def series(probe, method, tracker, model, *, leg=(10, 0, 0), uneven=False, shift=0., dob=True,
           limited=False):
    """Return aligned per-tick signals in FCU-local ENU, preserving full precision."""
    args = [method, tracker, int(dob), int(limited), model, *leg, int(uneven), shift]
    raw = subprocess.check_output([probe, *map(str, args)])
    rows = np.fromstring(raw, sep=" ").reshape(2000, 28)
    assert np.isfinite(rows).all() and rows[-1, 0] == 20000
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
    end = np.flatnonzero(s["finished"])[0]
    reached = np.flatnonzero(s["arrival"] == 2)
    output = s["output"]
    clipped = (norm(output[:, :2]) >= 4. - 1.e-9) | (np.abs(output[:, 2]) >= 4. - 1.e-9)
    cruise = (norm(s["v"][1:]) > 0.) & (norm(np.diff(s["v"], axis=0)) < 1.e-12)
    mismatch = cruise & (norm(s["a"][1:]) > 1.e-9)
    jump = norm(s["p"][end:end+1] - s["p"][end-1:end])[0] if end else 0.
    print(f"{name} ticks={end + 1} mismatch={mismatch.sum()} jump={jump:.7f} "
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


def test_original_endpoints(profile):
    """Observe short-segment snap, mixed-axis braking, uneven timing and both join signs."""
    for label, options in (("short", {"leg": (1, 0, 0)}), ("xyz", {"leg": (8, -6, 2)}),
                           ("uneven", {"uneven": True}), ("positive", {"shift": .12}),
                           ("negative", {"shift": -.12})):
        s = series(profile, 1, 1, "mass", **options)
        measure(label, s)
        assert s["finished"][-1] and s["arrival"][-1] == 2
