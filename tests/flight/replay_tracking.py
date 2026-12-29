"""Private synthetic P4 tracking replay. See legacy-replays.md for isolation.
Compare second-order use_limited_acceleration=False/True, separately zero both observer gains.
Require improved tracking without worse peaks, jerk, saturation, arrival or protection.
Changing feedforward must also preserve geometry and every position-tracker output.
Otherwise retain the baseline. A point mass cannot establish flight performance."""
import socket
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node

# Values from the production WaypointArrivalState enum emitted by the native probe.
REACHED, ABNORMAL = 2, 3


@pytest.fixture(scope="module")
def profile(tmp_path_factory):
    """Compile the actual generators, map join, arrival checks and controller with Eigen."""
    root = Path(__file__).resolve().parents[2]
    native = root / "src/onboard_control"
    probe = tmp_path_factory.mktemp("tracking") / "profile"
    subprocess.run(["g++", "-std=c++17", "-O2", "-I/usr/include/eigen3", "-I", native / "include",
                    root / "tests/support/tracking_profile.cpp", native / "src/reference_generator.cpp",
                    native / "src/dob_controller.cpp", native / "src/calibration_hold.cpp",
                    "-o", probe], check=True)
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
    reached = np.flatnonzero(s["arrival"] == REACHED)
    output = s["output"]
    # Count contact with the simulator's 4 m/s² XY/Z limits, independently of throttle clipping.
    clipped = (norm(output[:, :2]) >= 4. - 1.e-9) | (np.abs(output[:, 2]) >= 4. - 1.e-9)
    cruise = (norm(s["v"][1:]) > 0.) & (norm(np.diff(s["v"], axis=0)) < 1.e-12)
    mismatch = cruise & (norm(s["a"][1:]) > 1.e-9)
    unsupported = norm(s["a"][1:])[mismatch].max(initial=0.)
    jump = np.linalg.norm(s["p"][end] - s["p"][end - 1]) if end else 0.
    print(f"{name} ticks={end + 1} mismatch={mismatch.sum()} unsupported={unsupported:.6f} "
          f"jump={jump:.7f} error_at_end={errors[end]:.6f} "
          f"first_p/command={np.linalg.norm(s['p'][0] - (0., 0., 1.)):.6f}/"
          f"{np.linalg.norm(output[0]):.6f} "
          f"arrive_ms={int(s['ms'][reached[0]]) if reached.size else -1} "
          f"alarm_ticks={np.sum(s['arrival'] == ABNORMAL)} gap_ms={max(dt) * 1000:.2f} "
          f"error_rms/p95/max={np.sqrt(np.mean(errors**2)):.6f}/{np.percentile(errors, 95):.6f}/"
          f"{max(errors):.6f} final={errors[-1]:.6f} v_error={max(norm(s['v'] - s['speed'])):.5f} "
          f"thrust={min(s['thrust']):.6f}/{max(s['thrust']):.6f} accel_limit_ticks={clipped.sum()} "
          f"dob={max(norm(s['dob'])):.6f} dob_limit_ticks={np.sum(np.abs(s['dob']).max(axis=1) >= 3.)} "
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
            assert s["finished"][-1] and s["arrival"][-1] == REACHED


# Keep each geometric or timing perturbation independent of controller selection.
ENDPOINTS = {"short": {"leg": (1, 0, 0)}, "xyz": {"leg": (8, -6, 2)}, "uneven": {"clock": "uneven"},
             "positive": {"shift": .12}, "negative": {"shift": -.12}}


def test_original_endpoints(profile):
    """Observe short-segment snap, mixed-axis braking, uneven timing and both join signs."""
    for label, options in ENDPOINTS.items():
        s = series(profile, 1, 1, "mass", **options)
        measure(label, s)
        assert s["finished"][-1] and s["arrival"][-1] == REACHED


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
                assert s["arrival"][-1] == REACHED
                np.testing.assert_allclose(s["p"][-1], (10.12, 0., 1.), atol=1.e-10)


@pytest.mark.parametrize("tracker", (0, 1))
def test_calibration_frame_and_takeover(profile, tracker):
    """Verify physical error, command, observer and thrust through fusion and cancellation."""
    fixed, shifted = [np.fromstring(subprocess.check_output(
        [profile, "calibration", str(tracker), frame]), sep=" ").reshape(200, 10)
        for frame in ("0", "1")]
    assert np.isfinite(fixed).all() and np.isfinite(shifted).all()
    assert max(norm(fixed[:, 6:9])) > 0.  # A reset or dropped rotation must be observable.
    np.testing.assert_allclose(fixed, shifted, atol=1.e-10, rtol=0.)
    print(f"calibration tracker={tracker} max_delta={np.abs(fixed - shifted).max():.3g}")


@pytest.fixture
def navigation_process_settings(tmp_path):
    """Keep the node's full one-second blend; the shared restart tests shorten it to 200 ms."""
    assert {name for _, name in socket.if_nameindex()} == {"lo"}, "Use legacy_isolated"
    # The production switch-script parameter stays empty. This fixture never requests a restart.
    return tmp_path / "unused-switch", tmp_path / "unused-result"


# Override only shape and arrival defaults that differ from the frozen simulation profile.
STRAIGHT = {
    "second_order_filter_wn_xy": 1.2, "second_order_filter_zeta_xy": 1.,
    "second_order_filter_wn_z": .8, "second_order_filter_zeta_z": 1.,
    "second_order_filter_completion_position_tolerance": .05,
    "second_order_filter_completion_velocity_tolerance": .05,
    "trapezoidal_max_deceleration_xy": .4, "trapezoidal_max_deceleration_z": .18,
    "s_curve_max_deceleration_xy": .4, "s_curve_max_deceleration_z": .18,
    "s_curve_max_jerk_xy": .4, "s_curve_max_jerk_z": .16, "waypoint_arrival_speed_tolerance": .15,
}


@pytest.mark.integration
@pytest.mark.parametrize("avoidance_node", [STRAIGHT], indirect=True)
@pytest.mark.parametrize("method", range(4))
@pytest.mark.parametrize("tracker", (0, 1))
def test_map_join_and_takeover(navigation_node, method, tracker):
    """Measure real native output timing on stationary telemetry, then explicitly switch to hover."""
    from guided_interfaces.msg import CommandResult, ControlStatus, TrackingSample, Waypoint
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand
    from rclpy.qos import qos_profile_sensor_data

    h = navigation_node
    samples = []
    h.node.create_subscription(TrackingSample, "/avoidance_executor_double_onboard/tracking_sample",
                               samples.append, qos_profile_sensor_data)
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    req = h.request(ExecuteWaypoints)
    req.ttl_ms, req.coordinate_frame = 3000, "map"
    req.reference_generator, req.tracking_controller = method, tracker
    point = Waypoint(yaw=-np.pi / 2)
    # The fixture's 90-degree map rotation yields a local one-metre X leg with no Y motion.
    point.position.x, point.position.y, point.position.z = 1002., -1997., 7.8
    req.waypoints = [point]
    response = h.call(h.waypoints, req)
    assert response.accepted, response.message
    h.until(lambda: len(samples) >= 10 and samples[-1].control_mode == ControlStatus.MODE_WAYPOINT)
    misses = h.status[-1].deadline_miss_count
    start = len(h.attitudes)
    injected = time.monotonic()
    h.translation[1] += .12
    h.until(lambda: samples[-1].reference_position.y > 1.e-8)
    latency = time.monotonic() - injected
    h.until(lambda: samples[-1].reference_position.y > .11999 and
            abs(samples[-1].reference_velocity.y) < 1.e-9)
    h.spin(.12)
    run = [s for s in samples if s.control_mode == ControlStatus.MODE_WAYPOINT]
    assert all(s.tracking_controller == tracker and s.acceleration_feedforward == bool(tracker)
               and not s.output_jerk for s in run)
    assert run[-1].reference_position.y == pytest.approx(.12)
    speed = max(s.reference_velocity.y for s in run)
    accel = max(abs(s.reference_acceleration.y) for s in run)
    # Each sample is bounded by the analytic extrema, independent of DDS delivery frequency.
    assert 0. < speed <= .225 + 1.e-9 and 0. < accel <= .4 * np.sqrt(3.) + 1.e-9
    stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in h.attitudes[start:]]
    gaps = np.diff(stamps) / 1.e6
    assert gaps.size and min(gaps) > 0.
    deadline = h.status[-1].deadline_miss_count - misses
    before = time.monotonic()
    assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: samples[-1].control_mode == ControlStatus.MODE_HOVER)
    handover = time.monotonic() - before
    h.until(lambda: any(r.sequence == req.sequence and r.final for r in h.results))
    h.spin(.15)
    final, = (r for r in h.results if r.sequence == req.sequence and r.final)
    assert final.status == CommandResult.STATUS_CANCELLED
    hover = samples[-1]
    assert not hover.acceleration_feedforward and hover.tracking_controller == 0
    assert (hover.reference_position.x, hover.reference_position.y) == (0., 0.)
    assert not h.mode_calls and not h.arm_calls and not h.requests
    lost = run[-1].sequence - run[0].sequence + 1 - len(run)
    print(f"ROS m={method} tracker={tracker} sample_loss={lost} "
          f"map_ms={latency * 1000:.2f} hover_ms={handover * 1000:.2f} join_v/a={speed:.6f}/{accel:.6f} "
          f"gap_ms(p50,p95,p99,max)={np.percentile(gaps, [50, 95, 99, 100]).round(3)} "
          f"deadline_delta={deadline} thrust={min(s.thrust for s in run):.5f}/{max(s.thrust for s in run):.5f}")
