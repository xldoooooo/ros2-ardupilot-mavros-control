"""Independent rotor and plant checks. Flight stack and GPU are never started."""

from copy import deepcopy

import numpy as np
import pytest

from visual_simulation.factory.dynamics import HZ, Dynamics, _binary
from visual_simulation.factory.wind_tunnel import stations
from visual_simulation.scene import load_scene

POSE = [0, 0, 1.5, 0, 0, 0]
NEEDS_FLOW = pytest.mark.skipif(not _binary().is_file(), reason="请先构建可选植株动力学库")


@NEEDS_FLOW
def test_rig_slow_fast_pause_and_backward_seek():
    from visual_simulation.factory.evaluate import demonstration
    from visual_simulation.factory.rig import Motion, Rig

    world = load_scene("strawberry_fuyang")["world"]
    rig = Rig(world["asset"], world["origin"])
    rows = [demonstration(world, i / 60) for i in range(334)]
    live = Motion(world, rig)
    for row in rows:
        live.advance(row)
    expected = live.pack().copy()
    assert np.any(expected)
    replay = Motion(world, rig)
    for index in (0, 2, 4, 8, 48, 299, 333, 333, 308, 260, 0, 333):
        replay.seek(rows, rows[index]["t"])
        if not index:
            assert not replay.pack().any()
        if index == 333:
            np.testing.assert_array_equal(replay.pack(), expected)
            np.testing.assert_array_equal(replay.plants.phase, live.plants.phase)
    # Check the actual exported anchors, not a hand-written wind probe.
    moving = np.argmax(np.linalg.norm(expected[:, :3], axis=1))
    patch = next(p for p in rig.parts if p.begin <= moving < p.begin + p.count)
    vertices = rig.meshes[patch.mesh][0]
    rest = vertices[:, :3] + patch.center
    displaced, _ = rig.deformed(patch, expected)
    fixed = vertices[:, 9] == 0
    assert fixed.any() and np.any(rest != displaced)
    np.testing.assert_array_equal(rest[fixed], displaced[fixed])


def test_rpm_priority_sign_pause_source_and_discontinuity():
    sim = Dynamics({}, [])
    rpm = [30, 60, 90, 120]
    sim.advance(810.0, POSE, rpm=rpm, outputs=[1900] * 4)
    sim.advance(810.25, POSE, rpm=rpm, outputs=[1900] * 4)
    assert sim.source == "rpm"
    np.testing.assert_allclose(sim.phase, np.pi * np.array([0.25, 0.50, -0.75, -1.0]))
    paused = sim.phase.copy()
    sim.advance(810.25, POSE, armed=False)
    np.testing.assert_array_equal(sim.phase, paused)
    np.testing.assert_array_equal(sim.rpm, rpm)
    sim.advance(1.0, POSE, armed=False)
    assert sim.source == "estimate" and not sim.rpm.any() and not sim.phase.any()
    sim.advance(55.0, [0, 0, 0.1, 0, 0, 0])
    assert sim.source == "missing" and not sim.rpm.any() and not sim.phase.any()


def test_pwm_response_and_phase_integral_independent_of_delivery_rate():
    def sample(hz):
        sim = Dynamics({}, [])
        low = np.full(4, 1000)
        high_pwm = np.array([1450, 1510, 1600, 1650])
        ramp = hz // 30
        for i in range(2 * hz + 1):
            # Preserve the same two ramp endpoints. Resample only the constant segments.
            if 0 < i < ramp or hz < i < hz + ramp:
                continue
            sim.advance(i / hz, POSE, outputs=high_pwm if ramp <= i <= hz else low)
            if i == ramp:
                assert 0 < sim.rpm[2] < 6000
            if i == hz:
                assert sim.source == "pwm" and np.all(np.diff(sim.rpm) > 0)
                assert sim.rpm[2] == pytest.approx(6000, rel=0.02)
        assert not sim.rpm.any()
        return sim.phase

    np.testing.assert_allclose(sample(30), sample(120), atol=1e-10)


def fixture():
    world = load_scene("strawberry_fuyang")["world"]
    organs, (_, leaf, _, far, fruit) = stations(world, False)
    x, _, z = organs[leaf][2]
    return world, organs, [x - 0.16, 0, z + 0.19, 0, 0, 0], leaf, far, fruit


@NEEDS_FLOW
def test_wake_delay_decay_transfer_and_fruit_constraint():
    world, organs, pose, leaf, far, fruit = fixture()
    sim = Dynamics(world, organs)
    sim.advance(0, pose, rpm=[0] * 4)
    sim.advance(1.0, pose, rpm=[0] * 4)
    assert not any(field.any() for field in (sim.wind, sim.force, sim.displacement, sim.twist))
    sim.advance(1.0 + 1 / HZ, pose, rpm=[6000] * 4)
    assert not sim.wind[leaf].any()
    sim.advance(2.0, pose, rpm=[6000] * 4)
    assert sim.wind[leaf, 2] < 0 and np.linalg.norm(sim.force[leaf]) > 0 and sim.twist[leaf] != 0
    loaded = np.linalg.norm(sim.displacement[leaf])
    assert loaded > 0 and not sim.displacement[far].any()
    rest = np.subtract(organs[fruit][2], organs[fruit][1])
    assert np.linalg.norm(sim.displacement[fruit]) > 0
    assert np.linalg.norm(rest + sim.displacement[fruit]) == pytest.approx(np.linalg.norm(rest))
    sim.advance(2.0 + 1 / HZ, pose, rpm=[0] * 4)
    assert sim.wind[leaf, 2] < 0  # Wake persists after the shutdown source edge.
    sim.advance(2.1, pose, rpm=[0] * 4)
    assert not sim.wind.any() and sim.displacement[leaf].any()
    sim.advance(4.0, pose, rpm=[0] * 4)
    assert np.linalg.norm(sim.displacement[leaf]) < loaded * 0.01


@NEEDS_FLOW
def test_replay_seed_and_linear_motion_match_across_frame_rates():
    world, organs, pose, leaf, _, _ = fixture()

    def trial(hz, seed):
        config = deepcopy(world)
        config["crop"]["seed"] = seed
        sim = Dynamics(config, organs)
        for tick in range(hz + 1):
            t = tick / hz
            moving = [pose[0] + 0.5 * (t - 1), *pose[1:]]
            sim.advance(t, moving, rpm=[6000] * 4)
        snapshot = sim.checkpoint()
        after = deepcopy(sim)
        sim.advance(1.2, pose, rpm=[0] * 4)
        sim.restore(snapshot)
        for model in (sim, after):
            model.advance(1.1, pose, rpm=[5200, 6000, 6120, 5850])
        for field in ("displacement", "twist", "wind", "force", "rpm", "phase"):
            np.testing.assert_array_equal(getattr(sim, field), getattr(after, field))
        return sim.displacement[leaf]

    expected = trial(30, 802)
    for rate in (24, 60, 120):
        np.testing.assert_array_equal(trial(rate, 802), expected)
    assert not np.array_equal(trial(30, 803), expected)


@NEEDS_FLOW
def test_environment_fans_and_disk_orientation():
    world, organs, pose, leaf, far, _ = fixture()
    fans = Dynamics(dict(world, dynamics={"fan_m_s": 1.8, "turbulence": 0.0}), organs)
    fans.advance(0, pose, armed=False)
    fans.advance(0.2, pose, armed=False)
    assert fans.wind[leaf, 0] > fans.wind[far, 0] > 0
    assert not fans.wind[:, 1:].any()
    sim = Dynamics(world, organs)
    tilted = [*pose[:3], 0.22, 0, 0]
    sim.advance(0, pose, rpm=[6000] * 4)
    sim.advance(0.5, pose, rpm=[6000] * 4)
    untilted = np.linalg.norm(sim.wind[leaf])
    sim.reset()
    sim.advance(0, tilted, rpm=[6000] * 4)
    sim.advance(0.5, tilted, rpm=[6000] * 4)
    assert np.linalg.norm(sim.wind[leaf]) > untilted


def test_motor_telemetry_follows_fdm_receipt_not_latest_packet():
    from collections import deque
    from types import SimpleNamespace

    from visual_simulation.sitl.stack import Telemetry

    receiver = Telemetry.__new__(Telemetry)
    receiver.motors = True
    receiver.heartbeat = False
    receiver.pwm = deque([(100, [1600] * 4), (200, [1700] * 4)])
    receiver.esc = deque()
    values = iter(([0] * 4, [5910] * 4, [0] * 4))
    for expected in (None, 5910, 0):
        packet = SimpleNamespace(get_type=lambda: "ESC_TELEMETRY_1_TO_4", rpm=next(values))
        messages = iter((packet, None))
        receiver.link = SimpleNamespace(recv_match=lambda blocking, items=messages: next(items))
        receiver._service()
        assert (receiver.esc[-1][1][0] if receiver.esc else None) == expected
    assert receiver.motor_sample(150) == {"outputs": [1600] * 4, "outputs_arrival_ns": 100}
    assert receiver.motor_sample(300_000_000) == {}
