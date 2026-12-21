"""Independent geometric fixtures and native FDM acquisition clock checks."""

from math import pi, sqrt

import numpy as np
import pytest

from visual_simulation.coordinates import (
    extnav_pose,
    fcu_velocity,
    from_sitl,
    leg_progress,
    quaternion,
    rotate_xy,
    rpy,
    true_correction,
)
from visual_simulation.sitl.clock import SampleClock


def test_independent_home_ned_frd_and_gyro():
    """A north-facing aircraft pointing east after a clockwise 90-degree turn."""
    packet = {
        "position": [3, 2, -1],
        "velocity": [4, 5, -6],
        "imu": {"gyro": [1, 2, 3]},
        "quaternion": [1, 0, 0, 0],
    }
    pose, world, gyro = from_sitl(packet)
    assert pose == pytest.approx([2, 3, 1, 0, 0, pi / 2])
    assert world == [5, 4, 6] and gyro == [1, -2, -3]
    assert fcu_velocity(pose, world) == pytest.approx([4, -5, 6])
    packet["quaternion"] = [sqrt(0.5), 0, 0, sqrt(0.5)]
    east, world, _ = from_sitl(packet, (10, 20, 30))
    assert east == pytest.approx([12, 23, 31, 0, 0, 0])
    assert fcu_velocity(east, world) == pytest.approx([5, 4, 6])
    packet["quaternion"] = [sqrt(0.75), 0, 0.5, 0]
    tilted = from_sitl(packet)[0]
    assert tilted[3:] == pytest.approx([0, -pi / 3, pi / 2])
    assert fcu_velocity(tilted, [0, 0, 1]) == pytest.approx([sqrt(0.75), 0, 0.5])
    packet["quaternion"] = [sqrt(0.75), 0.5, 0, 0]
    assert from_sitl(packet)[0][3:] == pytest.approx([pi / 3, 0, pi / 2])
    assert quaternion(0, 0, pi / 2) == pytest.approx([0, 0, sqrt(0.5), sqrt(0.5)])
    with pytest.raises(ValueError):
        rpy(0, 0, 0, 0)


@pytest.mark.parametrize(
    "correction, expected, heading",
    [
        (None, [2.085, -3.0315], 0),
        ([0, 0, 0], [2, -3], 0),
        ([0.5, -1, 0], [2.5, -4], 0),
        ([0, 0, pi / 2], [3, 2], pi / 2),
        ([0.5, -1, pi / 2], [3.5, 1], pi / 2),
    ],
)
def test_raw_local_active_and_free_vector(correction, expected, heading):
    # A second point one metre east turns into a point one metre north.
    offset = [0.085, -0.0315, 0.060]
    raw = [2, -3, 1.44, 0.1, -0.2, 0]
    actual = extnav_pose(raw, offset, correction)
    assert actual == pytest.approx([*expected, 1.5, 0.1, -0.2, heading])
    other = extnav_pose([3, *raw[1:]], offset, correction)
    vector = [0, 1] if heading else [1, 0]
    assert np.subtract(other[:2], actual[:2]) == pytest.approx(vector)
    assert rotate_xy([1, 0], heading) == pytest.approx(vector)


def test_expected_inverse_for_known_translation_and_rotation():
    # True (1, 2) becomes local (-1.7, 1.2), then raw (-1.785, 1.2315).
    offset = [0.085, -0.0315, 0.06]
    assert true_correction([0.30, 0.20, pi / 2], offset) == pytest.approx([-0.2315, 0.215, -pi / 2])
    assert true_correction([0, 0.20, 0], offset) == pytest.approx([0.085, -0.2315, 0])
    assert extnav_pose(
        [-1.785, 1.2315, 0.94, 0, 0, pi / 2], offset, [-0.2315, 0.215, -pi / 2]
    ) == pytest.approx([1, 2, 1, 0, 0, 0])


def test_directed_legs():
    route = [{"x": x, "y": 0, "z": 1} for x in (0, 4, 0)]
    assert leg_progress(route, 1, [1, 5, 1]) == 0.25
    assert leg_progress(route, 2, [1, 5, 1]) == 0.75
    assert leg_progress(route, 2, [-1, 0, 1]) == 1
    assert leg_progress(route, 7, [1, 0, 1]) is None


def test_native_clock_rejects_reordering_and_preserves_burst_intervals():
    """Eight samples delivered together cannot share one sample timestamp."""
    clock = SampleClock()
    base = 1_700_000_000_000_000_000
    result = [clock.observe(i / 1000, base + i // 8 * 8_000_000) for i in range(400)]
    assert all(t is None for t in result[:150])
    valid = [t for t in result if t is not None]
    assert np.all((np.diff(valid) >= 900_000) & (np.diff(valid) <= 1_100_000))
    assert clock.observe(0.399, base + 500_000_000) is None
    assert clock.observe(0.2, base + 500_000_000) is None
    # A wall-time outlier does not become a 100 ms jump on the source axis.
    assert 900_000 <= clock.observe(0.4, base + 500_000_000) - valid[-1] <= 1_100_000
