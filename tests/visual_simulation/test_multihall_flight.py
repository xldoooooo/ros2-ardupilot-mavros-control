"""Regression checks for separate, read-only flight evidence."""

from pathlib import Path

import numpy as np
import pytest

from visual_simulation.factory.dynamics import _binary
from visual_simulation.factory.flight_audit import _narrow, _nearest, _possible, _replay
from visual_simulation.factory.rig import Motion, Part, Rig


def test_separate_chords_not_joined_and_crossing_unresolved():
    truth = np.zeros((4, 9))
    truth[:, 0] = range(4)
    truth[:, 1] = [-3, -2, 2, 3]
    box = {"id": "probe", "center": [0, 0, 0], "size": [1, 1, 1]}
    body = {"hub_xy_m": 0.16, "rotor_radius_m": 0.14, "body_radius_m": 0.15}
    side = np.full(3, 0.05)
    hits = _possible(truth, [box], -side, side, set(), body)
    np.testing.assert_array_equal(hits["probe"], [1])
    bounds = (-side * 10, side * 10)
    sections = [("probe", -side, side)]
    clear, _ = _narrow(truth, np.array([0, 2]), bounds, sections)
    overlap, _ = _narrow(truth, hits["probe"], bounds, sections)
    assert clear["unresolved_chords"] == 0
    assert overlap["unresolved_chords"] == 1


def test_nearest_face_interior_edge_and_degenerate():
    vertices = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], float)
    faces = np.array([[0, 1, 2], [0, 0, 0]])
    face, point, distance = _nearest(np.array([0.2, 0.3, 1.0]), vertices, faces)
    assert face == 0 and distance == 1
    np.testing.assert_allclose(point, [0.2, 0.3, 0])
    _, point, distance = _nearest(np.array([2.0, 2.0, 0.0]), vertices, faces)
    np.testing.assert_allclose(point, [0.5, 0.5, 0])
    assert distance == pytest.approx(1.5 * 2**0.5)


@pytest.mark.skipif(
    not Path(_binary()).is_file(), reason="Requires the optional plant solver"
)
def test_subset_replay_matches_published_full_solver():
    rig = Rig.__new__(Rig)
    rig.organs = [
        ("leaf", [x, -0.18, 0.2], [x, -0.16, 0.37], [0, 0, 1], 0.01) for x in (12, 0.16)
    ]
    rig.parts = [
        Part(name, 0, np.zeros(3), i, 1) for i, name in enumerate(("far", "near"))
    ]
    v = np.zeros((3, 14), "f4")
    v[:, 9] = 1
    rig.meshes = [(v, np.arange(3))]
    world = {"boxes": [{"id": part.name} for part in rig.parts]}
    motion = Motion(world, rig)
    source = np.arange(35) / 60
    rows, full = [], {}
    for t in source:
        row = {"t": t, "source_s": t, "pose": [0, 0, 0.72, 0, 0, 0], "rpm": [6000] * 4}
        motion.advance(row)
        full[motion.plants._tick] = motion.pack()[1:2].copy()
        rows.append(row)
    selected = {"near": np.arange(10, 34)}
    _, states = _replay(world, rig, selected, source, rows, [])
    assert set(states["near"]) == set(range(20, 69))
    assert np.any(full[68])
    for tick in range(20, 69, 2):
        np.testing.assert_array_equal(states["near"][tick], full[tick])
