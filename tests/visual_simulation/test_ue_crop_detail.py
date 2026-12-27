"""Distance meshes retain the fine boundary and follow the same plant rig."""

import numpy as np
import pytest

from visual_simulation.ue.botany import PlantMesh
from visual_simulation.ue.crops import _Crop, _thin_shell


@pytest.mark.parametrize("cols", [3, 5])
def test_reduced_shell_welds_after_motion_and_retains_curved_sections(cols):
    t = np.linspace(0, 1, 19)[:, None]
    u = np.linspace(0, 1, cols)[None]
    xyz = np.stack(np.broadcast_arrays(.1 * t, .05 * u, .008 * t ** 2), axis=2)
    xyz[5, cols // 2, 2] += .002
    meshes = []
    for decimate in (None, _thin_shell):
        mesh = PlantMesh(1)
        mesh.blade(0, xyz, .4 + .6 * t, "foliar0", u, t, .00016, decimate=decimate)
        meshes.append(mesh)
    full, compact = meshes
    assert len(compact.faces[0]) < len(full.faces[0])
    assert len(compact.vertices[0]) < len(full.vertices[0])
    # The pronounced curl survives even between two straight sections.
    peak = full.vertices[0][5 * cols + cols // 2, :10]
    assert np.any((compact.vertices[0][:, :10] == peak).all(axis=1))
    np.testing.assert_array_equal(compact.vertices[2][:, :10], full.vertices[2][:, :10])
    v, idx = compact.bind(np.zeros((1, 3)), np.array([[1., 0., 0.]]))
    moved = v[:, :3] + v[:, 9:10] * (np.array([.01, .02, -.04]) + .4 * v[:, 10:13])
    _, welded = np.unique(moved, axis=0, return_inverse=True)
    faces = welded.ravel()[idx].reshape(-1, 3)
    edges = np.stack((faces, np.roll(faces, -1, axis=1)), axis=2).reshape(-1, 2)
    _, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
    assert (counts == 2).all()
    assert len(np.unique(edges, axis=0)) == len(edges)


def test_distant_shoulders_do_not_alias_to_only_tooth_valleys():
    crop = _Crop(.5, .35, .055, .287, True)
    t = np.linspace(0, 1, 37)[:, None]
    u = np.linspace(0, 1, 7)[None]
    width = np.full_like(t, .04)
    width[::4] = .034
    xyz = np.stack(np.broadcast_arrays(.1 * t, .15 + width * u, .14), axis=2)
    crop.blade(0, xyz, .4 + .6 * t, "foliar0", u, t, .00016)
    for lod, rows, cols, count in ((2, 5, 3, 16), (3, 4, 2, 6)):
        mesh = crop.meshes[lod]
        assert len(mesh.faces[0]) == count * 3
        points = mesh.vertices[0].reshape(rows, cols, -1)
        np.testing.assert_allclose(np.ptp(points[1:-1, :, 1], axis=1), .04, atol=1e-7)
        np.testing.assert_allclose(points[[0, -1], -1, :3], xyz[[0, -1], -1], atol=1e-7)
