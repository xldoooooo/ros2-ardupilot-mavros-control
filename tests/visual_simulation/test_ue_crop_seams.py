"""Bounds shared by neighbouring strawberry meshes at rest."""

import numpy as np
import pytest

from visual_simulation.ue.crops import crop_patch


@pytest.mark.parametrize("length,seed,pose,growth", [
    (.50, 0, 1, 0.), (.50, 1, 0, .5), (.50, 4, 0, 1.), (.50, 3, 1, 1.),
    (.25, 6, 0, .5), (.25, 7, 0, 1.),
])
def test_resting_mesh_respects_shared_seam(length, seed, pose, growth):
    levels, _ = crop_patch(length=length, seed=seed, density=growth, leaf_pose=pose)
    for vertices, indices in levels:
        # Test complete shells, ribs, fruit and stems. Affine half-spaces
        # contain whole triangles if they contain all their vertices.
        x, y, z = vertices[:, :3].T
        assert y.max() < .35 - .0005
        if length == .25:
            assert np.abs(x).max() < .1245
            continue
        faces = indices.reshape(-1, 3)
        seam_x = x - .16 * (z - .026)
        assert seam_x.min() > -.2495
        # The lower fan passes under its neighbour's raised shoulder.
        overlap = faces[np.any(seam_x[faces] > .2495, axis=1)]
        assert len(overlap)
        assert x.max() < .292
        assert np.all((z + .20 * (x - .25))[overlap] < .0175)
        assert np.all(z[(x < -.207) & (y > .081)] > .0195)
