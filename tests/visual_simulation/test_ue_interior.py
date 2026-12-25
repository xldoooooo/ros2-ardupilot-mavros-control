"""Check the door apertures, static envelopes and rail cut-outs in the UE hall."""

import numpy as np
import pytest

from visual_simulation.factory import checked_asset
from visual_simulation.factory.rig import Rig
from visual_simulation.factory.textures import crop_palette
from visual_simulation.scene import load_scene
from visual_simulation.ue.interior import interior_meshes


@pytest.mark.parametrize("site,sample", [("fuyang", True), ("fuyang", False), ("jiande", False)])
def test_walls(site, sample):
    """The interior meshes may add depth, but must retain the GLB wall and port extents."""
    world = load_scene("strawberry_" + site)["world"]
    hall = Rig(checked_asset(world, "hall"), world["origin"])
    meshes = interior_meshes(hall, sample=sample)
    assert meshes.keys() == {"west", "east", "north", "south"}
    names = list(crop_palette())

    def tiles(v):
        return (v[:, 6:8] * 8).astype(int) @ [1, 8]

    def aperture(vertices, side):
        port = (tiles(vertices) == names.index("window")) & (vertices[:, 1] * side > 0)
        return vertices[port, 1:3]

    for part in hall.parts:
        if part.name not in meshes:
            continue
        v, indices = meshes[part.name]
        source = hall.meshes[part.mesh][0]
        faces = indices.reshape(-1, 3)
        assert np.isfinite(v).all()
        assert np.isin(v[:, 13], (0, 1)).all()
        assert np.all(np.ptp(tiles(v)[faces], axis=1) == 0)
        a, b, c = v[faces, :3].transpose(1, 0, 2)
        normals = v[faces, 3:6].mean(axis=1)
        assert np.all(np.sum(np.cross(b - a, c - a) * normals, axis=1) > 0)
        for extreme in (np.min, np.max):
            np.testing.assert_allclose(extreme(v[:, :3], axis=0), extreme(source[:, :3], axis=0), atol=1e-6)
        tri = v[faces, :3]
        toward_room = 1 if part.name in ("west", "south") else -1
        axis = 0 if part.name in ("west", "east") else 1
        along = 1 - axis
        # The long plenum starts at the front edge. Gather all wall edges under
        # it, including the corner returns, and require continuous coverage.
        edge = np.isclose(toward_room * tri[:, :, axis], np.max(source[:, axis])) & np.isclose(
            tri[:, :, 2], np.max(source[:, 2])
        )
        segments = np.sort(tri[:, :, along][edge & (edge.sum(1)[:, None] == 2)].reshape(-1, 2), axis=1)
        end = source[:, along].min()
        for left, right in segments[segments[:, 0].argsort()]:
            assert left <= end
            end = max(end, right)
        assert end == source[:, along].max()
        if axis == 1:
            # A recessed flexible seal replaces each original 5 mm vertical strip.
            old = source[tiles(source) == names.index("duct")]
            seals = v[tiles(v) == names.index("wire")]
            np.testing.assert_array_equal(np.unique(seals[:, 0].round(2)), np.unique(old[:, 0].round(2)))
            assert np.all(seals[:, 13] == 0)
            depth = toward_room * v[:, 1]
            plane = source[tiles(source) == names.index("wall"), 1].max()
            assert 0 < (seals[:, 1] * toward_room).min() < plane
            assert np.any((depth > plane) & (tiles(v) == names.index("offwhite")) & (v[:, 2] > 0))
            continue
        # The new pane sits behind the door skin. No panel may cover its centre.
        assert names.index("danger") in tiles(v)
        for side in (-1, 1):
            port = aperture(v, side)
            for extreme in (np.min, np.max):
                np.testing.assert_allclose(extreme(port, axis=0), extreme(aperture(source, side), axis=0), atol=1e-6)
            centre = (port.min(0) + port.max(0)) / 2
            inside = ((tri.min(1)[:, 1:] <= centre) & (tri.max(1)[:, 1:] >= centre)).all(1)
            nearest = (tri[inside, :, 0] * toward_room).max(1).argmax()
            assert tiles(v)[faces[inside][nearest, 0]] == names.index("window")
        if sample:
            # The sample closes before the actual rail ends. Reject a solid sill crossing either track.
            tri = v[faces, :3] + part.center
            for sign in (-1, 1):
                y = tri[:, :, 1] * sign
                overlap = (y.min(1) <= .2125) & (y.max(1) >= .1675)
                assert np.all(tri[overlap, :, 2] > .035)
