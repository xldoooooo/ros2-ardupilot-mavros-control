"""Check the visual crop against its original joints and deformed attachments."""

import numpy as np
import pytest

from visual_simulation.factory import checked_asset
from visual_simulation.factory.rig import Rig
from visual_simulation.factory.textures import crop_palette
from visual_simulation.ground import Ground
from visual_simulation.ue.botany import leaf_mesh, plant_mesh
from visual_simulation.ue.surface import SKINS, SKIN_PAD

pytest.importorskip("embreex")
pytest.importorskip("scipy.spatial")


@pytest.fixture(
    scope="module",
    params=("crop-north-4-3", "crop-north-2-2", "crop-north-2-3", "crop-south-2-3"),
)
def patch(request):
    """Cover the measured berries, the downwash truss and a tightly bent side shoot."""
    world = Ground("strawberry_fuyang").scene["world"]
    hall = Rig(checked_asset(world, "hall"), world["origin"])
    part = next(p for p in hall.parts if p.name == request.param)
    return hall, part, [plant_mesh(hall, part, lod) for lod in range(3)]


def test_plant_lods_keep_rig_and_uv(patch):
    """No interpolating joint IDs, changing twist axes or sampling adjacent tiles."""
    hall, part, levels = patch
    base, _ = hall.meshes[part.mesh]
    organs = hall.organs[part.begin : part.begin + part.count]
    roots = np.float32([o[1] - part.center for o in organs])
    axes = np.float32([o[2] - part.center for o in organs]) - roots
    axes /= np.linalg.norm(axes, axis=1, keepdims=True)
    side = np.sign(part.center[1])
    edge = (side * base[:, 1]).max() - 0.38
    assert len(levels[0][1]) > len(levels[1][1]) > len(levels[2][1])
    for v, i in levels:
        assert (
            v.shape[1] == 14
            and v.dtype == np.dtype("<f4")
            and i.dtype == np.dtype("<u4")
        )
        assert np.isfinite(v).all() and i.max() < len(v)
        assert (v[:, [0, 2]].min(axis=0) >= base[:, [0, 2]].min(axis=0)).all()
        assert (v[:, [0, 2]].max(axis=0) <= base[:, [0, 2]].max(axis=0)).all()
        # Stolons only extend the back row and stay inside the 634 mm return.
        depth = side * v[:, 1]
        assert depth.min() >= (side * base[:, 1]).min()
        assert 0.38 < depth.max() - edge < 0.634
        np.testing.assert_allclose(np.linalg.norm(v[:, 3:6], axis=1), 1, atol=1e-6)
        faces = i.reshape(-1, 3)
        a, b, c = v[faces, :3].transpose(1, 0, 2)
        normal = v[faces, 3:6].mean(axis=1)
        assert np.all((np.cross(b - a, c - a) * normal).sum(axis=1) > 0)
        # The 44 mm upright straddles the end of every two-metre crop block.
        assert np.all(np.abs(v[:, 0]) < 1 - 0.022)
        tiles = (v[:, 6:8] * 8).astype(int) @ [1, 8]
        assert np.all(np.ptp(tiles[faces], axis=1) == 0)
        assert np.all(np.ptp(v[faces, 8], axis=1) == 0)
        assert np.all(np.ptp(v[faces, 13], axis=1) == 0)
        assert ((0 <= v[:, 9]) & (v[:, 9] <= 1)).all()
        for weight in (0, 1):
            np.testing.assert_array_equal(
                np.unique(v[v[:, 9] == weight, 8]), np.arange(part.count)
            )
        joints = v[:, 8].astype(int)
        np.testing.assert_array_equal(v[:, 8], joints)
        np.testing.assert_array_equal(
            v[:, 10:13], np.cross(axes[joints], v[:, :3] - roots[joints])
        )


def test_deformed_pedicel_and_blade_joins(patch):
    """The crown and petiolules must meet their exact stem centres after bending."""
    hall, part, levels = patch
    organs = hall.organs[part.begin : part.begin + part.count]
    # Independent displacements plus opposite twists expose mismatched UV1 at a join.
    t = np.arange(part.count)[:, None]
    motion = np.float32(np.sin(t + np.arange(4)) * [0.02, 0.04, 0.03, 0.31])
    stem = tuple(crop_palette()).index("stalk")
    before = None
    for v, _ in levels:
        state = motion[v[:, 8].astype(int)]
        xyz = v[:, :3] + v[:, 9:10] * (state[:, :3] + v[:, 10:13] * state[:, 3:4])
        tiles = (v[:, 6:8] * 8).astype(int) @ [1, 8]
        u, w = (v[:, 6:8] * 8 % 1).T
        # Exclude the UV seam's duplicate corner from the circular mean.
        rim = (tiles == stem) & np.isclose(u, 0.975) & ~np.isclose(w, 0.975)
        fruit = np.array([o[0] == "fruit" for o in organs])[v[:, 8].astype(int)]
        crown = (v[:, 13] == 4) & np.isclose(w * SKINS % 1, SKIN_PAD)
        tips = xyz[rim & fruit & (v[:, 9] == 1)].reshape(
            sum(o[0] == "fruit" for o in organs), -1, 3
        )
        berries = xyz[crown & (v[:, 9] == 1)].reshape(len(tips), -1, 3)[:, 0]
        np.testing.assert_allclose(tips.mean(axis=1), berries, atol=2e-7)
        # Secondary blossoms and smaller berries attach to a bendable fork,
        # not the fixed root. Ignore the sampled hairs at the UV corner.
        start = (tiles == stem) & fruit & np.isclose(u, 0.025) & ~np.isclose(w, 0.025)
        start &= (v[:, 9] > 0) & (v[:, 9] < 1)
        for joint, weight in np.unique(v[start, 8:10], axis=0):
            match = (v[:, 8] == joint) & (v[:, 9] == weight)
            parent = match & (tiles == stem) & (u > 0.1) & ~np.isclose(w, 0.975)
            np.testing.assert_allclose(
                xyz[parent].mean(axis=0), xyz[match & start].mean(axis=0), atol=2e-7
            )
        young = crown & (v[:, 9] < 1)
        if part.name == "crop-north-4-3":
            assert young.any()
        for joint, weight in np.unique(v[young, 8:10], axis=0):
            match = (v[:, 8] == joint) & (v[:, 9] == weight)
            np.testing.assert_allclose(
                xyz[match & rim].mean(axis=0), xyz[match & young][0], atol=2e-7
            )
        blades = xyz[(v[:, 9] == 0.4) & np.isclose(u, 0.5) & np.isclose(w, 0.975)]
        forks = xyz[rim & (v[:, 9] == 0.4)].reshape(len(blades), -1, 3)
        np.testing.assert_allclose(forks.mean(axis=1), blades, atol=2e-7)
        landmarks = np.concatenate((blades, berries))
        if before is not None:
            np.testing.assert_array_equal(before, landmarks)
        before = landmarks


def test_leaf_variation_preserves_roots_and_excludes_fruit(patch):
    """Both leaf meshes can share the existing half-metre blocks and trusses."""

    def roots(vertices, sides):
        u, w = (vertices[:, 6:8] * 8 % 1).T
        ring = (vertices[:, 9] == 0) & np.isclose(u, 0.025) & ~np.isclose(w, 0.975)
        return vertices[ring, :3].reshape(-1, sides, 3).mean(axis=1)

    hall, part, levels = patch
    organs = hall.organs[part.begin : part.begin + part.count]
    foliage = np.array([o[0] in ("leaf", "small") for o in organs])
    before = None
    for lod, (v, _) in enumerate(levels):
        old = v[foliage[v[:, 8].astype(int)]]
        new, faces = leaf_mesh(hall, part, lod)
        np.testing.assert_array_equal(np.unique(new[:, 8]), np.flatnonzero(foliage))
        assert np.all(new[:, 13] == 3)
        assert np.all(np.ptp(new[faces.reshape(-1, 3), 8], axis=1) == 0)
        assert not np.array_equal(old[:, :3], new[:, :3])

        sides = (10, 6, 4)[lod]
        np.testing.assert_allclose(roots(new, sides), roots(old, sides), atol=2e-7)
        u, w = (new[:, 6:8] * 8 % 1).T
        starts = new[(new[:, 9] == 0.4) & np.isclose(u, 0.5) & np.isclose(w, 0.975), :3]
        if before is not None:
            np.testing.assert_array_equal(starts, before)
        before = starts


def test_flower_and_fruit_stems_clear_both_canopies(patch):
    """Check close and walking-distance stems against both near blade layouts."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    hall, part, levels = patch
    kinds = np.array([o[0] for o in hall.organs[part.begin : part.begin + part.count]])
    stalk = tuple(crop_palette()).index("stalk")
    paths = []
    for v, _ in levels[:2]:
        uv = (v[:, 6:8] * 8) % 1
        stem = (v[:, 6:8] * 8).astype(int) @ [1, 8] == stalk
        # Remove the UV seam, hair ribbons and the section buried in the crown.
        ring = stem & (kinds[v[:, 8].astype(int)] == "flower")
        ring &= ~np.isclose(uv[:, 1], 0.025) & (v[:, 9] > 0)
        joints, rows, count = np.unique(
            v[ring, 8:10], axis=0, return_inverse=True, return_counts=True
        )
        centers = np.zeros((len(joints), 3), "f4")
        np.add.at(centers, rows.ravel(), v[ring, :3])
        centers /= count[:, None]
        assert len(np.unique(joints[:, 0])) == (kinds == "flower").sum()
        for joint in np.unique(joints[:, 0]):
            path = centers[joints[:, 0] == joint]
            # A right-angle bend must span more than two successive turns.
            tangent = np.diff(path, axis=0)
            tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
            turn = (tangent[:-1] * tangent[1:]).sum(axis=1)
            assert (turn > np.cos(np.pi / 4)).all()
            paths.append(path)

    # A half-metre patch can select middle pedicels and near foliage independently.
    # Follow each main tube from its own zero-weight fork to the fruit shoulder.
    medium, _ = levels[1]
    pedicel = (medium[:, 6:8] * 8).astype(int) @ [1, 8] == stalk
    pedicel &= kinds[medium[:, 8].astype(int)] == "fruit"
    uv = (medium[:, 6:8] * 8) % 1
    first = np.flatnonzero(
        pedicel & (medium[:, 9] == 0) & np.isclose(uv, 0.025).all(axis=1)
    )
    last = np.flatnonzero(
        pedicel & (medium[:, 9] == 1) & np.isclose(uv, 0.975).all(axis=1)
    )
    assert len(last) == (kinds == "fruit").sum()
    for end in last:
        begin = first[np.searchsorted(first, end) - 1]
        tube = medium[begin : end + 1]
        sides = np.count_nonzero(tube[:, 9] == 1)
        path = tube[:, :3].reshape(-1, sides, 3)[:, :-1].mean(axis=1)
        paths.append(path)
    start = np.vstack([path[:-1] for path in paths])
    delta = np.vstack([np.diff(path, axis=0) for path in paths])

    for vertices, indices in (levels[0], leaf_mesh(hall, part)):
        faces = indices.reshape(-1, 3)
        first = vertices[faces[:, 0]]
        leaves = np.isin(kinds[first[:, 8].astype(int)], ("leaf", "small"))
        leaves &= (first[:, 6:8] * 8).astype(int) @ [1, 8] != stalk
        scene = EmbreeScene()
        TriangleMesh(
            scene, np.ascontiguousarray(vertices[:, :3]), faces[leaves].astype("i4")
        )
        hit = scene.run(start, delta, dists=np.ones(len(start), "f4"), query="OCCLUDED")
        assert (hit < 0).all()
