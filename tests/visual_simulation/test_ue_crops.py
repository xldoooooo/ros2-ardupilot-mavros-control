"""Display crops retain their shape, attachment and material at each scale."""

import json

import numpy as np
import pytest

from visual_simulation.ue.botany import PlantMesh, TILES, strawberry_blade
from visual_simulation.ue.crops import crop_patch


def _move(vertices):
    # Independent displacements and twists expose mis-bound seams and forks.
    motion = np.float32(np.sin(vertices[:, 8:9] + np.arange(4)) * [0.025, 0.012, 0.048, 0.41])
    return vertices[:, :3] + vertices[:, 9:10] * (motion[:, :3] + vertices[:, 10:13] * motion[:, 3:])


def _check_mesh(vertices, indices, metadata):
    assert vertices.shape[1] == 14 and vertices.dtype == "<f4"
    assert indices.ndim == 1 and indices.dtype == "<u4"
    tri = indices.reshape(-1, 3)
    a, b, c = vertices[tri, :3].transpose(1, 0, 2)
    normal = vertices[tri, 3:6].mean(axis=1)
    assert np.all((np.cross(b - a, c - a) * normal).sum(axis=1) > 0)
    np.testing.assert_allclose(np.linalg.norm(vertices[:, 3:6], axis=1), 1, atol=1e-6)
    assert abs(vertices[:, 6:8] * 8 % 1 - 0.5).max() < 0.47501
    assert np.all(np.ptp(np.floor(vertices[tri, 6:8] * 8), axis=1) == 0)
    assert np.all(np.ptp(vertices[tri, 8], axis=1) == 0)
    assert np.all(np.ptp(vertices[tri, 13], axis=1) == 0)
    assert np.all((vertices[:, 9] >= 0) & (vertices[:, 9] <= 1))
    joints = vertices[:, 8].astype(int)
    roots = np.float32([j["root"] for j in metadata["joints"]])
    axes = np.float32([j["tip"] for j in metadata["joints"]]) - roots
    axes /= np.linalg.norm(axes, axis=1, keepdims=True)
    np.testing.assert_array_equal(np.unique(vertices[:, 8]), np.arange(len(roots)))
    np.testing.assert_allclose(vertices[:, 10:13], np.cross(axes[joints], vertices[:, :3] - roots[joints]), atol=1e-7)


@pytest.mark.parametrize("species", ["strawberry", "lettuce", "tomato"])
def test_same_crown_gets_more_leaves_without_changing_the_spring_table(species):
    measurements = []
    for density in (0, 0.5, 1):
        levels, meta = crop_patch(species, density, 1)
        assert json.loads(json.dumps(meta, allow_nan=False)) == meta
        measurements.append((meta["leaf_count"], meta["leaf_area_m2"]))
        if density == 0:
            baseline = meta
        for field in ("plants", "joints", "flowers", "berries"):
            assert meta[field] == baseline[field]
        assert len(levels) == 4
        assert np.all(np.diff([len(i) for v, i in levels]) < 0)
        for level, (v, idx) in enumerate(levels):
            _check_mesh(v, idx, meta)
            assert (13 in v[:, 13]) == (level < 2)
            tile = np.floor(v[:, 6:8] * 8) @ [1, 8]
            if species != "strawberry":
                plug = TILES.index("rubber" if species == "tomato" else "tray")
                assert (tile == plug).any()
                np.testing.assert_array_equal(v[tile == plug, 9], 0)
    assert np.all(np.diff(measurements, axis=0) > 0)


def test_leaf_is_a_sealed_shell_after_downwash():
    mesh = PlantMesh(0)
    root, tip = np.array([0, 0.1, 0.11]), np.array([0.036, -0.018, 0.032])
    xyz, t, u, v, _ = strawberry_blade(root, tip, np.random.default_rng(219), True)
    mesh.blade(0, xyz, 0.4 + 0.6 * t, "foliar1", u, v, 0.00038)
    vertices, indices = mesh.bind(root[None], tip[None])
    n = len(vertices[vertices[:, 13] == 13])
    front, back = vertices[:n], vertices[n:2 * n]
    assert n == xyz.shape[0] * xyz.shape[1]
    thickness = np.linalg.norm(front[:, :3] - back[:, :3], axis=1)
    assert 0.00037 < thickness.min() < thickness.max() < 0.00062
    np.testing.assert_array_equal(front[:, 3:6], -back[:, 3:6])
    np.testing.assert_array_equal(front[:, 6:10], back[:, 6:10])
    # A welded position has two opposite directed edges, even where normals
    # and the leaf-back material require duplicate corners.
    for moved in (vertices[:, :3], _move(vertices)):
        _, weld = np.unique(moved, axis=0, return_inverse=True)
        faces = weld.ravel()[indices.reshape(-1, 3)]
        edges = np.stack((faces, np.roll(faces, -1, axis=1)), axis=2).reshape(-1, 2)
        _, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
        assert np.all(counts == 2)
        assert len(np.unique(edges, axis=0)) == len(edges)


@pytest.mark.parametrize("overhang", [0.012, 0.055])
def test_weighted_fruit_remains_attached_and_flower_centres_are_on_the_dome(overhang):
    levels, meta = crop_patch(seed=1, overhang=overhang)
    assert meta["flowers"] and len(meta["berries"]) > 2
    assert meta["overhang_m"] <= overhang
    reference = None
    for lod, (vertices, idx) in enumerate(levels):
        _check_mesh(vertices, idx, meta)
        moved = _move(vertices)
        tile = np.floor(vertices[:, 6:8] * 8) @ [1, 8]
        uv = vertices[:, 6:8] * 8 % 1
        base = moved[(vertices[:, 13] == 4) & np.isclose(uv[:, 1], 0.025)]
        starts = base.reshape(len(meta["berries"]), -1, 3)[:, 0]
        at_tip = (tile == TILES.index("stalk")) & (vertices[:, 9] == 1)
        if lod < 3:
            at_tip &= ~np.isclose(uv[:, 1], 0.975)
        stems = moved[at_tip].reshape(len(starts), -1, 3)
        np.testing.assert_allclose(starts, stems.mean(axis=1), atol=2e-7)
        if reference is not None:
            np.testing.assert_allclose(starts, reference, atol=1e-7)
        reference = starts
        if lod < 2:
            for flower in meta["flowers"]:
                dome = vertices[(tile == TILES.index("bud")) & (vertices[:, 8] == flower["joint"])]
                nearest = dome[np.linalg.norm(dome[:, :3] - flower["center"], axis=1).argmin()]
                np.testing.assert_allclose(nearest[:3], flower["center"], atol=1e-5)
                np.testing.assert_allclose(nearest[10:13], flower["lever"], atol=1e-5)
                assert nearest[9] == pytest.approx(flower["weight"])
                assert nearest[3:6] @ flower["normal"] > 0.999


def test_crown_spacing_and_seeded_variation():
    pair = [crop_patch(seed=k) for k in range(2)]
    plants = np.vstack([np.array(meta["plants"]) + [k * 0.5, 0, 0] for k, (_, meta) in enumerate(pair)])
    np.testing.assert_allclose(np.diff(plants[:, 0]), 0.20)
    levels, meta = crop_patch(seed=0)
    assert meta == pair[0][1]
    for a, b in zip(levels, pair[0][0], strict=True):
        np.testing.assert_array_equal(a[0], b[0])
        np.testing.assert_array_equal(a[1], b[1])
    assert crop_patch(seed=2)[1]["flowers"] != meta["flowers"]
    for species in ("lettuce", "tomato"):
        _, plant = crop_patch(species)
        assert len(plant["plants"]) == 2 and plant["spacing_m"] == 0.25


@pytest.mark.parametrize("params", [{"crop": "?"}, {"density": 1.01}, {"spacing": 0}, {"seed": -1},
                                    {"overhang": -0.001}, {"depth": np.nan}])
def test_reject_invalid_crop_dimensions(params):
    with pytest.raises(ValueError):
        crop_patch(**params)
