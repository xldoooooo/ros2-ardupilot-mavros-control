"""Check the moving fruit skins, including their sealed seams and actual relief."""

import numpy as np
import pytest

from visual_simulation.factory.textures import crop_palette
from visual_simulation.ue.fruit import berry_mesh
from visual_simulation.ue.surface import CALYX, FRUIT, PAD, achene_positions

pytest.importorskip("scipy.spatial")


@pytest.mark.parametrize("tile", FRUIT)
def test_fruit_seams_and_socket(tile):
    """Check every LOD and a physical depression around a material achene."""
    crown = np.array([0.25, 0.13, -0.043])
    axis = np.array([0.003, 0.002, -0.037])
    root, tip = crown + [0.015, 0.021, 0.047], crown + 0.36 * axis
    landmarks = None
    for lod in range(3):
        # The narrow sepal on crop-north-5-5 exposed a folded trichome tip.
        v, indices = berry_mesh(crown, axis, 0.016, tile, 32, root, tip, lod, seed=1545)
        assert np.all(v[:, 8:10] == (32, 1))
        triangles = indices.reshape(-1, 3)
        a, b, c = v[triangles, :3].transpose(1, 0, 2)
        normal = v[triangles, 3:6].mean(axis=1)
        assert np.all((np.cross(b - a, c - a) * normal).sum(axis=1) > 0)

        # The base of each dedicated sepal tile (V=1) tucks into the crown.
        slots = (v[:, 6:8] * 8).astype(int) @ [1, 8]
        for name in CALYX:
            sepal = v[slots == tuple(crop_palette()).index(name)]
            assert len(sepal) and np.all(sepal[:, 13] == 3)
            uv = sepal[:, 6:8] * 8 % 1
            np.testing.assert_allclose(uv.min(axis=0), PAD, atol=1e-6)
            np.testing.assert_allclose(uv.max(axis=0), 1 - PAD, atol=1e-6)
            base = sepal[np.isclose(uv[:, 1], 1 - PAD), :3]
            assert np.all((base - crown) @ axis > 0)

        # A normal or UV split must stay watertight even after a twist.
        skin = triangles[v[triangles[:, 0], 13] == 4]
        xyz = v[:, :3] + 0.17 * v[:, 10:13]
        _, welded = np.unique(xyz, axis=0, return_inverse=True)
        face = welded[skin]
        edges = np.stack((face, np.roll(face, -1, axis=1)), axis=-1).reshape(-1, 2)
        _, count = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
        assert np.all(count == 2)
        # Normals on the two sides of the UV seam must match even for a
        # kernel split across it, where both the pit and convex cap meet.
        body = v[v[:, 13] == 4]
        seam = np.isclose(np.abs(body[:, 6] * 8 % 1 - 0.5), 0.5 - PAD)
        _, copies = np.unique(body[seam, :6], axis=0, return_counts=True)
        assert len(copies) and np.all(copies == 2)

        # Switching detail must preserve both the stem joint and the curved tip.
        latitude = body[:, 7] * 8 % 1
        poles = body[[latitude.argmin(), latitude.argmax()]]
        np.testing.assert_array_equal(poles[0, :3], crown.astype("f4"))
        if tile != "ripe":
            axial = (poles[1, :3] - crown) @ (axis / np.linalg.norm(axis))
            np.testing.assert_allclose(axial, np.linalg.norm(axis), atol=1e-7)
        moved = poles[:, :3] + 0.17 * poles[:, 10:13]
        if landmarks is not None:
            np.testing.assert_array_equal(moved, landmarks)
        landmarks = moved
        if lod == 0:
            _check_achene(tile, body)


def test_shared_truss_ripens_in_stages_without_moving_joints():
    """The heavier end of one truss ripens first while every fruit stays attached."""
    root = np.zeros(3)
    axis = np.array([0.003, 0.001, -0.038])
    stages = [(0.025, "greenfruit"), (0.055, "whitefruit"), (0.077, "blush"), (0.110, "ripe")]
    for drop, stage in stages:
        crown = np.array([0.03, 0.008, -drop])
        tip = crown + 0.36 * axis
        for lod in range(3):
            args = (crown, axis, 0.015, "ripe", 4, root, tip, lod, 7)
            single, _ = berry_mesh(*args)
            truss, _ = berry_mesh(*args, clustered=True)
            np.testing.assert_array_equal(single[single[:, 13] == 3], truss[truss[:, 13] == 3])
            poles, widths = [], []
            for vertices, tile in ((single, "ripe"), (truss, stage)):
                skin = vertices[vertices[:, 13] == 4]
                slots = (skin[:, 6:8] * 8).astype(int) @ [1, 8]
                assert np.all(slots == tuple(crop_palette()).index(tile))
                widths.append(np.ptp(skin[:, 1]))
                latitude = skin[:, 7] * 8 % 1
                ends = skin[[latitude.argmin(), latitude.argmax()]]
                poles.append(ends[:, [0, 1, 2, 8, 9, 10, 11, 12]])
                if lod == 0 and vertices is truss:
                    _check_achene(stage, skin)
            np.testing.assert_array_equal(*poles)
            if stage == "ripe":
                np.testing.assert_array_equal(single, truss)
            else:
                assert widths[1] < widths[0]


def test_ripe_profiles_preserve_short_and_long_fruit():
    """A single rig length must accommodate both globose and conical berries."""
    from scipy.spatial import ConvexHull
    from scipy.spatial.distance import cdist

    crown, axis = np.zeros(3), np.array([0.0, 0.0, -0.042])
    root, tip = np.array([0.0, 0.0, 0.05]), 0.36 * axis
    for lod in range(3):
        ratios = []
        shoulders = []
        for seed in range(24):
            v, _ = berry_mesh(crown, axis, 0.016, "ripe", 4, root, tip, lod, seed)
            body = v[v[:, 13] == 4, :3]
            rim = body[ConvexHull(body[:, :2]).vertices]
            chords = cdist(rim[:, :2], rim[:, :2])
            a, b = np.unravel_index(chords.argmax(), chords.shape)
            height = np.ptp(body[:, 2])
            assert height <= np.linalg.norm(axis) + 1e-7
            ratios.append(height / chords[a, b])
            shoulders.append(-0.5 * (rim[a, 2] + rim[b, 2]) / height)
        # UC Davis, doi:10.25338/B8V308, Max. Height / Max. Width:
        # the median should lie within the measured interquartile interval.
        assert 0.972 <= np.median(ratios) <= 1.136
        # Retain both round fruit and the longer tail above the observed P90.
        assert min(ratios) < 1 and max(ratios) > 1.22
        # The widest sections of the San Andreas and Radiance scan samples
        # were about a third to halfway down from the stem.
        assert 0.30 <= np.median(shoulders) <= 0.50


def _check_achene(tile, skin):
    """The kernel and surrounding cuticle both stand above the socket floor."""
    seeds = achene_positions(tile)
    x, y, w, h, tilt, _ = seeds[np.linalg.norm(seeds[:, :2] - (0.5, 0.33), axis=1).argmin()]
    uv = ((skin[:, 6:8] * 8) % 1 - PAD) / (1 - 2 * PAD)
    v = (uv[:, 1] - y) / h
    u = (uv[:, 0] - x) / w + tilt * v
    center = np.argmin(u**2 + (v - 0.11) ** 2)
    radius = np.hypot(u, v)
    delta = skin[:, :3] - skin[center, :3]
    level = delta @ skin[center, 3:6]
    floor = level[(radius > 0.30) & (radius < 0.68)]
    lip = level[(radius > 1.20) & (radius < 1.62)]
    assert floor.mean() < min(0, lip.mean())

    # Test the interior of the same tapered ellipse as the texture. The apex
    # must stand above each sample and normals must fan out on every side.
    q = (u * (2.36 + 0.47 * v)) ** 2 + ((v - 0.11) * 1.84) ** 2
    dome = (q > 0.001) & (q < 0.999)
    assert np.any(dome) and np.all(level[dome] < 0)
    assert np.all((delta[dome] * skin[dome, 3:6]).sum(axis=1) > 0)
