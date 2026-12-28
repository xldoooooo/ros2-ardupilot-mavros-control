"""Check the moving fruit skins, including their sealed seams and actual relief."""

import numpy as np
import pytest

from visual_simulation.factory.textures import crop_palette
from visual_simulation.ue.fruit import berry_mesh
from visual_simulation.ue.surface import CALYX, FRUIT, PAD, SKINS, SKIN_PAD, achene_positions

pytest.importorskip("scipy.spatial")


@pytest.mark.parametrize("tile", FRUIT)
@pytest.mark.parametrize("variant", range(SKINS**2))
def test_fruit_seams_and_socket(tile, variant):
    """Check every LOD and a physical depression around a material achene."""
    crown = np.array([0.25, 0.13, -0.043])
    axis = np.array([0.003, 0.002, -0.037])
    root, tip = crown + [0.015, 0.021, 0.047], crown + 0.36 * axis
    landmarks = None
    for lod in range(3):
        # The narrow sepal on crop-north-5-5 exposed a folded trichome tip.
        v, indices = berry_mesh(crown, axis, 0.016, tile, 32, root, tip, lod, seed=1544 + variant)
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
        skin_uv = (body[:, 6:8] * 8 % 1) * SKINS
        assert np.all(np.floor(skin_uv) @ [1, SKINS] == variant)
        seam = np.isclose(np.abs(skin_uv[:, 0] % 1 - 0.5), 0.5 - SKIN_PAD)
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


def test_aisle_fruit_vary_in_proportion_and_taper_on_the_same_stem():
    """Changing size or leaning a single template cannot change both measures."""
    from scipy.spatial import ConvexHull
    from scipy.spatial.distance import pdist

    crown, axis = np.zeros(3), np.array([0., 0., -.040])
    ratios, tapers = [], []
    for seed in range(96):
        v, indices = berry_mesh(crown, axis, .016, "ripe", 4, -axis, .36 * axis, 0, seed, aisle=True)
        body = v[v[:, 13] == 4, :3]
        height = np.ptp(body[:, 2])
        hull = ConvexHull(body[:, :2])
        diameter = pdist(body[hull.vertices, :2]).max()
        ratios.append(height / diameter)

        # Section the actual triangles, independent of the UV spacing.
        faces = indices.reshape(-1, 3)
        tri = faces[v[faces[:, 0], 13] == 4]
        a, b = v[tri.ravel(), :3], v[np.roll(tri, 1, axis=1).ravel(), :3]
        z = -.8 * height
        hits = (a[:, 2] >= z) & (b[:, 2] < z)
        start, delta = a[hits], b[hits] - a[hits]
        ring = start[:, :2] + delta[:, :2] * ((z - start[:, 2:]) / delta[:, 2:])
        tapers.append(2 * np.sqrt(ConvexHull(ring).volume / np.pi) / diameter)
    # Both tails must be common enough to see on a small group of plants.
    assert np.percentile(ratios, 10) < 1.01 and np.percentile(ratios, 90) > 1.27
    assert np.percentile(tapers, 10) < .49 and np.percentile(tapers, 90) > .65


@pytest.mark.parametrize("tile", FRUIT)
def test_aisle_reuses_the_same_crown_nose_and_outer_sepals(tile):
    crown = np.array([.14, .09, -.03])
    axis = np.array([-.006, .004, -.039])
    for seed in (0, 3, 4, 5, 9, 11):
        for lod in range(4):
            v, indices = berry_mesh(crown, axis, .016, tile, 4, crown - axis, crown + axis, lod, seed, aisle=True)
            tri = indices.reshape(-1, 3)
            a, b, c = v[tri, :3].transpose(1, 0, 2)
            assert np.all((np.cross(b - a, c - a) * v[tri, 3:6].mean(axis=1)).sum(axis=1) > 0)
            skin = v[v[:, 13] == 4]
            poles = skin[[skin[:, 7].argmin(), skin[:, 7].argmax()], :3]
            if lod == 0:
                close = poles
            np.testing.assert_array_equal(poles, close)
            if lod < 3:
                cell = (v[:, 6:8] * 8).astype(int) @ [1, 8]
                uv = v[:, 6:8] * 8 % 1
                tips = v[(cell == tuple(crop_palette()).index(CALYX[0])) & np.isclose(uv[:, 1], PAD)
                         & np.isclose(uv[:, 0], PAD), :3]
                if lod == 0:
                    assert len(tips) in (5, 6)
                    outer = tips
                np.testing.assert_array_equal(tips, outer)


def test_tip_shape_depends_on_both_size_and_ripeness():
    """Count lobes in the mesh itself, without consulting the profile sampler."""
    def end(seed, tile, radius, lod=0):
        axis = np.array([0., 0., -2.55 * radius])
        v, _ = berry_mesh(np.zeros(3), axis, radius, tile, 4, -axis, axis * .4, lod, seed, aisle=True)
        skin = v[v[:, 13] == 4]
        p = skin[:, :3] - skin[skin[:, 7].argmax(), :3]
        low = p[p[:, 2].argmin()]
        height = np.ptp(p[:, 2])
        if low[2] < -.035 * height:
            # A genuine double nose has another low point across the
            # central notch. An oblique cut alone must not count as two.
            opposite = p[:, :2] @ low[:2] < 0
            assert p[opposite, 2].min() < -.01 * height
            return "double"
        cap = p[p[:, 2] < low[2] + .04 * height, :2]
        return "flat" if np.linalg.norm(cap, axis=1).max() > .34 * radius else "single"

    seeds = range(160)
    ripe = [end(s, "ripe", .0185) for s in seeds]
    assert .5 < ripe.count("single") / len(seeds) < .8
    assert min(ripe.count("double"), ripe.count("flat")) > .09 * len(seeds)
    for tile, radius in (("greenfruit", .0105), ("whitefruit", .0185), ("ripe", .011)):
        assert sum(end(s, tile, radius) == "single" for s in seeds) > .9 * len(seeds)
    for i, shape in enumerate(ripe):
        if shape == "double":
            assert all(end(i, "ripe", .0185, lod) == shape for lod in (1, 2, 3))


def _check_achene(tile, skin):
    """The kernel and surrounding cuticle both stand above the socket floor."""
    sub = (skin[:, 6:8] * 8 % 1) * SKINS
    seeds = achene_positions(tile, int(np.floor(sub[0]) @ [1, SKINS]))
    x, y, w, h, tilt = seeds[np.linalg.norm(seeds[:, :2] - (0.5, 0.33), axis=1).argmin(), :5]
    uv = (sub % 1 - SKIN_PAD) / (1 - 2 * SKIN_PAD)
    v = (uv[:, 1] - y) / h
    u = (uv[:, 0] - x) / w + tilt * v
    center = np.argmin(u**2 + (v - 0.11) ** 2)
    radius = np.hypot(u, v)
    delta = skin[:, :3] - skin[center, :3]
    level = delta @ skin[center, 3:6]
    floor = level[(radius > 0.30) & (radius < 0.68)]
    lip = level[(radius > 1.45) & (radius < 2.0)]
    assert floor.mean() < min(0, lip.mean())

    # Test the interior of the same tapered ellipse as the texture. The apex
    # must stand above each sample and normals must fan out on every side.
    q = (u * (2.36 + 0.47 * v)) ** 2 + ((v - 0.11) * 1.84) ** 2
    dome = (q > 0.001) & (q < 0.999)
    assert np.any(dome) and np.all(level[dome] < 0)
    assert np.all((delta[dome] * skin[dome, 3:6]).sum(axis=1) > 0)
