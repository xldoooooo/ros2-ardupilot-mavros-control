"""Display crops retain their shape, attachment and material at each scale."""

import json

import numpy as np
import pytest

from visual_simulation.ue.botany import PlantMesh, TILES, strawberry_blade
from visual_simulation.ue.crops import _MARGIN_V, _folds, crop_patch
from visual_simulation.ue.surface import SKINS, SKIN_PAD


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
        for field in ("plants", "joints", "flowers", "decorative_flowers", "berries"):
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


@pytest.mark.parametrize("seed,tile", enumerate(_MARGIN_V))
def test_strawberry_leaflet_bases_and_vein_registration(seed, tile):
    base = np.array([0., .15, .12])
    xyz, row, _, _, shape = strawberry_blade(base, base - [0, .11, 0], np.random.default_rng(seed), False)
    for lateral in (0, -1, 1):
        p, t, u, v = _folds(xyz, row, shape, lateral, False, tile)
        half = np.linalg.norm(p[:, [0, -1]] - p[:, 3:4], axis=2)
        left, right = half[np.argmin(abs(t[:, 0] - .16))]
        if lateral:
            assert lateral * (right - left) > .10 * (left + right)
        else:
            assert left == pytest.approx(right, rel=.05)
        # Rounded terminal shoulder, with distinct teeth up to the tip.
        width = half.sum(axis=1)
        assert .45 < t[width.argmax(), 0] < .76
        assert width[np.argmin(abs(t[:, 0] - .95))] > .35 * width.max()
        assert np.all(np.diff(v, axis=0) < 0)
        for edge in (0, -1):
            ends = _MARGIN_V[tile][int(u[0, edge])]
            # A mirrored scan has to exchange the two sets of veins as well.
            peaks = v[2::4, edge]
            assert np.count_nonzero(np.isin(ends, peaks)) >= 4
            # A notch cuts into the texture instead of bending it around the rim.
            span = abs(u[:, edge] - .5)
            assert span[3 * 4:-1:4].mean() + .015 < span[3 * 4 + 2::4].mean()


@pytest.mark.parametrize("seed,tile", enumerate(_MARGIN_V))
def test_open_blade_has_rounded_folds_beside_a_smooth_midrib(seed, tile):
    base = np.array([0., .15, .12])
    tip = base - [0, .11, 0]
    xyz, row, _, _, shape = strawberry_blade(base, tip, np.random.default_rng(seed), False)
    p, t, _, _ = _folds(xyz, row, shape, 0, False, tile)
    np.testing.assert_allclose(p[[0, -1], 3], [base, tip], atol=1e-8)
    # Measure curvature independently of the uneven row spacing. Creases
    # at 69% half-width should stand out without kinks in the central rib.
    mix = ((t[1:-1] - t[:-2]) / (t[2:] - t[:-2]))[..., None]
    chord = p[:-2] + mix * (p[2:] - p[:-2])
    offset = np.linalg.norm(p[1:-1] - chord, axis=2)
    assert np.quantile(offset[:, 3], .8) < .00025
    assert np.all(np.quantile(offset[:, [1, 5]], .8, axis=0) > .00085)


@pytest.mark.parametrize("seed,pose", [(0, 0), (1, 1)])
def test_fitted_trifoliates_keep_the_two_sides_of_the_fork(seed, pose):
    levels, meta = crop_patch(seed=seed, leaf_pose=pose, density=1.)
    v = levels[0][0]
    start, end = np.flatnonzero(np.diff(v[:, 13] == 13)).reshape(-1, 2).T + 1
    assert len(start) == meta["leaf_count"]
    # One continuous back per blade. Read the first and last midrib
    # samples after clearance, even when a joint carries several petioles.
    roots = v[start + 3, :3].reshape(-1, 3, 3)
    tips = v[end - 4, :3].reshape(-1, 3, 3)
    assert np.all(np.ptp(v[start, 8].reshape(-1, 3), axis=1) == 0)
    assert np.linalg.norm(roots[:, 1:] - roots[:, :1], axis=2).max() < .014
    middle, left, right = (tips - roots).transpose(1, 0, 2)
    a, b = np.stack((left, middle)), np.stack((middle, right))
    angles = np.degrees(np.arctan2(np.cross(a, b)[:, :, 2], (a[:, :, :2] * b[:, :, :2]).sum(axis=2)))
    # Allow a steep or obstructed leaf to turn aside. Preserve a spread of
    # openings rather than making exact copies of a rigid three-blade fan.
    assert np.mean(((angles > 40) & (angles < 125)).all(axis=0)) > .9
    assert np.ptp(np.quantile(angles, [.1, .9])) > 18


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


def test_sparse_crown_closes_each_tubular_petiole_at_the_branch_weight():
    levels, data = crop_patch(density=0, seed=1)
    leaves = [k for k, joint in enumerate(data["joints"]) if joint["kind"] == "leaf"]
    blades = data["leaf_count"]
    assert blades > 0 and blades % 3 == 0
    for lod, (v, indices) in enumerate(levels[:3]):
        faces = indices.reshape(-1, 3)
        first = v[faces[:, 0]]
        tile = np.floor(first[:, 6:8] * 8) @ [1, 8]
        stalks = faces[np.isin(first[:, 8], leaves) & (tile == TILES.index("stalk"))]
        # Only the end cap keeps all three vertices at the attachment weight.
        # Short petiolules use a strip at LOD 2 and need no cap there.
        for weight, count in ((0.35, blades // 3), (0.4, blades if lod < 2 else 0)):
            caps = stalks[(v[stalks, 9] == weight).all(axis=1)]
            assert len(caps) == count * (5 - lod)
            for positions in (v[:, :3], _move(v)):
                a, b, c = positions[caps].transpose(1, 0, 2)
                assert np.all(np.linalg.norm(np.cross(b - a, c - a), axis=1) > 0)


@pytest.mark.parametrize("overhang", [0.012, 0.055])
def test_weighted_fruit_remains_attached_and_flower_centres_are_on_the_dome(overhang):
    levels, meta = crop_patch(seed=1, overhang=overhang)
    assert meta["flowers"] and meta["decorative_flowers"] and len(meta["berries"]) > 2
    for key, kind in (("flowers", "flower"), ("decorative_flowers", "fruit")):
        assert all(meta["joints"][bloom["joint"]]["kind"] == kind for bloom in meta[key])
    assert meta["overhang_m"] <= overhang
    reference = None
    for lod, (vertices, idx) in enumerate(levels):
        _check_mesh(vertices, idx, meta)
        moved = _move(vertices)
        tile = np.floor(vertices[:, 6:8] * 8) @ [1, 8]
        uv = vertices[:, 6:8] * 8 % 1
        base = moved[(vertices[:, 13] == 4) & np.isclose(uv[:, 1] * SKINS % 1, SKIN_PAD)]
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
            for flower in meta["flowers"] + meta["decorative_flowers"]:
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
    alternate, other = crop_patch(seed=0, leaf_pose=1)
    for key in ("plants", "joints", "berries", "flowers", "decorative_flowers", "leaf_count"):
        assert other[key] == meta[key]
    # Compare corresponding blade backs, excluding veins and edge triangles.
    main, variant = (v[v[:, 13] == 13] for v in (levels[0][0], alternate[0][0]))
    np.testing.assert_array_equal(main[:, 8:10], variant[:, 8:10])
    shift = np.linalg.norm(main[:, :3] - variant[:, :3], axis=1)
    assert np.quantile(shift[main[:, 1] < .05], .9) > .025
    for species in ("lettuce", "tomato"):
        _, plant = crop_patch(species)
        assert len(plant["plants"]) == 2 and plant["spacing_m"] == 0.25


@pytest.mark.parametrize("params", [{"crop": "?"}, {"density": 1.01}, {"spacing": 0}, {"seed": -1},
                                    {"overhang": -0.001}, {"depth": np.nan}, {"leaf_pose": -1}])
def test_reject_invalid_crop_dimensions(params):
    with pytest.raises(ValueError):
        crop_patch(**params)


def test_blade_detail_preserves_placement_attachments_and_far_meshes():
    close, reference = crop_patch("strawberry", 1., 1, detailed_edges=True)
    light, reduced = crop_patch("strawberry", 1., 1, detailed_edges=False)
    for key in ("plants", "joints", "berries", "flowers", "decorative_flowers", "leaf_count"):
        assert reference[key] == reduced[key]
    assert reference["leaf_area_m2"] == pytest.approx(reduced["leaf_area_m2"], rel=.04)
    for lod, ((fine, fi), (coarse, ci)) in enumerate(zip(close, light, strict=True)):
        if lod < 2:
            assert fi.size > ci.size
            assert (fine[:, 13] == 13).sum() > (coarse[:, 13] == 13).sum()
            _check_mesh(fine, fi, reference)
            _check_mesh(coarse, ci, reduced)
        else:
            np.testing.assert_array_equal(fine, coarse)
            np.testing.assert_array_equal(fi, ci)


def _blade_backs(level):
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    v, idx = level
    faces = idx.reshape(-1, 3)
    backs = faces[v[faces[:, 0], 13] == 13]
    scene = EmbreeScene()
    TriangleMesh(scene, np.ascontiguousarray(v[:, :3]), backs.astype("i4"))
    return scene


def _check_low_cover(level, plants, sparse):
    """Measure the lower whorl from the soil, including both ends of the tray."""
    scene = _blade_backs(level)
    xy = np.mgrid[-.23:.231:.01, .115:.335:.01].reshape(2, -1).T
    soil = np.column_stack((xy, np.full(len(xy), -.005))).astype("f4")

    def cover(points, direction):
        # Stop at 100 mm so a dense high canopy cannot hide a bare base.
        rays = np.broadcast_to(direction, points.shape).astype("f4").copy()
        hit = scene.run(points, rays, dists=np.full(len(points), .105, "f4"), query="OCCLUDED")
        return (hit >= 0).mean()

    assert cover(soil, [0, 0, 1]) > (.15 if sparse else .42)
    # Dense leaves at the lip alone must not mask a gap around the stems.
    distance = np.linalg.norm(xy[:, None] - np.asarray(plants)[None, :, :2], axis=2)
    near_roots = soil[distance.min(axis=1) < .065]
    assert cover(near_roots, [0, 0, 1]) > (.25 if sparse else .65)
    for side in (-1, 1):
        end = soil[soil[:, 0] * side > .13]
        assert cover(end, [2 * side, -.55, 1]) > .17


@pytest.mark.parametrize("seed,leaf_pose,side,density", [
    (0, 0, 1, .5), (0, 1, 1, .5), (2, 0, 1, .5),
    (1, 0, -1, 1.), (1, 1, -1, 1.), (3, 1, 1, 1.),
])
def test_low_leaf_spans_the_open_corner_of_the_end_tray(seed, leaf_pose, side, density):
    # The supply line used to lift this entire fan. Look back from the
    # service end at the front corner, without neighbouring modules.
    levels, _ = crop_patch(seed=seed, density=density, leaf_pose=leaf_pose)
    # Long blades can turn back behind the fork or curl towards the
    # centre of the module. Check the tip at both exposed end walls.
    v = levels[0][0]
    tips = v[(v[:, 13] == 13) & (v[:, 9] == 1), :3]
    assert np.any((side * tips[:, 0] > .235) & (tips[:, 1] > .082) & (tips[:, 1] < .20)
                  & (tips[:, 2] > 0) & (tips[:, 2] < .025))
    scene = _blade_backs(levels[0])
    xy = np.mgrid[.13:.234:.005, .115:.19:.005].reshape(2, -1).T
    soil = np.column_stack((xy, np.full(len(xy), -.005))).astype("f4")
    soil[:, 0] *= side
    eye = np.array([side * .55, -.14, .195], "f4")
    hit = scene.run(soil, eye - soil, dists=np.ones(len(soil), "f4"), query="OCCLUDED")
    assert (hit >= 0).mean() > .30


def test_full_trifoliates_retain_both_upright_and_outward_growth():
    # Evaluate a real one-metre pair. The 2+3 crown arrangement must stay
    # inside the original 287 mm envelope and leave room for the return pipe.
    crowns = []
    tiers = []
    established = {}
    for d in (0., .5, 1.):
        leaves, area, count = [], 0., 0
        for seed in (0, 1):
            levels, meta = crop_patch("strawberry", d, seed)
            if d == 0.:
                crowns.append(meta["plants"])
            assert meta["plants"] == crowns[seed]
            assert meta["leaf_count"] % 3 == 0
            count += meta["leaf_count"]
            area += meta["leaf_area_m2"]
            _check_low_cover(levels[0], meta["plants"], sparse=d == 0.)
            for v, idx in levels:
                assert v[:, 2].max() <= .287 and v[:, 1].min() >= -.055
                assert np.min((v[:, 1] - .082)**2 + (v[:, 2] + .022)**2) >= .022**2
            v = levels[0][0]
            cell = (v[:, 6:8] * 8).astype(int) @ [1, 8]
            back = v[(cell >= 48) & (cell <= 51) & (v[:, 13] == 13)]
            leaves.append(back)
            # Added shoots must preserve the entire established crown,
            # even when two trifoliates share the same spring.
            for joint in np.unique(back[:, 8]):
                rows = back[back[:, 8] == joint]
                if d == 0.5:
                    established[seed, joint] = rows
                if d == 1.0:
                    prior = established[seed, joint]
                    np.testing.assert_array_equal(rows[:len(prior)], prior)
        tiers.append((count, area))
    assert sum(map(len, crowns)) == 5
    assert np.all(np.diff(tiers, axis=0) > 0)
    blades = np.concatenate(leaves)
    assert np.quantile(blades[:, 2], .90) > .245
    assert np.any((blades[:, 1] < -.015) & (blades[:, 2] > .08))


def test_thin_rim_on_a_compressed_single_crown():
    levels, meta = crop_patch(seed=6, length=0.25, density=1., overhang=0.012)
    assert len(meta["plants"]) == 1
    for vertices, indices in levels:
        assert vertices[:, 1].min() >= -0.012
        _check_mesh(vertices, indices, meta)


@pytest.mark.parametrize("overhang,seed,density,leaf_pose",
                         [(0.030, 5, 0.5, 0), (0.030, 5, 0.5, 1), (0.047, 1, 1.0, 0),
                          (0.047, 1, 1.0, 1), (0.055, 5, 0.5, 0)])
def test_fruit_and_flower_edges_miss_blades(overhang, seed, density, leaf_pose):
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    levels, stats = crop_patch(seed=seed, overhang=overhang, density=density, leaf_pose=leaf_pose)
    assert stats["overhang_m"] <= overhang
    for vertices, indices in levels:
        faces = indices.reshape(-1, 3)
        v = vertices[faces[:, 0]]
        tile = np.floor(v[:, 6:8] * 8) @ [1, 8]
        kind = v[:, 13]
        leaves = (kind == 3) & np.isin(tile, [TILES.index(f"foliar{i}") for i in range(4)])
        organs = (kind == 4) | (tile == TILES.index("petal"))
        assert leaves.any() and organs.any()
        scene = EmbreeScene()
        TriangleMesh(scene, np.ascontiguousarray(vertices[:, :3]), faces[leaves].astype("i4"))
        tri = faces[organs]
        edges = np.stack((tri, np.roll(tri, -1, axis=1)), axis=2).reshape(-1, 2)
        p, q = vertices[edges, :3].transpose(1, 0, 2)
        hits = scene.run(np.ascontiguousarray(p), np.ascontiguousarray(q - p),
                         dists=np.full(len(p), 0.999, dtype="f4"), query="OCCLUDED")
        assert (hits < 0).all()
