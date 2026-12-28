"""Round-trip the display kit and check its clearances in the installed frame."""

import json

import cv2
import numpy as np
import pytest

from visual_simulation.ue.hard_surface import Mesh
from visual_simulation.ue.industrial import _channel
from visual_simulation.ue.site_art import export_site


@pytest.fixture(scope="module")
def kit(tmp_path_factory):
    root = tmp_path_factory.mktemp("site-art")
    path = export_site(root)
    manifest = json.loads(path.read_text(encoding="utf-8"))
    assert manifest["library"] == "site-art-v1" and manifest["units"] == "m"
    data = (path.parent / "geometry.bin").read_bytes()
    offset, meshes = 0, []
    for item in manifest["meshes"]:
        assert item["offset"] == offset
        v = np.frombuffer(data, "<f4", 14 * item["vertices"], offset).reshape(-1, 14)
        offset += v.nbytes
        ids = np.frombuffer(data, "<u4", item["indices"], offset)
        offset += ids.nbytes
        assert ids.size % 3 == 0 and ids.max() < len(v)
        assert np.isfinite(v).all()
        meshes.append((v, ids))
    assert offset == len(data)
    parts = {}
    for part in manifest["parts"]:
        assert part["name"] not in parts
        parts[part["name"]] = part, [meshes[i] for i in (part["mesh"], *part["lods"])]
    return path.parent, parts


def test_cross_section_perimeter_uses_only_the_rolled_profile():
    """X is assigned per band after the YZ perimeter has been measured."""
    m = Mesh()
    _channel(m, -1., 1., -.255, -.096, .007, .026, "tray", .0014, .0007)
    v, _ = m.finish()
    profile = v[:34:2]
    distance = np.linalg.norm(np.diff(profile[:, 1:3], axis=0), axis=1)
    width = v[1, 0] - v[0, 0]
    uv = profile[:, 7] * 8 / .95
    np.testing.assert_allclose(np.diff(uv), distance / width, atol=1.e-6)


def test_display_library_is_separate_and_never_replaces_an_existing_site(kit):
    folder, parts = kit
    with pytest.raises(FileExistsError):
        export_site(folder.parent)
    assert {p.name for p in folder.iterdir()} == {"scene.json", "geometry.bin", "slab-fine.png", "slab-relief.png"}
    assert {"deck", "cap", "end", "fan", "wall", "door", "roof", "rail", "return",
            "post", "foot", "post05", "post01", "cleat", "riser", "power", "tray"} <= parts.keys()
    for name, (part, levels) in parts.items():
        assert part["center"] == [0, 0, 0] and not part["body"]
        if not name.startswith("crop-"):
            assert not part["count"]
        for lod, (v, ids) in enumerate(levels):
            t = ids.reshape(-1, 3)
            a, b, c = v[t, :3].transpose(1, 0, 2)
            n = v[t, 3:6].mean(axis=1)
            assert np.all(np.sum(np.cross(b - a, c - a) * n, axis=1) > 0), (name, lod)
            np.testing.assert_allclose(np.linalg.norm(v[:, 3:6], axis=1), 1., atol=1.e-6)
            if part["texture"] == "hall.jpg":
                uv = v[:, 6:8] * 8
                assert np.all(np.ptp(np.floor(uv[t]), axis=1) == 0)
                assert abs(uv % 1 - .5).max() <= .475001


@pytest.mark.parametrize("suffix, depth, first, pitch", [
    ("", .350, .030, .120), ("-55", .275, .016, .120),
    ("-50", .250, .016, .1075), ("-45", .225, .016, .095),
])
def test_tubes_keep_their_diameter_and_circuit_at_all_distances(kit, suffix, depth, first, pitch):
    _, parts = kit
    part, levels = parts["lamp" + suffix]
    assert len(levels) == 3
    assert len(part["fixtures"]) == 3
    for i, fixture in enumerate(part["fixtures"]):
        y = first + i * pitch
        assert fixture["outer"] is (i == 0)
        np.testing.assert_allclose(fixture["center"], [0, y, -.046])
        assert fixture["height"] == .026 and fixture["width"] == pytest.approx(1.890)
        assert fixture["group"] == 0
        if i == 1:
            assert fixture["shoulder_span"] == pytest.approx(2 * (first + pitch))
        for v, _ in levels:
            p = v[(v[:, 13] == 2) & (abs(v[:, 1] - y) < .04)]
            assert np.all(p[:, 9] > .5)
            np.testing.assert_allclose(np.ptp(p[:, :2], axis=0), [1.890, .026], atol=1.e-6)
            radius = np.linalg.norm(p[:, 1:3] - [y, -.033], axis=1)
            np.testing.assert_allclose(radius, .013, atol=1.e-6)
    for v, _ in levels + parts["power" + suffix][1]:
        assert v[:, 1].min() >= 0 and v[:, 1].max() < depth
        # The cable gland seats through the rear web. Neither the cable tray
        # nor the emitting assembly can pass through the upright or the cleat.
        at_column = (abs(v[:, 0]) > .978) & (v[:, 1] < .044)
        assert np.all(v[at_column, 1] >= .0429)
    # Hiding the optional harness must leave all emitting surfaces in place.
    assert {name for name, (_, levels) in parts.items() if (levels[0][0][:, 13] == 2).any()} == {
        "lamp", "lamp-55", "lamp-50", "lamp-45", "ceiling"}
    top, = parts["ceiling"][0]["fixtures"]
    np.testing.assert_allclose(top["center"], [.75, .15, -.191])


def test_shared_rack_joins_without_crossing_the_other_face(kit):
    _, parts = kit
    for name in ("lamp", "power", "post", "riser", "cleat", "tray",
                 "bed", "bed-1", "bed-2", "irrigation", "irrigation-1", "irrigation-2"):
        for v, _ in parts[name][1]:
            assert v[:, 1].min() >= 0 and v[:, 1].max() < .35, name
    assert parts["fan"][1][0][0][:, 0].min() >= -.28
    assert parts["fan"][1][0][0][:, 0].max() <= 0
    # The standard 3.20 m post and the variable-height 50 and 10 cm stamps
    # have the same two slots at every 50 mm step.
    for name, height in (("post", 3.2), ("post05", .5), ("post01", .1)):
        v, _ = parts[name][1][0]
        assert v[:, 2].max() == pytest.approx(height)
        punched = v[(v[:, 1] > .0013) & (v[:, 1] < .0035) & (abs(v[:, 0]) < .016)]
        assert len(np.unique((punched[:, 2] / .05).astype(int))) == round(height / .05)


def test_crops_stay_clear_of_the_assembled_post_and_white_fruit_support(kit):
    _, parts = kit
    for species in ("strawberry", "lettuce", "tomato"):
        for seed in range(9):
            bindings = []
            for tier in range(3):
                name = f"crop-{species}-{tier}-{seed}"
                part, levels = parts[name]
                assert len(levels) == 4
                assert part["count"] == len(part["joints"]) > 0
                bindings.append(part["joints"])
                count = 2 + seed % 2 if species == "strawberry" else 2
                assert len(part["plants"]) == (1 if seed >= 6 else count)
                for v, _ in levels:
                    x, y, z = v[:, :3].T
                    assert y.min() >= -.055
                    assert z.max() <= (.287 if species == "strawberry" else .220)
                    assert np.all((v[:, 8] >= 0) & (v[:, 8] < part["count"]))
                    edge = .125 if seed >= 6 else .25
                    assert not ((abs(abs(x) - edge) < .022) & (y >= 0) & (y < .044)).any()
                    if species == "strawberry":
                        assert np.min(np.hypot(y - .082, z + .022)) >= .022
            assert bindings[0] == bindings[1] == bindings[2]


def test_alternate_strawberry_leaves_keep_each_plant_and_its_animation_anchors(kit):
    folder, parts = kit
    manifest = json.loads((folder / "scene.json").read_text(encoding="utf-8"))
    assert manifest["strawberry_leaf_poses"] == 2
    names = {f"crop-strawberry-{tier}-{seed}" for tier in range(3) for seed in range(6)}
    assert {name for name in parts if name.endswith("-leaf")} == {name + "-leaf" for name in names}
    meshes = [i for p in manifest["parts"] for i in (p["mesh"], *p["lods"])]
    for name in sorted(names):
        original, base = parts[name]
        other, alternate = parts[name + "-leaf"]
        assert all(meshes.count(i) == 1 for i in (other["mesh"], *other["lods"]))
        for key in ("crop", "seed", "density", "spacing_m", "plants", "count", "joints",
                    "flowers", "decorative_flowers", "berries"):
            assert original[key] == other[key], (name, key)
        assert len(base) == len(alternate) == 4
        leaf = np.array([j["kind"] == "leaf" for j in original["joints"]])
        roots = np.float32([j["root"] for j in original["joints"]])
        axes = np.float32([j["tip"] for j in original["joints"]]) - roots
        axes /= np.linalg.norm(axes, axis=1, keepdims=True)
        for (a, _), (b, _) in zip(base, alternate):
            # Wind may change each petiole independently. Recompute its lever
            # from the unchanged physical axis and the new rendered position.
            ids = b[:, 8].astype(int)
            np.testing.assert_array_equal(np.unique(b[:, 8]), np.arange(len(roots)))
            np.testing.assert_allclose(b[:, 10:13], np.cross(axes[ids], b[:, :3] - roots[ids]), atol=1e-7)
            np.testing.assert_array_equal(a[~leaf[a[:, 8].astype(int)]], b[~leaf[ids]])
            assert not np.array_equal(a[:, :3], b[:, :3]), name
            x, y, z = b[:, :3].T
            assert y.min() >= -.055 and z.max() <= .287
            assert not ((abs(abs(x) - .25) < .022) & (y >= 0) & (y < .044)).any()
            assert np.min(np.hypot(y - .082, z + .022)) >= .022


def test_fruiting_patterns_keep_identity_and_cover_both_crown_counts(kit):
    folder, parts = kit
    seeds = json.loads((folder / "scene.json").read_text(encoding="utf-8"))["strawberry_truss_seeds"]
    assert len(set(seeds)) == len(seeds) == 6
    red = set()
    for slot, seed in enumerate(seeds):
        plants = 2 + slot % 2
        variants = [parts[f"crop-strawberry-{tier}-{slot}-truss"][0] for tier in range(3)]
        first = variants[0]
        assert first["seed"] == seed and len(first["plants"]) == plants
        for key in ("plants", "joints", "flowers", "decorative_flowers", "berries"):
            assert all(v[key] == first[key] for v in variants)
        if any(fruit["stage"] == "ripe" for fruit in first["berries"]):
            red.add(plants)
    assert red == {2, 3}


@pytest.mark.parametrize("plants", [2, 3])
def test_row_can_break_fruit_and_flower_runs_on_either_tray(kit, plants):
    _, parts = kit
    for tier in range(3):
        groups = [p for key, (p, _) in parts.items()
                  if key.startswith(f"crop-strawberry-{tier}-") and len(p["plants"]) == plants]
        assert len(groups) == 9
        counts = [(len(p["berries"]), len(p["flowers"]) + len(p["decorative_flowers"])) for p in groups]
        assert (0, 0) in counts
        assert any(not fruit and blooms for fruit, blooms in counts)
        assert any(fruit >= 2 * plants for fruit, _ in counts)
        assert all(0. <= p["compactness"] <= 1. for p in groups)
        # A vegetative section can be either lush or recessed.
        quiet = [p["compactness"] for p in groups if not p["berries"]]
        assert max(quiet) - min(quiet) > .45


@pytest.mark.parametrize("tier", [1, 2])
def test_compact_silhouettes_recede_at_full_vigor_without_scaling_the_tray(kit, tier):
    _, parts = kit
    for slot in range(6):
        key = f"crop-strawberry-{tier}-{slot}"
        base, levels = parts[key]
        compact, alternate = parts[key + "-leaf"]
        assert base["leaf_count"] == compact["leaf_count"]
        assert base["joints"] == compact["joints"] and base["plants"] == compact["plants"]
        for (v, _), (w, _) in zip(levels, alternate):
            def outline(vertices):
                tile = np.floor(vertices[:, 6:8] * 8) @ [1, 8]
                blades = vertices[(tile >= 48) & (tile <= 51)]
                return blades[:, 2].max(), -blades[:, 1].min()

            high, reach = outline(v)
            low, inset = outline(w)
            assert high - low > .03
            assert reach - inset > .008


@pytest.mark.parametrize("tier", [0, 1, 2])
def test_aisle_edge_includes_both_recessed_and_outstretched_fans(kit, tier):
    _, parts = kit
    for plants in (2, 3):
        group = [(p, levels) for name, (p, levels) in parts.items()
                 if name.startswith(f"crop-strawberry-{tier}-") and len(p["plants"]) == plants]
        for lod in range(4):
            reaches = []
            for part, levels in group:
                v, _ = levels[lod]
                # The buds on fruit trusses also sample a green foliar tile.
                whorl = np.array([j["kind"] == "leaf" for j in part["joints"]])
                tile = np.floor(v[:, 6:8] * 8) @ [1, 8]
                blade = whorl[v[:, 8].astype(int)] & (tile >= 48) & (tile <= 51)
                reaches.append(-v[blade, 1].min())
            assert min(reaches) < -.009
            assert .035 < max(reaches) <= .055


def test_strawberry_organ_selection_keeps_complete_blades_and_pedicels(kit):
    _, parts = kit
    for name, (part, levels) in parts.items():
        if not name.startswith("crop-strawberry-"):
            continue
        spans = part["organ_spans"]
        assert 0 < len(spans["basal"]) < 255
        for key in ("flowers", "decorative_flowers", "berries"):
            assert len(spans[key]) == len(part[key])
        for lod, (v, indices) in enumerate(levels):
            # No triangle may bridge the part of a branch omitted by the
            # display sliders and the stalk or other organs left behind.
            owners = np.zeros(len(v), dtype=np.int32)
            label = 0
            for key, organs in spans.items():
                for i, levels_by_organ in enumerate(organs):
                    a, b = levels_by_organ[lod]
                    assert 0 <= a < b <= len(v) and not owners[a:b].any()
                    label += 1
                    owners[a:b] = label
                    points = v[a:b]
                    if key == "basal":
                        assert points[:, 1].min() > .023
                        assert points[:, 2].max() < .143 and points[:, 2].mean() < .097
                        assert not np.any(points[:, 13] == 4)
                    else:
                        assert np.all(points[:, 8] == part[key][i]["joint"])
                        assert np.any(points[:, 13] == 4) == (key == "berries")
            assert not np.ptp(owners[indices.reshape(-1, 3)], axis=1).any()


@pytest.mark.parametrize("tier,leaves,area", [(1, 1113, 11.60), (2, 1677, 18.10)])
def test_outer_leaves_form_gaps_and_groups_without_thinning_the_canopy(kit, tier, leaves, area):
    """Measure the fitted blades, not just the choices made before clearance."""
    _, parts = kit
    counts, hanging = [], []
    total, surface = 0, 0.
    for name, (part, levels) in parts.items():
        if not name.startswith(f"crop-strawberry-{tier}-") or len(part["plants"]) == 1:
            continue
        crowns = {tuple(root): 0 for root in part["plants"]}
        v = levels[0][0]
        # Each sealed blade has one contiguous back, bounded by front and rim.
        backs = v[:, 13] == 13
        starts, ends = np.flatnonzero(np.diff(backs)).reshape(-1, 2).T + 1
        assert len(starts) == part["leaf_count"]
        total += len(starts)
        surface += part["leaf_area_m2"]
        for start, end in zip(starts, ends):
            blade = v[start:end]
            base = blade[blade[:, 9] == blade[0, 9], :3].mean(axis=0)
            tip = blade[blade[:, 9] == 1., :3].mean(axis=0)
            # A blade reaching the aisle lip, descending at least 30 mm
            # into the lowest 65 mm of the canopy. Exclude basal soil cover.
            if blade[:, 1].min() < .005 and tip[2] < .065 and base[2] - tip[2] > .030:
                joint = part["joints"][int(blade[0, 8])]
                crowns[tuple(joint["root"])] += 1
                hanging.append(tip - base)
        counts.extend(crowns.values())

    assert total == leaves and surface == pytest.approx(area, rel=.03)
    assert .25 <= counts.count(0) / len(counts) <= .65
    assert 1 in counts and max(counts) >= 3
    # Long and short blades, sweeping both ways along the bed.
    low, high = np.quantile(np.linalg.norm(hanging, axis=1), [.1, .9])
    assert high - low > .04
    left, right = np.quantile(np.asarray(hanging)[:, 0], [.1, .9])
    assert left < -.04 and right > .04


def test_strawberry_neighbours_do_not_intersect_across_mixed_lods(kit):
    """Trace both directions across every two-crown / three-crown boundary."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    def boundary(v, faces, side):
        # Each patch extends at most 5 cm past the seam. Keep every triangle
        # touching that band, and translate the seam to the same origin.
        assert np.abs(v[:, 0]).max() < .30
        faces = faces[(side * v[faces, 0] >= .20).any(axis=1)]
        ids, remap = np.unique(faces.ravel(), return_inverse=True)
        points = v[ids, :3].copy()
        points[:, 0] -= side * .25
        triangles = remap.reshape(-1, 3).astype('i4')
        scene = EmbreeScene()
        TriangleMesh(scene, points, triangles)
        edges = np.stack((triangles, np.roll(triangles, 1, axis=1)), axis=-1).reshape(-1, 2)
        a, b = np.unique(np.sort(edges, axis=1), axis=0).T
        return scene, points[a], points[b] - points[a], np.ones(len(a), dtype='f4')

    _, parts = kit
    edges = {}
    for name, (part, levels) in parts.items():
        if not name.startswith("crop-strawberry-") or len(part["plants"]) == 1:
            continue
        for lod, (v, ids) in enumerate(levels):
            for side in (-1, 1):
                edges[name, lod, side] = boundary(v, ids.reshape(-1, 3), side)
    assert len(edges) == 18 * 3 * 4 * 2
    for (name, lod, side), (_, origin, vector, length) in edges.items():
        for (other, level, end), (scene, *_) in edges.items():
            if side == end or len(parts[name][0]["plants"]) == len(parts[other][0]["plants"]):
                continue
            hits = scene.run(origin, vector, dists=length, query='OCCLUDED')
            assert np.all(hits < 0), (name, lod, side, other, level)


@pytest.mark.parametrize("channel", ["fine", "relief"])
def test_epoxy_has_a_shared_edge_for_every_pair_of_neighbours(kit, channel):
    folder, _ = kit
    atlas = cv2.imread(str(folder / f"slab-{channel}.png"))
    for row in np.vsplit(atlas, 2):
        tiles = [a[16:-16, 16:-16] for a in np.hsplit(row, 3)]
        for a in tiles:
            for b in tiles:
                np.testing.assert_array_equal(a[0], b[-1])
                np.testing.assert_array_equal(a[:, 0], b[:, -1])
        assert not np.array_equal(tiles[0], tiles[1])


def test_damp_patches_close_before_the_tile_edge(kit):
    folder, _ = kit
    atlas = cv2.imread(str(folder / "slab-relief.png"))
    for row in np.vsplit(atlas, 2):
        for tile in np.hsplit(row, 3):
            # Average the grain over 6 cm to distinguish a pool from one
            # smooth fleck. A dry strip prevents a sliced highlight at a join.
            rough = tile[16:-16, 16:-16, 1]
            wet = cv2.GaussianBlur(rough, (21, 21), 5) < 110
            assert wet.any()
            assert not wet[:20].any() and not wet[-20:].any()
            assert not wet[:, :20].any() and not wet[:, -20:].any()


def _check_coverage(mesh, axis, normal, limit, samples):
    """Project the room-facing triangles onto the two axes of the join."""
    v, ids = mesh
    faces = v[ids.reshape(-1, 3)]
    front = (normal * faces[:, :, axis + 3] > .99) & (abs(faces[:, :, axis]) < limit)
    a = np.delete(faces[front.all(axis=1), :, :3], axis, axis=2)
    direction = np.roll(a, -1, axis=1) - a
    for point in samples:
        delta = point - a
        side = direction[:, :, 0] * delta[:, :, 1] - direction[:, :, 1] * delta[:, :, 0]
        assert ((side >= -1.e-9).all(axis=1) | (side <= 1.e-9).all(axis=1)).any(), point


def test_recessed_doors_and_perpendicular_wall_ends_close_at_the_hall_boundary(kit):
    _, parts = kit
    # Check both door leaves and the two shorter returns under the cabinets.
    door = parts["door"][1][0]
    sill = [(x, y) for x in (-.100, -.068, -.038, -.001) for y in (-.85, -.18, .18, .85)]
    sill += [(x, y) for x in (-.052, -.024, -.001) for y in (-1.20, 1.20)]
    _check_coverage(door, 2, 1, .041, sill)
    wall = parts["wall"][1][0]
    ends = [(x, z) for x in (-.9995, .9995) for z in (.12, .30, 1.55, 2.40, 3.43)]
    _check_coverage(wall, 1, -1, .0001, ends)


def test_floor_and_track_endpoints_are_clear_of_the_print_plane(kit):
    folder, parts = kit
    floor = cv2.imread(str(folder / "slab-fine.png"))
    surface = cv2.imread(str(folder / "slab-relief.png"))
    assert floor.shape == surface.shape
    rows = np.split(floor, 2)
    assert rows[0].mean() > rows[1].mean() + 20
    assert surface[:, :, 1].std() > 10
    for suffix in ("", "-1", "-2"):
        for row, site in enumerate(("floor", "floor-jiande")):
            v, _ = parts[site + suffix][1][0]
            np.testing.assert_allclose(v[:, 2], -.0003)
            np.testing.assert_allclose(np.ptp(v[:, :2], axis=0), (2.8, 1.7))
            assert np.all((v[:, 7] * 2).astype(int) == row)
    rail, _ = parts["rail"][1][0]
    np.testing.assert_allclose(np.ptp(rail[:, :3], axis=0), [2., .045, .035])
    turn, _ = parts["return"][1][0]
    assert turn[:, 0].min() > 0 and turn[:, 0].max() <= .090001
    assert turn[:, 2].min() > -1.e-6 and turn[:, 2].max() <= .035001
    for sign in (-1, 1):
        seam = turn[(turn[:, 0] > .08999) & (turn[:, 1] * sign > 0), 1:3]
        np.testing.assert_allclose(np.ptp(seam, axis=0), [.045, .035], atol=1.e-6)
        np.testing.assert_allclose(np.mean(seam, axis=0), [sign * .19, .0175], atol=.001)
