"""Check the rendered bay against the physical rig, drillings and light circuits."""

from random import Random

import numpy as np
import pytest

from visual_simulation.factory import checked_asset
from visual_simulation.factory.rig import Rig
from visual_simulation.factory.textures import crop_palette
from visual_simulation.ground import Ground
from visual_simulation.ue.industrial import SAMPLE_ENDS, _hose_path, industrial_meshes


@pytest.fixture(scope="module")
def bay():
    world = Ground("strawberry_fuyang").scene["world"]
    hall = Rig(checked_asset(world, "hall"), world["origin"])
    meshes, lamps = industrial_meshes(hall, world["crop"], sample=True)
    return hall, meshes, lamps


def test_light_rectangles_match_visible_diffusers(bay):
    """Match each rectangular source to the downward projection of one real diffuser."""
    hall, meshes, lamps = bay
    circuits = []
    triangles = []
    for part in hall.parts:
        if part.name not in meshes:
            continue
        v, i = meshes[part.name]
        faces = i.reshape(-1, 3)
        glass = faces[v[faces[:, 0], 13] == 2]
        if not len(glass):
            continue
        assert np.all(v[glass, 13] == 2)
        assert np.all(np.ptp(v[glass, 8], axis=1) == 0)
        if part.name == "roof":
            assert np.all(v[glass, 5] == -1)
            assert np.all(v[glass, 9] == 0)
        else:
            tube = v[v[:, 13] == 2]
            assert (tube[:, 9] > .5).all()
            assert (tube[:, 5] > 0).any()  # Emitting arc extends above both side tangents.
            np.testing.assert_allclose(tube[:, 3], 0)
        circuits.extend(v[glass[:, 0], 8])
        triangles.extend(v[glass, :3] + part.center)
    tri = np.asarray(triangles, dtype=float)
    center = tri.mean(axis=1)
    covered = np.zeros(len(tri), dtype=int)
    # Two complete bays and two half-bays, three strips each. The room has two overhead lights.
    np.testing.assert_array_equal(np.bincount([lamp["group"] for lamp in lamps]), [12] * 12 + [2])
    for light in lamps:
        group, position = light["group"], np.asarray(light["center"])
        size = np.array([light["width"], light["height"], 0])
        if group != 12:
            assert (position[1] > 0) == (group < 6)
            assert int((position[2] - .235) // .5) == group % 6
        assert 4 <= position[0] - size[0] / 2 < position[0] + size[0] / 2 <= 10
        keep = np.all(abs(center[:, :2] - position[:2]) <= size[:2] / 2 + 2e-6, axis=1)
        keep &= abs(center[:, 2] - position[2]) <= size[1] + 2e-6
        assert np.all(np.asarray(circuits)[keep] == group)
        covered[keep] += 1
        shape = tri[keep]
        if group != 12:
            radius = .013
            axis = position[1:] + [0, radius]
            np.testing.assert_allclose(np.linalg.norm(shape[:, :, 1:] - axis, axis=2), radius, atol=1e-6)
            # Only the lower hemisphere contributes to the projected area.
            shape = shape[shape[:, :, 2].max(axis=1) <= axis[1] + 2e-6]
            shape[:, :, 2] = position[2]
        np.testing.assert_allclose(shape.min(axis=(0, 1)), position - size / 2, atol=2e-6)
        np.testing.assert_allclose(shape.max(axis=(0, 1)), position + size / 2, atol=2e-6)
        a, b, c = shape.transpose(1, 0, 2)
        area = -np.cross(b - a, c - a)[:, 2].sum() / 2
        assert np.isclose(area, size[0] * size[1], rtol=1e-5)
    assert np.all(covered == 1)


def test_grow_tubes_hang_below_each_shelf(bay):
    """Both racks have three close, equally spaced runs projecting below each deck."""
    _, _, lamps = bay
    for group in range(12):
        tier = group % 6
        deck = .235 + (tier + 1) * .5 - (.045 if tier == 5 else .1245)
        row = np.array([light["center"] for light in lamps if light["group"] == group])
        for x in np.unique(row[:, 0]):
            bank = row[row[:, 0] == x]
            np.testing.assert_allclose(np.sort(abs(bank[:, 1])), [.53, .65, .77])
            np.testing.assert_allclose(deck - bank[:, 2], .046)
            shoulder, = (light for light in lamps if light["group"] == group
                         and light["center"][0] == x and "shoulder_span" in light)
            np.testing.assert_allclose(shoulder["center"], bank.mean(axis=0))
            assert np.isclose(shoulder["shoulder_span"], .30)


def test_light_clearance_and_ceiling_returns(bay):
    """Check the outgoing rays at each diffuser and the old gaps at the tops of the walls."""
    pytest.importorskip("embreex")
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    hall, meshes, lamps = bay
    scene = EmbreeScene()
    for part in hall.parts:
        if part.name in meshes:
            v, i = meshes[part.name]
            TriangleMesh(scene, v[:, :3] + part.center, i.astype("i4").reshape(-1, 3))

    # Shoot through the gap between the original wall ribs and the inset wall skin.
    openings = [(6.4, y, 3.5) for y in (-1.7075, 1.7075)] + [(x, .32, 3.61) for x in SAMPLE_ENDS]
    eye = np.tile(np.float32([6.4, 0, 3.36]), (len(openings), 1))
    assert np.all(scene.run(eye, np.float32(openings) - eye) >= 0)

    # The 86 mm ducts continue past both ends of the racks to the wall sleeves.
    stations = [SAMPLE_ENDS[0] + .2, SAMPLE_ENDS[1] - .2]
    below = np.float32([(x, y, 3.5) for x in stations for y in (-.57, .57)])
    up = np.tile(np.float32([0, 0, 1]), (len(below), 1))
    underside = below[:, 2] + scene.run(below, up, query="DISTANCE")
    np.testing.assert_allclose(underside, 3.66 - .043, atol=1e-6)

    grid = np.array([(u, v, -.002) for u in np.linspace(-.49, .49, 23) for v in (-.49, 0, .49)])
    rays = np.vstack([light["center"] + grid * [light["width"], light["height"], 1] for light in lamps])
    down = np.tile(np.float32([0, 0, -1]), (len(rays), 1))
    distance = scene.run(rays.astype("f4"), down, query="DISTANCE")
    target = [.235 + .5 * (light["group"] % 6) if light["group"] < 12 else 0. for light in lamps]
    assert np.all(rays[:, 2] - distance <= np.repeat(target, len(grid)) + 2e-6)


def test_hardware_preserves_aisle_and_face_orientation(bay):
    """Reject protrusions into the calibrated free aisle and inverted bends in narrow hoses."""
    hall, meshes, _ = bay
    for part in hall.parts:
        if part.name not in meshes:
            continue
        assert not part.count
        assert part.name.startswith(("post-", "bed-", "lights-", "roof"))
        v, i = meshes[part.name]
        assert v.shape[1] == 14 and v.dtype == np.dtype("<f4") and i.dtype == np.dtype("<u4")
        assert np.isfinite(v).all()
        if part.name != "roof":
            xyz = v[:, :3] + part.center
            assert xyz[:, 0].min() >= 4 and xyz[:, 0].max() <= 10
            assert abs(xyz[:, 1]).min() >= .5 - 1e-6
            assert abs(xyz[:, 1]).max() <= 1.2 + 1e-6
        faces = i.reshape(-1, 3)
        uv = 8 * v[:, 6:8]
        tile = np.floor(uv)
        assert np.all(np.ptp(tile[faces], axis=1) == 0)
        assert np.all(abs(uv - tile - .5) <= .475001)
        a, b, c = v[faces, :3].transpose(1, 0, 2)
        normals = v[faces, 3:6].mean(axis=1)
        np.testing.assert_allclose(np.linalg.norm(v[:, 3:6], axis=1), 1., atol=1e-6)
        assert np.all(np.sum(np.cross(b - a, c - a) * normals, axis=1) > 0)


def test_perforated_web_matches_the_zinc_pattern(bay):
    """The 80 x 100 mm finish must follow the pair of 50 mm punches on both racks."""
    hall, meshes, _ = bay
    stamp = [list(crop_palette()).index(name) for name in ("post", "enamel")]
    for part in hall.parts:
        if part.name not in meshes or not part.name.startswith("post-"):
            continue
        v, i = meshes[part.name]
        tile_uv = v[:, 6:8] * 8
        web = np.isin(tile_uv.astype(int) @ [1, 8], stamp)
        assert web.any() and np.all(v[web, 13] == 1)
        u, vertical = ((tile_uv[web] % 1 - .025) / .95).T
        np.testing.assert_allclose(abs(v[web, 0]), abs(u - .5) * .080, atol=1e-6)
        height = v[web, 2] + part.center[2]
        repeat = (height - .014) / .1 + vertical
        np.testing.assert_allclose(repeat, np.rint(repeat), atol=3e-6)

        # At the wide end of the two slots, a centre web must still separate the holes.
        faces = i.reshape(-1, 3)
        xz = v[faces[web[faces[:, 0]]], :3][..., ::2]
        edge = np.roll(xz, -1, axis=1) - xz
        sample = np.array([[-.011, .038], [0, .038], [.011, .038]]) - [0, part.center[2]]
        ray = sample[:, None, None] - xz
        side = edge[..., 0] * ray[..., 1] - edge[..., 1] * ray[..., 0]
        hit = ((side >= 0).all(axis=2) | (side <= 0).all(axis=2)).any(axis=1)
        np.testing.assert_array_equal(hit, [False, True, False])


def test_drip_lines_keep_both_fittings_and_avoid_the_main():
    """Check the entire segment between successive knots, including each low return."""
    low_points = []
    curls = []
    for length in (68, 100, 146):
        for route in ("arc", "front", "rear", "coil"):
            for reverse in (False, True):
                path = _hose_path(length, route, Random(f"{length}-{route}-{reverse}"), reverse)
                np.testing.assert_allclose(path[[0, -1]], [[0, 63, -71], [length, 89, -51]], atol=1e-6)
                assert path[:, 1].min() - 2.1 > 46  # Deepest hanging fruit, relative to the aisle.
                yz = path[:, 1:]
                delta = np.diff(yz, axis=0)
                for axis, radius in (([63, -89], 8), ([82, -22], 22)):
                    offset = yz[:-1] - axis
                    t = np.clip(-np.sum(offset * delta, axis=1) / np.sum(delta**2, axis=1), 0, 1)
                    gap = np.linalg.norm(offset + t[:, None] * delta, axis=1)
                    assert gap.min() > radius + 2.1
                low_points.append(path[np.argmin(path[:, 2]), 0] / length)
                if route == "coil":
                    curls.append(np.any(np.diff(path[:, 0]) < 0))
    assert any(curls)
    assert min(low_points) < .5 < max(low_points)  # The old V put every dip at 52%.


def test_crowns_seated_in_real_tubs(bay):
    """A gap between pots must not strand an organ above the drain."""
    hall, meshes, _ = bay
    earth = list(crop_palette()).index("earth")
    shell = list(crop_palette()).index("shell")
    toppings = [list(crop_palette()).index(name) for name in ("wood", "wrap", "bin")]
    for part in hall.parts:
        if not part.name.startswith("bed-"):
            continue
        plants = "crop-" + part.name.removeprefix("bed-") + "-"
        roots = np.unique([
            root for p in hall.parts if p.name.startswith(plants)
            for kind, root, *_ in hall.organs[p.begin:p.begin + p.count]
            if kind != "fruit" and 4 <= root[0] < 10
        ], axis=0)
        v, i = meshes[part.name]
        tiles = (v[:, 6:8] * 8).astype(int) @ [1, 8]
        faces = i.reshape(-1, 3)
        soil = v[faces[tiles[faces[:, 0]] == earth], :3] + part.center
        assert roots[:, 2].max() < soil[..., 2].min()
        rim = v[tiles == shell, 2].max() + part.center[2]
        assert soil[..., 2].max() < rim
        for material in toppings:
            pieces = v[tiles == material, :3] + part.center
            assert pieces[:, 2].max() < rim
            assert np.all(pieces[:, :2] >= soil[..., :2].min(axis=(0, 1)))
            assert np.all(pieces[:, :2] <= soil[..., :2].max(axis=(0, 1)))
        # Signed edge tests on the actual substrate polygons, not the enclosing boxes.
        edge = np.roll(soil, -1, axis=1) - soil
        ray = roots[:, None, None, :] - soil
        inside = edge[..., 0] * ray[..., 1] >= edge[..., 1] * ray[..., 0]
        assert inside.all(axis=2).any(axis=1).all()
