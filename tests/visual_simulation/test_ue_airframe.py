"""Verify the UE aircraft shell, calibrated lens centres and swept blade UVs."""

import json

import numpy as np
import pytest

from visual_simulation.factory import checked_asset
from visual_simulation.factory.propeller import guard_rails
from visual_simulation.factory.rig import Rig
from visual_simulation.factory.textures import crop_palette
from visual_simulation.scene import load_scene
from visual_simulation.ue.airframe import BLADE, EXPOSURE, GLASS, aircraft_meshes
from visual_simulation.ue.export import export_airframes


@pytest.fixture(scope="module")
def aircraft():
    world = load_scene("strawberry_fuyang")["world"]
    rig = Rig(checked_asset(world, "aircraft"))
    return world, rig, aircraft_meshes(rig)


def test_aircraft_buffers_and_envelope(aircraft):
    """Preserve all local pivots, the original external dimensions and the guard envelope."""
    world, rig, meshes = aircraft
    body = world["body"]
    h = body["hub_xy_m"]
    centers = [[0, 0, 0]] + [[x, y, 0] for x in (-h, h) for y in (-h, h)]
    radii = [body["body_radius_m"]] + [body["rotor_radius_m"]] * 4
    assert meshes.keys() == {part.name for part in rig.parts}
    for part in rig.parts:
        v, indices = meshes[part.name]
        assert v.shape[1] == 14 and v.dtype == np.dtype("<f4") and indices.dtype == np.dtype("<u4")
        assert np.isfinite(v).all()
        faces = indices.reshape(-1, 3)
        assert np.all(np.ptp(v[faces, 13], axis=1) == 0)
        assert np.all(v[v[:, 13] != EXPOSURE, 10:13] == 0)
        tiles = (v[:, 6:8] * 8).astype(int)
        assert np.all(np.ptp(tiles[faces], axis=1) == 0)
        a, b, c = v[faces, :3].transpose(1, 0, 2)
        normals = v[faces, 3:6].mean(axis=1)
        np.testing.assert_allclose(np.linalg.norm(v[:, 3:6], axis=1), 1, atol=1e-6)
        assert np.all(np.sum(np.cross(b - a, c - a) * normals, axis=1) > 0)

        xyz = v[:, :3] + part.center
        inside = np.any(np.linalg.norm(xyz[:, None] - centers, axis=-1) <= radii, axis=1)
        if part.name == "airframe":
            original = rig.meshes[part.mesh][0][:, :3]
            np.testing.assert_allclose(xyz.min(axis=0), original.min(axis=0))
            np.testing.assert_allclose(xyz.max(axis=0), original.max(axis=0))
            for _, mid, size in guard_rails(body):
                inside |= (abs(xyz - mid) <= np.array(size) / 2).all(axis=1)
        assert inside.all(), part.name
        if not part.name.startswith("rotor"):
            camera = "down" if part.name == "airframe" else "gimbal"
            lens = world["cameras"][camera]["offset"]
            assert np.linalg.norm(xyz[v[:, 13] == GLASS] - lens, axis=1).min() < 1e-7


def test_gimbal_clears_fixed_faces_during_levelling(aircraft):
    """Enclose every attitude in one sphere and check the nearest point of each rigid triangle."""
    world, _, meshes = aircraft
    radius = np.linalg.norm(meshes["gimbal"][0][:, :3], axis=1).max()
    fixed, indices = meshes["airframe"]
    tri = fixed[indices.reshape(-1, 3), :3] - world["cameras"]["gimbal"]["offset"]
    edge = np.roll(tri, -1, axis=1) - tri
    normal = np.cross(edge[:, 0], edge[:, 1])
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    # If the projected pole falls outside the face, its nearest point lies on an edge.
    inside = np.all(np.sum(np.cross(tri, edge) * normal[:, None], axis=2) >= 0, axis=1)
    height = abs(np.sum(normal * tri[:, 0], axis=1))
    t = np.clip(-np.sum(edge * tri, axis=2) / np.sum(edge**2, axis=2), 0, 1)
    distance = np.linalg.norm(tri + t[..., None] * edge, axis=2).min(axis=1)
    assert np.all(np.where(inside, height, distance) > radius)


def _check_guard_clearance(fixed, faces, hub, rotor):
    """Cut through the guard at the blade plane, including the long edges between its end caps."""
    heights = fixed[faces, 2] - hub[2]
    cuts = (heights.min(axis=1) < 0) & (heights.max(axis=1) > 0)
    tri = fixed[faces[cuts], :3] - hub
    other = np.roll(tri, -1, axis=1)
    crossed = (tri[:, :, 2] < 0) != (other[:, :, 2] < 0)
    start = tri[crossed]
    edge = other[crossed] - start
    section = start[:, :2] - edge[:, :2] * (start[:, 2:] / edge[:, 2:])
    a, b = section[::2], section[1::2]
    # Exclude the 21 mm hub and blade attachment zone.
    film = rotor[rotor[:, 13] == EXPOSURE, :2]
    radii = np.linalg.norm(film, axis=1)
    away = np.maximum(np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)) > .021
    delta = b[away] - a[away]
    t = np.clip(-(a[away] * delta).sum(axis=1) / np.maximum((delta**2).sum(axis=1), 1e-20), 0, 1)
    assert np.linalg.norm(a[away] + t[:, None] * delta, axis=1).min() > radii.max()


def _check_crown_and_indicators(v):
    """The four forks follow the laminate, with no horizontal cap above the tips."""
    top = v[v[:, 2] > .130]
    xyz = top[:, :3] * 1000
    centre = xyz[np.linalg.norm(xyz[:, :2], axis=1) < .1]
    assert 8 < np.ptp(centre[:, 2]) < 9
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        along = xyz[:, :2] @ [sx, sy] / np.sqrt(2)
        across = xyz[:, :2] @ [-sy, sx] / np.sqrt(2)
        slope = np.deg2rad(11.5)
        height = (xyz[:, 2] - 147) * np.cos(slope) + along * np.sin(slope)
        end = (along > 34) & (along < 39) & (abs(across) < 5)
        assert np.max(abs(height[end])) < 4.4
        # Both sides of the slot end at the strip's upper edge.
        lips = across[end & (height > 4.2)]
        np.testing.assert_allclose(np.unique(np.round(lips, 2)), [-4.5, -1.45, 1.45, 4.5])

    # UE attaches one point light at each outward-facing lens pole.
    poles = v[v[:, 12] == 1]
    blue = poles[poles[:, 13] == 14]
    green = poles[poles[:, 13] == 15]
    assert len(blue) == 3 and len(green) == 1
    assert np.all(poles[:, 4] == -1)
    tail, controller, computer = blue[np.argsort(blue[:, 0]), :3] * 1000
    assert tail[0] < -50 and abs(controller[0]) < 15 and computer[2] > 35
    assert 3 < np.linalg.norm(green[0, :3] * 1000 - tail) < 8


@pytest.mark.parametrize("model", ["03", "04"])
def test_interchangeable_airframes(aircraft, tmp_path, model):
    """Read the actual UE buffers and compare every motor against 01."""
    _, rig, original = aircraft
    root = export_airframes(tmp_path, rig) / model
    scene = json.loads((root / "scene.json").read_text())
    assert scene["model"] == model
    assert not (tmp_path / "fuyang/sample").exists()
    parts = {p["name"]: p for p in scene["parts"] if p["body"]}
    assert set(parts) == set(original) | ({"gimbal2"} if model == "04" else set())
    pivots = {p.name: p.center for p in rig.parts}
    with (root / "geometry.bin").open("rb") as stream:
        for name, part in parts.items():
            mesh = scene["meshes"][part["mesh"]]
            assert stream.tell() == mesh["offset"]
            v = np.fromfile(stream, "<f4", mesh["vertices"] * 14).reshape(-1, 14)
            faces = np.fromfile(stream, "<u4", mesh["indices"]).reshape(-1, 3)
            assert np.isfinite(v).all() and faces.max() < len(v)
            np.testing.assert_allclose(np.linalg.norm(v[:, 3:6], axis=1), 1, atol=1e-6)
            a, b, c = v[faces, :3].transpose(1, 0, 2)
            assert np.all((np.cross(b-a, c-a) * v[faces, 3:6].mean(axis=1)).sum(axis=1) > 0)
            assert not np.ptp((8 * v[faces, 6:8]).astype(int), axis=1).any()
            if name.startswith("rotor"):
                np.testing.assert_allclose(part["center"], pivots[name])
                np.testing.assert_array_equal(v[:, :6], original[name][0][:, :6])
                np.testing.assert_array_equal(v[:, 8:], original[name][0][:, 8:])
                np.testing.assert_array_equal(faces.ravel(), original[name][1].ravel())
            elif name.startswith("gimbal"):
                side = -1 if name == "gimbal" else 1
                np.testing.assert_allclose(part["center"], [.008, side * .031, .102])
                # Both optical axes should point horizontally outwards at rest.
                lens = v[v[:, 13] == GLASS]
                assert (lens[:, 4] * side > 0).all()
                np.testing.assert_allclose(lens[:, 2].mean(), 0, atol=1e-6)
            else:
                _check_crown_and_indicators(v)
                # Front glass is planar and segmented, with no exposed lead or
                # dangling connector at the rear. Only 03 carries the two whips.
                glass = v[(v[:, 13] == GLASS) & np.isclose(v[:, 0], .08424)]
                np.testing.assert_allclose(np.ptp(glass[:, 1:3], axis=0), [.09715, .0594], atol=1e-6)
                assert (glass[:, 3] == 1).all()
                np.testing.assert_allclose(glass[abs(glass[:, 2] - .058) < 1e-7, 1],
                                           [-.03, .0043, .03435], atol=1e-6)
                # The motor band reflects grey but uses a black coating,
                # independently of the silver shaft nut and red clamps.
                for key, center in pivots.items():
                    if not key.startswith("rotor"):
                        continue
                    _check_guard_clearance(v, faces, center, original[key][0])
                    radius = np.linalg.norm(v[:, :2] - center[:2], axis=1)
                    band = v[np.isclose(radius, .02) & np.isclose(v[:, 2], .0086)]
                    assert len(band) and np.all(band[:, 13] == 0)
                    cells = (8 * band[:, 6:8]).astype(int) @ [1, 8]
                    assert (cells == list(crop_palette()).index("camera")).all()
                    np.testing.assert_allclose(band[:, 5], 0)
                tips = v[(v[:, 0] < -.175) & (v[:, 0] > -.19) & (abs(v[:, 1]) < .01)]
                if model == "03":
                    assert tips[:, 1].min() < 0 < tips[:, 1].max() and tips[:, 2].min() > 0
                else:
                    assert not len(tips)
        assert not stream.read(1)


def test_shutter_uv_matches_blade_edges(aircraft):
    """Decode the two swept edges at every original section, on both handed propellers."""
    _, rig, meshes = aircraft
    for part in rig.parts:
        if not part.name.startswith("rotor"):
            continue
        v, _ = meshes[part.name]
        tiles = (8 * v[:, 6:8]).astype(int) @ [1, 8]
        resin = tiles == list(crop_palette()).index("fan")
        blade = v[(v[:, 13] == BLADE) & resin, :3]
        film = v[:, 13] == EXPOSURE
        assert resin[film].all()  # A contrasting root casts a spurious ring at speed.
        disk = v[film]
        assert np.all(disk[:, 2] == 0)
        assert np.all((0 < disk[:, 9]) & (disk[:, 9] < 0.5))
        # Vents below the wing and the locknut above it must turn with this
        # shaft. Neither may remain frozen over its high-speed silhouette.
        hardware = v[(v[:, 13] == BLADE) & ~resin, 2]
        assert hardware.min() < blade[:, 2].min() < blade[:, 2].max() < hardware.max()
        assert not np.any((hardware >= blade[:, 2].min()) & (hardware <= blade[:, 2].max()))
        # Phase zero is the +X blade. The leading and trailing edges generally
        # sweep different radii even though they belong to the same station.
        ray = disk[(disk[:, 0] > 0) & (abs(disk[:, 1]) < 1e-9)]
        original = rig.meshes[part.mesh][0][:, :3]
        x, y = original[:, :2].T
        for station in np.unique(x[abs(np.arctan2(y, x)) < np.pi / 3]):
            points = np.unique(original[x == station], axis=0)
            np.testing.assert_array_equal(np.unique(blade[blade[:, 0] == station], axis=0), points)
            edges = [points[:, 1].min(), points[:, 1].max()]
            radii = np.hypot(station, edges)
            pair = ray[np.argmin(abs(ray[:, 0, None] - radii), axis=0)]
            np.testing.assert_allclose(pair[:, 0], radii)
            turns = -pair[:, 8] + [-1, 1] * pair[:, 9]
            np.testing.assert_allclose(turns * 2 * np.pi / 3, np.arctan2(edges, station), atol=1e-7)
            ends = [points[:, 1].argmin(), points[:, 1].argmax()]
            np.testing.assert_allclose(np.diag(pair[:, 10:12]), points[ends, 2], atol=1e-8)
