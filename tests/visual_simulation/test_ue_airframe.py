"""Verify the UE aircraft shell, calibrated lens centres and swept blade UVs."""

import numpy as np
import pytest

from visual_simulation.factory import checked_asset
from visual_simulation.factory.propeller import guard_rails
from visual_simulation.factory.rig import Rig
from visual_simulation.factory.textures import crop_palette
from visual_simulation.scene import load_scene
from visual_simulation.ue.airframe import BLADE, EXPOSURE, GLASS, aircraft_meshes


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
