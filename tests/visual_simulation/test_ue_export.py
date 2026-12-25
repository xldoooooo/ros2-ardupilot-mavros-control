"""Read the Unreal interchange files independently of the viewer and solver."""

import json

import cv2
import numpy as np
import pytest

from visual_simulation.factory import checked_asset
from visual_simulation.factory.rig import Rig
from visual_simulation.ground import Ground
from visual_simulation.ue.export import export


@pytest.mark.parametrize("farm", ["fuyang", "jiande"])
def test_factory_export(farm, tmp_path):
    """Check both GLB instance tables, UV1, and printed corner orientation."""
    path = export(farm, tmp_path)
    manifest = json.loads(path.read_text())
    parts = {p["name"]: p for p in manifest["parts"]}
    assert len(parts) == len(manifest["parts"])
    data = (path.parent / "geometry.bin").read_bytes()
    meshes = []
    offset = 0
    for mesh in manifest["meshes"]:
        assert mesh["offset"] == offset
        vertices = np.frombuffer(data, "<f4", 14 * mesh["vertices"], offset).reshape(-1, 14)
        offset += vertices.nbytes
        indices = np.frombuffer(data, "<u4", mesh["indices"], offset)
        offset += indices.nbytes
        meshes.append((vertices, indices))
    assert offset == len(data)

    ground = Ground(f"strawberry_{farm}")
    world = ground.scene["world"]
    assert 2 * manifest["half_width"] == world["crop"]["aisle_width_m"]
    # Native luminaires contain two paired tubes. The lower unused covers have no source.
    lights = manifest["fixtures"]
    assert {light["group"] for light in lights} == set(range(13))
    assert parts["bed-north-0"]["group"] == parts["bed-south-0"]["group"] == -1
    for part in parts.values():
        if part.get("group", -1) < 0:
            continue
        v, _ = meshes[part["mesh"]]
        covers = v[(v[:, 13] == 2) & (v[:, 5] == -1), :3] + part["center"]
        banks = covers.reshape(-1, 8, 3)
        emitters = [lamp for lamp in lights if lamp["group"] == part["group"]]
        np.testing.assert_allclose([lamp["center"] for lamp in emitters], banks.mean(axis=1))
        np.testing.assert_allclose(
            [(lamp["width"], lamp["height"]) for lamp in emitters], np.ptp(banks[:, :, :2], axis=1)
        )
    first = 0
    for role in ("hall", "aircraft"):
        rig = Rig(checked_asset(world, role), world["origin"] if role == "hall" else (0, 0, 0))
        if role == "hall":
            assert manifest["organ_count"] == len(rig.organs)
        for node in rig.parts:
            part = parts[node.name]
            assert part["body"] == (role == "aircraft")
            assert part["center"] == node.center.tolist()
            assert (part["begin"], part["count"]) == (node.begin, node.count)
            assert part["texture"] == f"{role}.jpg"
            assert part["mesh"] == first + node.mesh
        assert (path.parent / f"{role}.jpg").read_bytes() == rig.atlas
        fine = cv2.imread(str(path.parent / f"{role}-fine.png"), cv2.IMREAD_UNCHANGED)
        relief = cv2.imread(str(path.parent / f"{role}-relief.png"), cv2.IMREAD_UNCHANGED)
        assert fine.shape == relief.shape == (4096, 4096, 3)
        assert fine.dtype == relief.dtype == np.uint8
        for i, (v, f) in enumerate(rig.meshes):
            actual_v, actual_f = meshes[first + i]
            np.testing.assert_array_equal(actual_v, v)
            np.testing.assert_array_equal(actual_f, f)
            # Linear B carries transmission only on canopy and berry UV0 tiles.
            u, v0 = (actual_v[:, 6:8] * 4096).astype(int).T
            np.testing.assert_array_equal(relief[v0, u, 0] > 0, np.isin(actual_v[:, 13], [3, 4]))
        first += len(rig.meshes)

    for tag, (img, xy, z) in zip(ground.scene["tags"], ground.papers, strict=True):
        part = parts[f"tag-{tag['id']}"]
        vertices, indices = meshes[part["mesh"]]
        corners = vertices[:, :3] + part["center"]
        np.testing.assert_allclose(corners[:, :2], xy, atol=1e-8)
        np.testing.assert_allclose(corners[:, 2], z)
        np.testing.assert_array_equal(vertices[:, 6:8], [[0, 0], [1, 0], [1, 1], [0, 1]])
        a, b, c = corners[indices.reshape(-1, 3)].transpose(1, 0, 2)
        assert np.all(np.cross(b - a, c - a)[:, 2] > 0)
        np.testing.assert_array_equal(cv2.imread(str(path.parent / part["texture"])), img)
