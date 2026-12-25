"""Read the Unreal interchange files independently of the viewer and solver."""

import json

import cv2
import numpy as np
import pytest

from visual_simulation.factory import checked_asset
from visual_simulation.factory.rig import Rig
from visual_simulation.ground import Ground
from visual_simulation.ue.detail import fruit_meshes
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


def test_fruit_detail_keeps_anchors_winding_and_twist():
    """The skin seam has two atlas samples but one moving position and normal."""
    world = Ground("strawberry_fuyang").scene["world"]
    hall = Rig(checked_asset(world, "hall"), world["origin"])
    refined = fruit_meshes(hall)
    for i, ((base, original), (vertices, indices)) in enumerate(zip(hall.meshes, refined, strict=True)):
        np.testing.assert_array_equal(vertices[:len(base)], base)
        if 4 not in base[:, 13]:
            np.testing.assert_array_equal(indices, original)
            continue
        mid = vertices[len(base):]
        assert set(mid[:, 13]) == {3, 4}
        assert np.all(mid[:, 9] == 1)
        faces = indices.reshape(-1, 3)
        changed = faces[faces.max(axis=1) >= len(base)]
        assert np.all(np.ptp(vertices[changed, 8], axis=1) == 0)
        a, b, c = vertices[changed, :3].transpose(1, 0, 2)
        assert np.all((np.cross(b - a, c - a) * vertices[changed, 3:6].mean(axis=1)).sum(axis=1) > 0)

        part = next(p for p in hall.parts if p.mesh == i)
        organs = hall.organs[part.begin:part.begin + part.count]
        joints = mid[:, 8].astype(int)
        assert all(organs[j][0] == "fruit" for j in np.unique(joints))
        roots = np.float32([o[1] - part.center for o in organs])
        axes = np.float32([o[2] - part.center for o in organs]) - roots
        axes /= np.linalg.norm(axes, axis=1, keepdims=True)
        arms = np.cross(axes[joints], mid[:, :3] - roots[joints])
        np.testing.assert_array_equal(mid[:, 10:13], arms)

        berry = mid[mid[:, 13] == 4]
        tile_u = (berry[:, 6] * 8) % 1
        edges = berry[np.isclose(abs(tile_u - 0.5), 0.475)]
        _, copies = np.unique(np.delete(edges, 6, axis=1), axis=0, return_counts=True)
        assert len(copies) and np.all(copies == 2)
