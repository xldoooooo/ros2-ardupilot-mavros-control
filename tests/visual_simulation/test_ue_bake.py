"""Verify rigid instance ordering, moving-object isolation and LED visibility."""

import json

import numpy as np
import pytest

from visual_simulation.ue.bake import bake

pytest.importorskip("embreex")
pytest.importorskip("scipy.spatial")


def _scene(folder, blocker_z):
    """The same tray appears twice, once under a static cover and once exposed."""
    geometry = bytearray()
    scene = {"meshes": [], "parts": [], "pitch": 0.50}
    for radius, nz, slot in ((0.025, 1, 0), (0.4, -1, 0), (0.3, -1, 2), (0.3, -1, 6)):
        scene["meshes"].append({"offset": len(geometry), "vertices": 4, "indices": 6})
        v = np.zeros((4, 14), "<f4")
        v[:, :2] = np.float32([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * radius
        v[:, 5], v[:, 13] = nz, slot
        geometry.extend(v.tobytes())
        geometry.extend(np.array([0, 1, 2, 0, 2, 3], "<u4").tobytes())

    def add(name, mesh, x, z, body=False, count=0):
        scene["parts"].append({"name": name, "mesh": mesh, "center": [x, 0, z], "body": body, "count": count})

    add("tray-0", 0, 0, 0)
    add("crop-0", 1, 3, 0.02, count=1)
    add("airframe", 1, 3, 0.04, body=True)
    add("fans-north", 1, 3, 0.06)
    add("tray-1", 0, 3, 0)
    add("cover", 1, 0, blocker_z)
    add("lamp-0", 2, 0, 0.5)
    add("lamp-1", 2, 3, 0.5)
    add("tag-0", 3, 3, 0.08)
    (folder / "scene.json").write_text(json.dumps(scene))
    (folder / "geometry.bin").write_bytes(geometry)
    return geometry


@pytest.mark.parametrize("blocker_z", [0.08, 0.30])
def test_static_visibility(tmp_path, blocker_z):
    original = _scene(tmp_path, blocker_z)
    target = tmp_path / "static.bin"
    stats = bake(tmp_path, target)
    assert (tmp_path / "geometry.bin").read_bytes() == original
    assert stats["triangles"] == 10 and stats["emitters"] == 4
    assert stats["receivers"] == 12
    assert stats["mean_light_loss"] > 0
    vis = np.fromfile(target, "u1").reshape(7, 4)
    assert (vis[0] < 255).all()
    assert (vis[[1, 2, 4, 5, 6]] == 255).all()
    if blocker_z == 0.30:
        # The cover is outside the ambient radius. Only the LED rays are blocked.
        assert stats["mean_occlusion"] == pytest.approx(0)
    else:
        assert stats["mean_occlusion"] > 0
