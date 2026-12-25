"""Check the committed Blender output against the physical YAML without an exporter, GUI or GPU."""

import struct

import numpy as np
import pytest

from visual_simulation.factory import checked_asset, glb_header
from visual_simulation.factory.build import verify
from visual_simulation.ground import Ground
from visual_simulation.scene import load_scene, save_scene


def _mesh_points(path):
    """Read actual glTF vertices independently of accessor min/max and the Qt observer."""
    doc = glb_header(path)
    assert all("bufferView" in image for image in doc["images"])
    raw = path.read_bytes()
    offset = struct.unpack_from("<I", raw, 12)[0] + 28  # File header and JSON/BIN chunk headers.
    for node in doc["nodes"]:
        vertices = []
        for prim in doc["meshes"][node["mesh"]]["primitives"]:
            assert "TEXCOORD_0" in prim["attributes"]
            attr = doc["accessors"][prim["attributes"]["POSITION"]]
            buf = doc["bufferViews"][attr["bufferView"]]
            data = offset + buf.get("byteOffset", 0) + attr.get("byteOffset", 0)
            xyz = np.ndarray((attr["count"], 3), "<f4", raw, data, strides=(buf.get("byteStride", 12), 4))
            moved = xyz + node.get("translation", 0)
            vertices.append(moved[:, [0, 2, 1]] * [1, -1, 1])
        yield node["name"], np.vstack(vertices)


@pytest.mark.parametrize("name", ["factory", "strawberry_jiande", "strawberry_fuyang"])
def test_factory_static_bounds_and_envelope(name):
    scene = load_scene(name)
    world = scene["world"]
    assert Ground(scene).texture is not None
    verify(world)
    meshes = dict(_mesh_points(checked_asset(world, "hall")))
    for box in world["boxes"]:
        vertices = meshes.pop(box["id"]) + world["origin"]
        actual = [vertices.min(axis=0), vertices.max(axis=0)]
        expected = np.array(box["center"]) + np.outer([-0.5, 0.5], box["size"])
        np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-5)
    assert not meshes
    body = world["body"]
    h = body["hub_xy_m"]
    centers = [[0, 0, 0]] + [[x, y, 0] for x in (-h, h) for y in (-h, h)]
    radii = [body["body_radius_m"]] + [body["rotor_radius_m"]] * 4
    vertices = dict(_mesh_points(checked_asset(world, "aircraft")))["airframe"]
    distances = np.linalg.norm(vertices[:, None] - centers, axis=2)
    assert np.all(np.any(distances <= radii, axis=1))


@pytest.mark.parametrize(("site", "width"), [("jiande", 0.9), ("fuyang", 1.0)])
def test_planting_clearance_and_replay(site, width, tmp_path):
    scene = load_scene(f"strawberry_{site}")
    path = tmp_path / "copy.yaml"
    save_scene(scene, path)
    assert "generated:" not in path.read_text()
    assert load_scene(path) == scene == load_scene(scene)
    boxes = scene["world"]["boxes"]
    plants = [b for b in boxes if b["kind"] == "foliage"]
    assert len(plants) == 192
    beds = [b for b in boxes if b["kind"] == "trough" and b["center"][1] > 0]
    assert len(beds) == 6
    np.testing.assert_allclose(np.diff([b["center"][2] for b in beds]), 0.5)
    assert beds[0]["center"][1] - beds[0]["size"][1] / 2 == pytest.approx(width / 2)
    growth = [width / 2 - abs(b["center"][1]) + b["size"][1] / 2 for b in plants]
    assert [min(growth), max(growth)] == pytest.approx([0.012, 0.055])
    cfg = scene["world"]["crop"]
    cfg["seed"] += 1
    changed = load_scene(scene)["world"]["boxes"]
    assert changed != boxes
    cfg.update(aisle_width_m=1.2, rack_depth_m=0.6, encroachment_m=[0.025, 0.025])
    sample = next(b for b in load_scene(scene)["world"]["boxes"] if b["kind"] == "foliage")
    assert sample["center"][1] - sample["size"][1] / 2 == pytest.approx(0.575)


def test_factory_distinguishes_moving_obstacles_and_stale_assets():
    world = load_scene("factory")["world"]
    world["boxes"].append({"id": "moving", "active_s": [1, 5], "velocity_m_s": [0, 0.6, 0]})
    world["targets"][0]["center"][0] += 0.3
    checked_asset(world, "hall")
    world["boxes"][0]["center"][1] += 0.5
    with pytest.raises(ValueError, match="重新生成"):
        checked_asset(world, "hall")
    checked_asset(world, "aircraft")
    world["cameras"]["down"]["offset"][0] += 0.01
    with pytest.raises(ValueError, match="重新生成"):
        checked_asset(world, "aircraft")
