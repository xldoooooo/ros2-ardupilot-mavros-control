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
    sections = dict(_mesh_points(checked_asset(world, "aircraft")))
    if "crop" in world:
        from visual_simulation.factory.propeller import MOTORS, guard_rails

        assert set(sections) == {"airframe", "gimbal", "rotor1", "rotor2", "rotor3", "rotor4"}
        for i, (sx, sy, _) in enumerate(MOTORS, 1):
            radial = np.linalg.norm(sections[f"rotor{i}"][:, :2] - [sx*h, sy*h], axis=1)
            assert .9 * radii[1] <= radial.max() < radii[1]
    for component, vertices in sections.items():
        distances = np.linalg.norm(vertices[:, None] - centers, axis=2)
        inside = np.any(distances <= radii, axis=1)
        if component == "airframe" and "crop" in world:
            # The straight couplers bridge gaps the original five spheres miss.
            for _, center, size in guard_rails(body):
                inside |= (np.abs(vertices-center) <= np.array(size)/2).all(axis=1)
        assert inside.all(), component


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
    for intrusion in (0., .09):
        cfg.update(encroachment_m=[intrusion, intrusion])
        patches = [b for b in load_scene(scene)["world"]["boxes"] if b["kind"] == "foliage"]
        assert all(abs(b["center"][1])-b["size"][1]/2 == pytest.approx(.6-intrusion) for b in patches)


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


def test_label_culling_preserves_occlusion_and_encoding():
    """The upper return leg sees six tiers. Only occluders of prints or tape affect labels."""
    from visual_simulation.camera import (
        Projection,
        Renderer,
        _line_labels,
        _tag_labels,
        _with_obstacles,
        image_camera,
        scene_camera,
    )

    scene = load_scene("strawberry_fuyang")
    scene["world"]["boxes"].append(
        {"id": "moving", "center": [0, 0, 0.4], "size": [0.09] * 3, "velocity_m_s": [0.1, 0, 0]}
    )
    lens = image_camera(scene_camera(scene, "refresh"), {"rectify": True, "residual_px": 0})
    renderer = Renderer(scene, lens)
    for pose in ([-0.1, 0, 2.75, 0, 0, 0], [5.25, -0.03, 1.25, 0.04, 0, 1.2]):
        projection = Projection(pose, lens, 0)
        footprint, _ = projection.footprint()
        full = _with_obstacles(renderer.ground, projection, 0, footprint)
        labels = renderer.annotations(pose)
        assert labels["tags"] == _tag_labels(projection, full, footprint)
        assert labels["lines"] == _line_labels(projection, full, footprint)
    frame = renderer._image(pose, 0)
    assert renderer.jpeg(pose, frame=frame) == renderer.jpeg(pose)


def test_multi_aisle_camera_rejects_only_irrelevant_silhouettes():
    """High-altitude labels must stay identical to the uncropped occlusion model."""
    from visual_simulation.camera import (
        Projection,
        Renderer,
        _line_labels,
        _tag_labels,
        _with_obstacles,
        image_camera,
        load_camera,
    )
    from visual_simulation.layout import default_layout, layout_scene

    scene = layout_scene(default_layout("fuyang", 3, bays=3))
    lens = image_camera(load_camera("refresh"), {"rectify": True, "residual_px": 0})
    renderer = Renderer(scene, lens)
    for pose in ([4.5, 1.7, 2.9, .02, .01, np.pi], [1, 1.7, 2.9, 0, 0, .2],
                 [4.5, .88, 2.45, 0, 0, np.pi / 2]):
        projection = Projection(pose, lens, 0)
        footprint, _ = projection.footprint()
        full = _with_obstacles(renderer.ground, projection, 0, footprint)
        labels = renderer.annotations(pose)
        assert labels["tags"] == _tag_labels(projection, full, footprint)
        assert labels["lines"] == _line_labels(projection, full, footprint)
