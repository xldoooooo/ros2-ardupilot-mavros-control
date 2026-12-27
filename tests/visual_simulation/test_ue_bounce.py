"""Check diffuse transport, dimmer isolation and static geometry in the UE bake."""

import json

import cv2
import numpy as np
import pytest

from visual_simulation.layout import default_layout, layout_digests
from visual_simulation.ue.bounce import _banks, bake

pytest.importorskip("embreex")
pytest.importorskip("scipy.stats")


def _floor_scene(root, covers=()):
    """An effectively infinite plane with a known albedo and optional covers."""
    folder = root / "sample"
    folder.mkdir(exist_ok=True)
    cv2.imwrite(str(root / "hall-fine.png"), np.full((4, 4, 3), (0, 128, 255), "u1"))
    cv2.imwrite(str(root / "hall.jpg"), np.zeros((4, 4, 3), "u1"))
    vertices = np.zeros((4, 14), "<f4")
    vertices[:, :2] = [[-100, -100], [100, -100], [100, 100], [-100, 100]]
    vertices[:, 5] = 1
    geometry = bytearray()
    meshes = []
    for slot in (0, 1, 2):
        vertices[:, 13] = slot
        meshes.append({"offset": len(geometry), "vertices": 4, "indices": 6})
        geometry.extend(vertices.tobytes())
        geometry.extend(np.array([0, 1, 2, 0, 2, 3], "<u4").tobytes())
    (folder / "geometry.bin").write_bytes(geometry)
    parts = [
        {
            "name": "slab",
            "mesh": 0,
            "center": [0, 0, 0],
            "count": 0,
            "body": False,
            "texture": "hall.jpg",
        }
    ]
    for name, mesh in covers:
        parts.append(
            {
                "name": name,
                "mesh": mesh,
                "center": [0, 0, 0.5 if name == "roof" else 0.1],
                "count": int(name == "crop"),
                "body": name == "airframe",
                "texture": "hall.jpg",
            }
        )
    fixtures = [
        {"group": group, "center": [x, 0, 0.25], "width": 2, "height": 0.02}
        for group in (0, 6, 12)
        for x in (5, 7, 9)
    ]
    scene = {
        "meshes": meshes,
        "parts": parts,
        "pitch": 0.5,
        "first_lip": 0.235,
        "half_width": 0.5,
        "fixtures": fixtures,
    }
    (folder / "scene.json").write_text(json.dumps(scene))
    return folder


def test_bounce_energy_and_groups(tmp_path):
    folder = _floor_scene(tmp_path)
    result = bake(folder, throw=0)
    expected = 6 * np.array([1.0, ((128 / 255 + 0.055) / 1.055) ** 2.4, 0.0])
    assert len(result["lights"]) == 3
    for i, lamp in enumerate(result["lights"]):
        assert [c["group"] for c in lamp["contributors"]] == [0, 6, 12]
        assert 4 + 2 * i <= lamp["center"][0] <= 6 + 2 * i
        assert 0 < lamp["center"][2] < 0.001
        assert 0 < lamp["width"] <= 2
        assert lamp["radius"] > lamp["width"] / 2
        np.testing.assert_allclose(lamp["normal"], [0, 0, 1])
    for group in result["groups"]:
        np.testing.assert_allclose(group["reflected"], expected)
        np.testing.assert_array_equal(group["secondary"], 0)
        portions = [
            c["rgb"]
            for light in result["lights"]
            for c in light["contributors"]
            if c["group"] == group["group"]
        ]
        used = np.sum(portions, axis=0)
        assert 0 < used[0] <= expected[0]
        np.testing.assert_allclose(used, group["retained"])
        np.testing.assert_allclose(used / used[0], expected / expected[0])
    original = (folder / "bounce.json").read_bytes()
    bake(folder, throw=0)
    assert (folder / "bounce.json").read_bytes() == original
    moving = _floor_scene(tmp_path, [("crop", 2), ("airframe", 2), ("fans-north", 2)])
    assert bake(moving, throw=0)["lights"] == result["lights"]


def test_nearest_static_surface_blocks_or_reflects(tmp_path):
    assert not bake(_floor_scene(tmp_path, [("lamp", 2)]))["lights"]
    metal = bake(_floor_scene(tmp_path, [("rail-1", 1)]), throw=0)
    for group in metal["groups"]:
        assert group["reflected"][0] == pytest.approx(6 * 0.22)
    assert all(lamp["center"][2] > 0.1 for lamp in metal["lights"])


def test_l1_aisles_share_one_canopy_and_fit_patches_in_world_coordinates(tmp_path):
    layout = default_layout(aisles=2, bays=2)
    folder = _floor_scene(tmp_path)
    path = folder / "scene.json"
    scene = json.loads(path.read_text())
    scene.update(layout_digests(layout))
    scene["fixtures"] = [
        dict(group=i, center=[4, y, .65], width=1.8, height=.05, outer=True)
        for i, y in enumerate((0, .85, 1.7))
    ]
    path.write_text(json.dumps(scene))
    _, rows, centres = _banks(scene, {}, layout)
    np.testing.assert_allclose(centres, [0, 1.7])
    np.testing.assert_allclose([(lo + hi) / 2 for lo, hi, _ in rows], [-.85, .85, 2.55])
    with pytest.raises(ValueError, match="--layout"):
        bake(folder)
    with pytest.raises(ValueError, match="版本"):
        bake(folder, layout_source=dict(layout, revision=layout["revision"] + 1))
    result = bake(folder, canopy=True, layout_source=layout)
    assert result["layout_hash"] == scene["layout_hash"]
    assert result["aisle_centres_m"] == [0, 1.7]
    assert any(light["center"][1] > 1.2 and light["surface"] == "floor" for light in result["lights"])
    assert any(light["surface"] == "canopy" for light in result["lights"])
    for group in result["groups"]:
        power = sum(np.array(c["rgb"]) for light in result["lights"]
                    for c in light["contributors"] if c["group"] == group["group"])
        np.testing.assert_allclose(power, group["retained"])
        assert np.all(power <= np.add(group["reflected"], group["secondary"]) + 1e-8)


def test_two_bounces_preserve_albedo_and_do_not_repeat_the_first(tmp_path):
    folder = _floor_scene(tmp_path, [("roof", 0)])
    first = bake(folder, bounces=1, throw=0)
    both = bake(folder, throw=0)
    # Each path hits the floor first and then the ceiling. The second event
    # receives only the first event's reflected throughput.
    assert first["lights"] == [light for light in both["lights"] if light["surface"] == "floor"]
    ceiling = [light for light in both["lights"] if light["surface"] == "ceiling"]
    assert ceiling and all(light["normal"][2] == -1 for light in ceiling)
    for a, b in zip(first["groups"], both["groups"]):
        np.testing.assert_array_equal(a["secondary"], 0)
        np.testing.assert_array_equal(a["reflected"], b["reflected"])
        np.testing.assert_allclose(b["secondary"], np.square(a["reflected"]) / a["emitted"])
        added = sum(
            np.array(c["rgb"]) for light in ceiling for c in light["contributors"] if c["group"] == b["group"]
        )
        np.testing.assert_allclose(np.array(b["retained"]) - a["retained"], added)


def test_adjacent_beds_keep_opposite_faces_on_separate_dimmers(tmp_path):
    folder = _floor_scene(tmp_path, [("bed-0", 0), ("bed-1", 0)])
    scene = json.loads((folder / "scene.json").read_text())
    scene["parts"][-1]["center"][2] += scene["pitch"]
    scene["fixtures"] = [
        {"group": i, "center": [5, 0.7, 0.25 + i * scene["pitch"]], "width": 1, "height": 0.02}
        for i in range(2)
    ]
    (folder / "scene.json").write_text(json.dumps(scene))
    result = bake(folder)
    # The solid upper bed receives group 1 from above, group 0 via the
    # lower bed from below. Merging by position would light the wrong face.
    top = [lamp for lamp in result["lights"] if lamp["center"][2] > 0.5]
    assert {lamp["surface"] for lamp in top} == {"bed", "underside"}
    for lamp in top:
        expected = 1 if lamp["normal"][2] > 0 else 0
        assert [c["group"] for c in lamp["contributors"]] == [expected]


@pytest.mark.parametrize(("name", "axis", "location"), [("north", 1, 0.5), ("east", 0, 10.1)])
def test_horizontal_reflections_face_into_the_aisle(tmp_path, name, axis, location):
    folder = _floor_scene(tmp_path, [(name, 1)])
    scene = json.loads((folder / "scene.json").read_text())
    offset = scene["meshes"][1]["offset"]
    wall = np.memmap(folder / "geometry.bin", mode="r+", dtype="<f4", offset=offset, shape=(4, 14))
    wall[:, 2] = wall[:, axis]
    wall[:, axis] = location
    wall.flush()
    result = bake(folder)
    patches = [lamp for lamp in result["lights"] if lamp["surface"] != "floor"]
    assert patches
    for lamp in patches:
        assert lamp["normal"][axis] == -1
        assert 0 < location - lamp["center"][axis] < 0.001
        assert [c["group"] for c in lamp["contributors"]] == [0, 6, 12]


def test_direct_range_controls_only_rack_strips(tmp_path):
    folder = _floor_scene(tmp_path)
    short = bake(folder, throw=0.2)
    regular = bake(folder, throw=3.2)
    assert short["groups"][-1] == regular["groups"][-1]
    for a, b in zip(short["groups"][:-1], regular["groups"][:-1]):
        np.testing.assert_array_equal(a["reflected"], 0)
        assert 0 < b["reflected"][0] < b["emitted"]


def test_inner_throw_does_not_change_outer_or_roof_sources(tmp_path):
    folder = _floor_scene(tmp_path)
    scene = json.loads((folder / "scene.json").read_text())
    for fixture in scene["fixtures"]:
        if fixture["group"] == 6:
            fixture["center"][1] = -0.711
    (folder / "scene.json").write_text(json.dumps(scene))
    regular = bake(folder)
    longer = bake(folder, inner_throw=2.4)
    assert regular["inner_throw"] == 1.35
    assert longer["inner_throw"] == 2.4
    for a, b in zip(regular["groups"], longer["groups"]):
        if a["group"] == 6:
            assert b["reflected"][0] > a["reflected"][0]
        else:
            assert a == b
    with pytest.raises(ValueError, match="内排"):
        bake(folder, inner_throw=0)


def test_spill_on_shared_surface_keeps_each_group_colour(tmp_path):
    folder = _floor_scene(tmp_path)
    scene = json.loads((folder / "scene.json").read_text())
    scene["fixtures"] = [
        {"group": g, "center": [5, y, z], "width": 1, "height": 0.02}
        for g, y, z in ((0, 0.1, 0.25), (6, -0.1, 0.25), (1, 0.1, 0.75))
    ]
    (folder / "scene.json").write_text(json.dumps(scene))
    # A continuous board changes from blue to red at y=0. Hit UVs must come
    # from barycentric interpolation, not a single colour per triangle.
    vertices = np.memmap(folder / "geometry.bin", mode="r+", dtype="<f4", shape=(4, 14))
    vertices[:, 7] = [0, 0, 1, 1]
    vertices.flush()
    cv2.imwrite(str(tmp_path / "hall-fine.png"), np.uint8([[[255, 0, 0]], [[0, 0, 255]]]))
    result = bake(folder)
    assert len(result["lights"]) == 1
    lights = {c["group"]: c["rgb"] for c in result["lights"][0]["contributors"]}
    assert set(lights) == {0, 1, 6}
    assert lights[0][0] > lights[0][2] > 0
    assert lights[6][2] > lights[6][0] > 0
    assert all(min(g["reflected"][::2]) > 0 for g in result["groups"])


def _canopy_scene(root, covers=()):
    """One circuit in the actual shelf envelope, above a plane of known albedo."""
    folder = _floor_scene(root, covers)
    scene = json.loads((folder / "scene.json").read_text())
    scene["fixtures"] = [
        {"group": 0, "center": [x, 0.8, 0.583], "width": 2, "height": 0.02} for x in (5, 7, 9)
    ]
    (folder / "scene.json").write_text(json.dumps(scene))
    return folder


def test_canopy_replaces_intercepted_paths_and_preserves_circuit(tmp_path):
    folder = _canopy_scene(tmp_path)
    clear = bake(folder, bounces=1, throw=0)
    model = bake(folder, bounces=1, throw=0, canopy=True, leaf_albedo=(0, 0, 1))
    # The floor reflects red but no blue. The canopy reflects blue but no red.
    red, _, blue = model["groups"][0]["reflected"]
    assert 0 < red < clear["groups"][0]["reflected"][0]
    assert red + blue == pytest.approx(clear["groups"][0]["reflected"][0])
    patches = [p for p in model["lights"] if p["surface"] == "canopy"]
    assert len(patches) == 3
    for i, patch in enumerate(patches):
        x, y, z = patch["center"]
        assert 4 + 2 * i <= x <= 6 + 2 * i
        assert 0.5 < y < 1.1 and 0.295 < z < 0.456
        assert patch["width"] <= 2 and patch["radius"] < 2
        np.testing.assert_allclose(patch["normal"], [0, 0, 1])
        assert [c["group"] for c in patch["contributors"]] == [0]
        np.testing.assert_array_equal(patch["contributors"][0]["rgb"][:2], 0)
    assert sum(p["contributors"][0]["rgb"][2] for p in patches) == pytest.approx(blue)


def test_canopy_respects_rigid_occluders_and_ignores_moving_geometry(tmp_path):
    folder = _canopy_scene(tmp_path)
    original = bake(folder, canopy=True)
    moving = _canopy_scene(tmp_path, [("crop", 2), ("airframe", 2)])
    assert bake(moving, canopy=True)["lights"] == original["lights"]
    # A lamp cover blocks every ray before it can reach a leaf.
    covered = _canopy_scene(tmp_path, [("roof", 2)])
    assert not bake(covered, canopy=True)["lights"]
    with pytest.raises(ValueError, match="RGB"):
        bake(covered, canopy=True, leaf_albedo=(0.1, 1.1, 0.1))
