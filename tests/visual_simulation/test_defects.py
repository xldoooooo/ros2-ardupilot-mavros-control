"""Exercise real sensor pixels, repeatability and miss accounting without starting SITL."""

from copy import deepcopy
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from visual_simulation.camera import Projection, Renderer
from visual_simulation.defect_score import _tags
from visual_simulation.defect_study import CASES, _line_error, plan, samples
from visual_simulation.defects import TILE_PX, preset
from visual_simulation.ground import Ground
from visual_simulation.scene import (
    geometry_signature,
    load_scene,
    save_scene,
    tag_corners,
)

LINE = {"start": [-0.36, -0.08], "end": [0.36, -0.08], "width": 0.05}
TAG = {"id": 1, "x": 0.0, "y": 0.21, "size": 0.15, "yaw_deg": 28}


@pytest.mark.parametrize(
    "defects",
    [
        None,
        "dust",
        [{"kind": "fog"}],
        [{"kind": "dust", "extent": 0.7}],
        [{"kind": "wear", "seed": -1}],
        [{"kind": "wear", "seed": True}],
        [{"kind": "dust", "strength": float("nan")}],
        [{"kind": "dust", "strength": 2}],
        [{"kind": "occlusion", "rect": [0.3, 0.1, 0.3, 1]}],
        [{"kind": "wear", "rect": [-0.2, 0, 1, 1]}],
    ],
)
def test_invalid_appearance_rejected_before_render(defects):
    for group, obj in (("tags", TAG), ("lines", LINE)):
        with pytest.raises((ValueError, TypeError), match="defects"):
            load_scene({group: [dict(obj, defects=defects)]})


def test_registered_material_survives_camera_motion_and_raw_lens_distortion():
    """The same projected points must sit on the cover as the camera moves and tilts."""
    tag = dict(TAG, defects=[{"kind": "occlusion", "rect": [0, 0, 0.5, 1]}])
    line = dict(LINE, defects=[{"kind": "occlusion", "rect": [0.5, 0, 0.75, 1]}])
    renderer = Renderer({"lines": [line], "tags": [tag]}, "refresh")
    tl, tr, _, bl = tag_corners(tag)
    left_border = tl + 0.06 * (tr - tl) + 0.5 * (bl - tl)
    right_border = left_border + 0.88 * (tr - tl)
    world = np.array([left_border, right_border, [0.09, -0.08, 0], [-0.09, -0.08, 0]])
    for pose in ([-0.107, 0, 1.6, 0, 0, 0], [-0.08, 0.03, 1.9, 0.03, -0.04, 0.4]):
        xy = np.rint(Projection(pose, renderer.camera, 0).project(world)).astype(int)
        pixels = renderer.render(pose)[xy[:, 1], xy[:, 0]]
        assert np.all(pixels[[0, 2]] == [207, 214, 219])
        assert np.all(pixels[[1, 3]] < 20)
        ann = renderer.annotations(pose)
        assert ann["tags"][0]["occlusion"] == 0.5
        assert ann["tags"][0]["print_weight"] == 0.5
        assert sum(row["length_m"] for row in ann["lines"]) == pytest.approx(0.54)


def test_surface_restoration_and_seeded_damage_across_scene_round_trip(tmp_path):
    pose = [0.0, 0.0, 1.5, 0.0, 0.0, 0.0]
    clean = load_scene({"lines": [LINE], "tags": [TAG], "configured_tags": [dict(TAG, x=0.025)]})
    first = Renderer(clean, "standard").jpeg(pose)
    scene = deepcopy(clean)
    for group, target in (("lines", "line"), ("tags", "tag")):
        scene[group][0]["defects"] = preset(target, False)
    path = tmp_path / "marks.json"
    save_scene(scene, path)
    damaged = Renderer(path, "standard")
    second = damaged.jpeg(pose)
    assert first != second == Renderer(scene, "standard").jpeg(pose)
    assert damaged.ground.scene["configured_tags"] == clean["configured_tags"]
    assert not damaged.ground.tape
    assert len(damaged.ground.tape_patches) == 1
    for group in ("lines", "tags"):
        scene[group][0]["defects"][0]["seed"] += 1
    assert second != Renderer(scene, "standard").jpeg(pose)
    for group in ("lines", "tags"):
        for area in scene[group][0]["defects"]:
            area["strength"] = 0
    assert first == Renderer(scene, "standard").jpeg(pose)
    assert geometry_signature(scene) == geometry_signature(clean)
    for group in ("lines", "tags"):
        scene[group][0]["defects"].clear()
    assert first == Renderer(scene, "standard").jpeg(pose)
    assert geometry_signature(scene) == geometry_signature(clean)


def test_wear_reveals_underlying_slab_without_mutating_shared_print(tmp_path):
    floor = np.full((64, 64, 3), [110, 125, 144], np.uint8)
    floor[:, 32:] = [162, 168, 179]
    slab, paper = tmp_path / "slab.png", tmp_path / "paper.png"
    assert cv2.imwrite(str(slab), floor)
    assert cv2.imwrite(str(paper), np.full((80, 80, 3), 30, np.uint8))
    tag = dict(TAG, texture=str(paper), border_cells=1)
    scene = {
        "background": {"texture": str(slab), "bounds": [-0.5, -0.5, 0.5, 0.5]},
        "tags": [dict(tag, defects=[{"kind": "wear"}])],
        "lines": [dict(LINE, defects=[{"kind": "wear"}])],
    }
    ground = Ground(scene)
    texture, _ = ground.tape_patches[0]
    assert np.all(texture[:, 0] == floor[0, 0])
    assert np.all(texture[:, -1] == floor[0, -1])
    marker = ground.papers[0][0]
    assert marker[0, 0, 0] == 30 and marker[8:-8, 8:-8].min() == 255
    assert Ground({"tags": [tag]}).papers[0][0].max() == 30
    assert ground.print_weight == {"tags": {0: 0.0}, "lines": {0: 0.0}}
    scene["background"]["baked"] = True
    with pytest.raises(ValueError, match="editable_texture"):
        Ground(scene)


def test_native_export_uses_the_same_damaged_textures_and_corners(tmp_path):
    from visual_simulation.ue.export import _layers

    floor = tmp_path / "floor.jpg"
    assert cv2.imwrite(str(floor), np.full((64, 64, 3), 200, np.uint8))
    scene = {
        "world": {"targets": [], "crop": load_scene("strawberry_fuyang")["world"]["crop"]},
        "background": {"texture": str(floor), "bounds": [-0.5, -0.5, 0.5, 0.5]},
        "lines": [dict(LINE, defects=preset("line", True))],
        "tags": [dict(TAG, defects=preset("tag", False))],
    }
    ground = Ground(scene)
    layers = {key: (cv2.imread(str(tmp_path / path)), faces) for key, path, faces, _ in _layers(ground, tmp_path)}
    for key, (texture, corners) in (("tape-patch-0", ground.tape_patches[0]), ("tag-1", ground.papers[0][:2])):
        exported, faces = layers[key]
        assert np.array_equal(exported, texture)
        assert np.array_equal(faces[0][0][:, :2], corners)


def test_long_polyline_uses_metric_arclength_across_tiles_and_bends():
    line = {
        "points": [[0.0, 0.0], [10.0, 0.0], [10.0, 30.0]],
        "defects": [{"kind": "occlusion", "rect": [0.2, 0.0, 0.3, 1.0]}],
    }
    ground = Ground({"lines": [line]})
    assert all(texture.shape[1] <= TILE_PX for texture, _ in ground.tape_patches)
    assert ground.print_weight["lines"][0] == pytest.approx(0.9)
    # The same four-metre cut crosses the elbow after its first two metres.
    masks = ground.tape_masks[0]
    assert np.allclose(masks[0][[0, 3]].mean(axis=0), [8.0, 0.0])
    assert np.allclose(masks[-1][[1, 2]].mean(axis=0), [10.0, 2.0])


@pytest.mark.parametrize("length", [3.6, 31.45, 41.45])
def test_light_and_heavy_tape_presets_keep_same_physical_span_on_long_aisles(length):
    for heavy, expected in ((False, 0.108), (True, 1.08)):
        (area,) = preset("line", heavy, kinds=("occlusion",), length_m=length)
        u, _, end, _ = area["rect"]
        assert length * (end - u) == pytest.approx(expected)
        center = 0 if heavy else -0.126
        assert length * ((u + end) / 2 - 0.55) == pytest.approx(center, abs=1e-7)


def test_retrace_has_one_full_width_material_and_flips_both_local_axes():
    """A clean return must not overpaint cuts on the outbound run or taper the turn."""
    line = {
        "points": [[0.0, 0.0], [1.0, 0.0], [0.0, 0.0]],
        "width": 0.03,
        "defects": [
            {"kind": "occlusion", "rect": [0.12, 0, 0.14, 1]},
            {"kind": "occlusion", "rect": [0.6, 0, 0.7, 0.5]},
        ],
    }
    ground = Ground({"lines": [line]})
    assert len(ground.tape_patches) == 1
    pixels = ground.map_image((0, -0.03, 1, 0.03), 1000, 60)
    assert (pixels[:, 975, 0] < 100).sum() == 30
    assert pixels[30, 250, 0] == pixels[40, 700, 0] == 207
    assert pixels[20, 700, 0] == 12


def test_damage_outside_oblique_view_keeps_the_entire_exposure_identical():
    """Splitting a long texture must not change distant antialiased tape edges."""
    line = {"start": [0.0, 0.0], "end": [41.45, 0.0]}
    clean = Renderer({"lines": [line]}, "standard")
    line["defects"] = [{"kind": "occlusion", "rect": [0.77, 0, 0.84, 1]}]
    marked = Renderer({"lines": [line]}, "standard")
    before = [5.0, 0.01, 1.4, -0.04, 0.03, 0.2]
    assert marked.jpeg(before) == clean.jpeg(before)
    over = [33.5, *before[1:]]
    assert marked.jpeg(over) != clean.jpeg(over)


def test_fixed_route_plan_separates_real_failures_and_restoration():
    rows = plan()["cases"]
    assert tuple(row["name"] for row in rows) == CASES
    assert rows[0]["replace"] == rows[-1]["replace"]
    for row in rows:
        assert row["experiment"] == rows[0]["experiment"]
        assert row["replace"]["configured_tags"] == rows[0]["replace"]["configured_tags"]
        assert row["replace"]["waypoints"] == rows[0]["replace"]["waypoints"]
        if row["name"] in ("tag-heavy", "both-heavy"):
            assert row["expect"] == "failed" and row["reason"]
            assert row["check"]["fused"] == 0
        else:
            assert row["check"]["fused"] == 1
    result = _line_error([[2, 3, 4, 3]], [{"pixels": [[0, 0], [1, 0]]}])
    assert result == {"error_px": pytest.approx(np.sqrt(13)), "lateral_error_px": 3}


@pytest.mark.integration
def test_native_fixed_exposures_include_misses_and_preserve_image_identity(tmp_path):
    """Run both deployed detectors on the same poses before and after a physical edit."""
    clean, damaged = tmp_path / "clean.json", tmp_path / "damaged.json"
    cases = plan(names=["clean", "both-heavy"])["cases"]
    for path, case in zip((clean, damaged), cases, strict=True):
        save_scene(load_scene("standard") | case["replace"], path)
    results = samples(tmp_path / "samples", scene=clean, changed=damaged)
    before, after = results["reference"], results["changed"]
    assert before["tags"]["full"] == after["tags"]["full"] == 5
    assert before["line"]["detected"] == before["tags"]["detected"] == 5
    assert before["tags"]["corner_error_px"]["samples"] == 20
    assert after["line"]["detected"] == after["tags"]["detected"] == 0
    assert after["tags"]["position_error_mm"] is None
    assert not after["same_as_reference"] and after["changed_pixels"]["min"] > 0
    assert not after["unexpected_ids_all_frames"]


def test_flight_scoring_keeps_occluded_miss_and_joins_pose_by_exposure_stamp():
    """A bad ID, missing frame, and unpaired precheck must remain explicit."""
    corners = [[0, 0], [2, 0], [2, 2], [0, 2]]
    tag = {"id": 1, "in_frame": True, "occlusion": 0.0, "corners": corners}
    frames = {
        i: {"sample_ns": 10 + i, "annotations": {"valid": True, "tags": [dict(tag, occlusion=i - 1)]}}
        for i in (1, 2)
    }
    pose = [0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    measured = np.eye(4)
    measured[2, 3] = -1.0
    estimate = {"id": 1, "corners": corners, "camera_from_tag": measured.tolist()}
    report = {
        "kind": "tag",
        "tag_id": 1,
        "stamp_ns": 1,
        "valid": True,
        "quality": {"seen_ids": [1]},
        "estimate": estimate,
    }
    record = SimpleNamespace(
        manifest={"scene": {"tags": [{"id": 1, "x": 0.0, "y": 0.0}]}, "calibration": {"T_fcu_camera": np.eye(4)}},
        streams={
            "results": [report, dict(report, stamp_ns=2, quality={"seen_ids": [11]}, valid=False, estimate={})],
            "precheck": [{"tag_id": 1, "stamp_ns": 2, "visible": False}, {"stamp_ns": 3}],
        },
    )
    formal = _tags(record, "results", frames, {11: pose})
    assert formal["detection_rate"] == 0.5
    assert formal["unexpected_ids"] == 1 and formal["accepted"] == 1
    assert formal["corner_error_px"]["max"] == formal["position_error_mm"]["max"] == 0
    assert formal["visible_fraction"]["min"] == 0
    preview = _tags(record, "precheck", frames, {})
    assert preview["unmatched"] == 1 and preview["detection_rate"] == 0
    # The same JPEG and measured pose must be scored against the table in force
    # when that frame was delivered, regardless of a later ground_station route switch.
    record.manifest["started_ns"] = 0
    record.streams["events"] = [
        {
            "stage": "tag_cache",
            "t": 1.0,
            "csv": "tag_id,x,y,z,yaw_deg,size_m\n1,0.025,0,0,0,0.15\n",
        }
    ]
    frames[1]["arrival_ns"] = 999_999_999
    assert _tags(record, "results", frames, {11: pose})["position_error_mm"]["max"] == 0
    frames[1]["arrival_ns"] += 1
    assert _tags(record, "results", frames, {11: pose})["position_error_mm"]["max"] == 25
