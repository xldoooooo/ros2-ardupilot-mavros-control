"""Exercise the frozen multi-aisle plan, edits and ground_station safety checks without a controller."""

from copy import deepcopy
from pathlib import Path

import pytest

from visual_simulation.inspection_plan import build_plan, check_path, preflight
from visual_simulation.layout import (
    default_layout,
    layout_digests,
    layout_scene,
    load_layout,
)


@pytest.mark.parametrize("farm,length", [("fuyang", 30), ("jiande", 40)])
def test_every_enabled_tier_has_two_end_bays_and_a_powered_return(farm, length):
    layout = default_layout(farm)
    plan = build_plan(layout)
    assert plan == build_plan(load_layout(layout))
    assert plan["planned_length_m"] == 5 * length
    assert plan["route_length_m"] > 5 * length * 6
    assert len(plan["transitions"]) == 4
    assert len(plan["waypoints"]) <= 256
    assert [job["window"] for job in plan["calibrations"]] == [list(range(i + 1)) for i in range(5)]
    assert len(plan["cells"]) == 5 * 6 * 2
    assert len(plan["checkpoints"]) == len({row["photo_no"] for row in plan["checkpoints"]})
    assert len(plan["targets"]) == 2 * len(plan["checkpoints"])
    targets = {t["id"]: t for t in plan["targets"]}
    for cell in plan["cells"]:
        x = {t["center"][0] for t in targets.values() if t["cell_id"] == cell["cell_id"]}
        assert x == {cell["start_x_m"] + 1, cell["end_x_m"] - 1}
    for row in plan["checkpoints"]:
        left, right = (targets[row["target_ids"][name]] for name in ("gimbal_left", "gimbal_right"))
        assert (left["center"][1] - right["center"][1]) * row["direction"] > 0
        assert left["normal_y"] == -right["normal_y"]
    for row in (plan["waypoints"][0], plan["waypoints"][-1]):
        assert (row["x"], row["y"]) == (0, 0)
        assert not row["inspection"]


def test_minimal_and_reversed_paths_do_not_reassign_physical_ids():
    layout = default_layout("jiande", 2, bays=1, species="lettuce")
    layout["route"].update(levels=[2], calibration="first")
    layout["aisles"][0]["east_open"] = False
    forward = build_plan(layout)
    assert len(forward["cells"]) == 4 and len(forward["checkpoints"]) == 2
    assert forward["transitions"][0]["end"] == "west"
    assert [r["kind"] for r in forward["waypoints"]].count("return_pass") == 2
    assert [c["window"] for c in forward["calibrations"]] == [[0], [1]]
    layout["route"]["direction"] = "reverse"
    reverse = build_plan(layout)
    for old, new in zip(forward["checkpoints"], reverse["checkpoints"], strict=True):
        assert old["target_ids"]["gimbal_left"] == new["target_ids"]["gimbal_right"]
        assert old["yaw_deg"] == 0 and new["yaw_deg"] == -180
    assert forward["plan_hash"] != reverse["plan_hash"]


def test_fixed_east_changes_heading_and_lens_assignment_only():
    layout = default_layout("jiande")
    original = build_plan(layout)
    hashes = layout_digests(layout)
    layout["revision"] = 2
    layout["route"]["direction"] = "fixed_east"
    assert load_layout(Path(__file__).parents[2] / "visual_simulation/layouts/jiande-04.json") == layout
    plan = build_plan(layout)
    revised = layout_digests(layout)
    for key in ("binding_hash", "appearance_hash", "sensor_hash"):
        assert hashes[key] == revised[key]
    assert original["plan_hash"] != plan["plan_hash"]
    assert original["calibrations"] == plan["calibrations"]
    assert original["transitions"] == plan["transitions"]
    for old, new in zip(original["waypoints"], plan["waypoints"], strict=True):
        assert new["yaw_deg"] == 0
        assert all(new[key] == value for key, value in old.items() if key not in ("yaw_deg", "target_ids"))
    for old, new in zip(original["targets"], plan["targets"], strict=True):
        assert old["id"] == new["id"] and old["center"] == new["center"]
        assert new["camera_id"] == ("gimbal_left" if new["face"] == "north" else "gimbal_right")
    layout["route"]["levels"] = [1, 2, 3]
    assert all(r["yaw_deg"] == 0 for r in build_plan(layout)["waypoints"])


def test_east_crossing_requires_both_open_ends_and_an_actual_destination_marker():
    layout = default_layout(aisles=2, bays=2)
    layout["route"]["levels"] = [2]
    tag = dict(layout["tags"][1], id=8, x=7)
    layout["tags"].append(tag)
    del layout["configured_tags"]
    plan = build_plan(layout)
    assert plan["transitions"][0]["end"] == "east"
    assert plan["calibrations"][1]["tag_id"] == 8
    assert plan["checkpoints"][-1]["direction"] == -1
    layout["aisles"][0]["east_open"] = False
    scene = layout_scene(layout)
    assert scene["inspection_plan"]["transitions"][0]["end"] == "west"
    assert preflight(scene)["clearance"]["clearance_m"] > 0


def test_edited_racks_markers_and_paired_stops():
    layout = default_layout(aisles=3, bays=2)
    layout["racks"][1]["pitch_m"] = 0.53
    layout["tags"][0]["x"] += 0.06  # Independent tracker sheet, only printing changes.
    inspected = build_plan(layout)
    assert inspected["waypoints"][1]["x"] == pytest.approx(1 - 0.107)
    assert inspected["cells"][10]["z"] == pytest.approx(inspected["cells"][11]["z"])
    layout["targets"] = [{"id": 1, "center": [3.1, 0.42, 0.46]}, {"id": 2, "center": [3.1, -0.42, 0.46]}]
    updated = build_plan(layout)
    assert updated["checkpoints"][0]["x"] == 3.1
    layout["targets"][1]["center"][0] -= 0.9
    with pytest.raises(ValueError, match="越出"):
        build_plan(layout)
    layout["targets"] = [{"id": 999, "size": [0.04, 0.006, 0.04]}]
    with pytest.raises(ValueError):
        build_plan(layout)


def test_plan_edits_cannot_delete_an_end_gate_or_relabel_a_connection():
    layout = default_layout(aisles=2, bays=1)
    layout["route"]["levels"] = [2, 3]
    rows = build_plan(layout)["waypoints"]
    layout["route"]["waypoints"] = rows
    rows[3]["x"] += 0.01
    assert build_plan(layout)["checkpoints"][0]["x"] == 3.01
    rows[4]["x"] -= 1
    with pytest.raises(ValueError, match="端面"):
        build_plan(layout)
    rows[4]["x"] += 1
    rows[4]["inspection"] = True
    with pytest.raises(ValueError, match="引用"):
        build_plan(layout)


def test_manual_sweep_never_shortcuts_across_racks_or_uses_stale_references():
    scene = layout_scene(default_layout(aisles=2, bays=1))
    a = {"x": 3, "y": 0, "z": 1.25, "yaw_deg": 0}
    b = dict(a, y=1.7)
    with pytest.raises(ValueError, match="净空不足"):
        check_path(scene, [b], start=a)
    with pytest.raises(ValueError, match="未配置"):
        check_path(scene, [dict(a, tag_id=52)], start=a)
    with pytest.raises(ValueError, match="寻码航段"):
        check_path(scene, [dict(a, tag_id=0)], start=a, search=True)
    for key in ("waypoints", "targets"):
        changed = deepcopy(scene)
        if key == "waypoints":
            changed[key][2]["x"] += 0.01
        else:
            changed["world"][key][0]["center"][2] += 0.01
        with pytest.raises(ValueError, match="航线|标牌"):
            preflight(changed)


def test_frozen_native_mesh_version_is_checked_independently_of_editor_default():
    scene = layout_scene(default_layout(aisles=1, bays=1), mesh_version=1)
    assert preflight(scene)["plan_hash"] == scene["inspection_plan"]["plan_hash"]
    scene["world"]["crop"]["mesh_version"] = 999
    with pytest.raises(ValueError, match="几何版本"):
        preflight(scene)
