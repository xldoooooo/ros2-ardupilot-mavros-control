"""Analytic fixtures for coverage accounting only. No controller or rendered flight is substituted."""

import json
import math
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest

from visual_simulation.aisle_passes import samples, trajectory
from visual_simulation.camera_rig import CameraRig, ExposureClock
from visual_simulation.cameras.schema import editable_rig
from visual_simulation.coverage import _join_line, _stream, evaluate_coverage
from visual_simulation.inspection_plan import (
    SIDE_CAMERAS,
    pixels,
    plate_corners,
    pose,
    preflight,
)
from visual_simulation.layout import default_layout, layout_scene, load_layout
from visual_simulation.visibility import Sightlines

LAYOUTS = Path(__file__).resolve().parents[2] / "visual_simulation" / "layouts"


def _path(points):
    """Analytic chords at 30 Hz with full samples at inspection points and interpolated yaw."""
    previous = np.array(pose(points[0]))
    seq = 0
    for row in points[1:]:
        destination = np.array(pose(row))
        delta = destination - previous
        n = max(1, math.ceil(np.linalg.norm(delta[:3]) * 30), math.ceil(abs(delta[5]) / math.radians(5)))
        for j in range(1, n + 1):
            yield seq, previous + delta * (j / n), row if j == n else None
            seq += 1
        previous = destination


@pytest.fixture(scope="module")
def survey():
    scene = layout_scene(load_layout(LAYOUTS / "pair-closed.json"))
    plan = scene["inspection_plan"]
    rig = CameraRig("04")
    clock = ExposureClock(rig.cameras)
    targets = {t["id"]: t for t in plan["targets"]}
    path, frames, events, line = [], [], [], []
    for seq, position, point in _path(plan["waypoints"]):
        t = seq / 30
        path.append({"t": t, "pose": position})
        transforms = rig.poses(position, t=t)
        images = {}
        for name, camera in rig.cameras.items():
            frame = {
                "camera_id": name,
                "seq": seq,
                "t": t,
                "frame": seq,
                "sample_ns": round(t * 1e9),
                "source_s": t,
                "session_id": "analytic",
                "exposure_ns": clock.time_ns(name, seq),
                "rig_hash": rig.rig_hash,
                "T_world_camera": transforms[name].tolist(),
                "path": f"{name}/{seq}.jpg",
                "sha256": f"fixture-{name}-{seq}",
                "width": camera["width"],
                "height": camera["height"],
            }
            frames.append(frame)
            images[name] = frame
        if point and point["inspection"]:
            for name, ident in point["target_ids"].items():
                xy = pixels(rig.cameras[name], transforms[name], plate_corners(targets[ident]))
                images[name]["visible"] = {str(ident): xy.mean(axis=0).tolist()}
            line.append({"event": "observed", "segment": point["index"], "t": t})
            events.append(
                {
                    "waypoint_index": point["index"],
                    "point_no": point["index"],
                    "command_id": "analytic",
                    "event_id": f"analytic-{point['index']}",
                    "photo_no": point["photo_no"],
                    "target_ids": point["target_ids"],
                    "plan_hash": plan["plan_hash"],
                    "rig_hash": rig.rig_hash,
                    "exposure_ns": images["down"]["exposure_ns"],
                    "arrival_ns": images["down"]["sample_ns"],
                    "images": images,
                }
            )
    return scene, samples(path), frames, events, line


def test_full_two_aisles_count_once_and_recover_real_line(survey):
    ledger = []
    report = evaluate_coverage(*survey, emit=ledger.append)
    assert report["passed"], report["errors"]
    assert report["valid_checkpoints"] == len(report["checkpoints"]) == 4
    assert report["valid_originals"] == report["originals_expected"] == 8
    assert not report["duplicates"] and not report["wrong_aisle"]
    assert report["cells_complete"] == 4
    assert report["covered_length_m"] == report["planned_length_m"] == 8
    assert report["distance_m"] > 2 * report["planned_length_m"]
    for lane in report["aisles"]:
        assert [p["direction"] for p in lane["passes"]] == [1, -1]
        assert lane["segments"] == [[2, 6]]
    (link,) = report["transitions"]
    assert link["complete"] and link["start_t"] < link["end_t"] <= link["recovered_t"] <= link["inspection_t"]
    assert link["start_t"] <= link["clearance"]["t"] <= link["end_t"]
    assert len(ledger) == len(survey[1]) * 2
    assert all(len(segment) == 3 for item in ledger for segment in item["segments"])
    json.dumps(report, allow_nan=False)


def test_overlapping_halves_do_not_form_a_continuous_pass():
    layout = default_layout(aisles=1, bays=2)
    layout["route"]["levels"] = [2]
    scene = layout_scene(layout)
    west = np.r_[np.linspace(1, 4.3, 100), np.linspace(4.3, 1, 100)]
    east = np.r_[np.linspace(7, 3.7, 100), np.linspace(3.7, 7, 100)]
    rows = samples({"t": i / 30, "pose": [x, 0, 1.25, 0, 0, 0]} for i, x in enumerate(np.r_[west, east]))
    result = trajectory(scene, rows)
    assert result["trajectory_gaps"] and not result["aisles_complete"]
    (lane,) = result["aisles"]
    assert lane["covered_length_m"] == 4 and lane["segments"] == [[2, 6]]
    assert not lane["passes"] and len(lane["partial_visits"]) == 2
    with pytest.raises(ValueError, match="回退"):
        samples(rows[::-1])


def test_no_credit_for_old_line_extension_or_lost_bridge(survey):
    scene, data, _, photos, line = survey
    checkpoints = [
        dict(p, t=e["images"]["down"]["t"], valid=True)
        for p, e in zip(scene["inspection_plan"]["checkpoints"], photos, strict=True)
    ]
    previous = [dict(r, segment=line[0]["segment"]) for r in line]
    false_lines = [dict(r, event="extension") for r in line] + previous
    missed = trajectory(scene, data, checkpoints, false_lines)
    assert not missed["valid_transitions"] and missed["transitions"][0]["recovered_t"] is None
    gap = (data[:, 2] > 0.6) & (data[:, 2] < 1.1)
    broken = trajectory(scene, data[~gap], checkpoints, line)
    assert broken["aisles_complete"] == 2
    assert not broken["valid_transitions"] and broken["trajectory_gaps"]


def test_line_recovery_needs_current_revision_and_fresh_unique_down_exposure(survey):
    plan = survey[0]["inspection_plan"]
    second = next(w for w in plan["checkpoints"] if w["aisle_id"] == "A02")
    observations = [
        {
            "t": i + 0.05,
            "segment": second["index"],
            "session": "S",
            "revision": 2,
            "age_s": 0.05,
            "stamp_ns": i,
            "frame_ns": i,
        }
        for i in range(1, 6)
    ]
    observations[0]["revision"] = 1
    observations[1]["age_s"] = 0.121
    observations[2]["stamp_ns"] = 0
    observations.append(observations[-1])
    sources = {i: {"source_t": i, "down_seq": i * 3} for i in (1, 2, 3, 5)}
    errors = []
    result = _join_line(plan, observations, sources, {"A02": ("S", 2)}, errors)
    assert len(result) == 1 and result[0]["down_seq"] == 15
    assert errors and "5 次" in errors[0]


def test_wrapped_yaw_is_continuous_but_an_attitude_reset_is_not(survey):
    scene = survey[0]
    trace = samples(
        {"t": i / 30, "pose": [0, 0, 1.25, 0, 0, math.radians(yaw)]}
        for i, yaw in enumerate((178, 179, -179, -178, 0, 1))
    )
    (gap,) = trajectory(scene, trace)["trajectory_gaps"]
    assert gap["start_t"] == 3 / 30 and gap["end_t"] == 4 / 30


def test_missing_exposures_leave_metric_gaps_without_changing_denominator(survey):
    scene, data, frames, events, line = survey
    sparse = [
        r
        for r in frames
        if not (
            r["camera_id"] == "gimbal_left"
            and r["T_world_camera"][1][3] < 0.5
            and 1.5 < r["T_world_camera"][0][3] < 2.65
        )
    ]
    result = evaluate_coverage(scene, data, sparse, events, line)
    assert not result["passed"] and result["exposures"]["gimbal_left"]["missing"]
    assert result["valid_originals"] == result["originals_expected"]
    assert len(result["cells"]) == 4 and result["cells_complete"] == 3
    (failed,) = [c for c in result["cells"] if not c["complete"]]
    assert failed["cell_id"] == "A01-north-L02" and failed["gaps"][0][0] == 2


def test_damaged_index_keeps_later_evidence_without_borrowing_the_other_lens(tmp_path):
    index = tmp_path / "frames.jsonl"
    first = {
        "camera_id": "gimbal_left",
        "frame": 5,
        "seq": 5,
        "exposure_ns": 20,
        "sample_ns": 21,
        "t": 1.0,
        "source_s": 1.0,
    }
    last = dict(first, frame=8, seq=8)
    index.write_text(
        "\n".join([json.dumps(first), "{", json.dumps(dict(first, camera_id="gimbal_right")), json.dumps(last)]),
        encoding="utf-8",
    )
    errors = []
    assert list(_stream(index, errors, "gimbal_left")) == [first, last]
    assert len(errors) == 1 and "2 条损坏记录" in errors[0]


def test_wrong_lane_invisible_and_duplicate_originals_do_not_count(survey):
    scene, data, frames, events, line = deepcopy(survey)
    events[0]["images"]["gimbal_left"]["T_world_camera"][1][3] += 1.7
    events[1]["images"]["gimbal_left"]["visible"].clear()
    events.append(events[-1])
    result = evaluate_coverage(scene, data, frames, events, line)
    assert not result["passed"] and result["wrong_aisle"] == result["duplicates"] == 1
    assert result["valid_checkpoints"] == 1
    assert result["valid_originals"] == 4 and result["originals_expected"] == 8
    assert result["checkpoints"][1]["images"]["gimbal_right"]["valid"]
    assert not result["checkpoints"][1]["images"]["gimbal_left"]["valid"]


def test_shadow_splits_visibility_and_yaw_swaps_world_faces(survey):
    scene = deepcopy(survey[0])
    rig = CameraRig("04")
    blocker = {
        "id": "shade",
        "kind": "obstacle",
        "center": [4, 0.239, 0.96],
        "size": [0.04, 0.002, 0.2],
        "active_s": [0, 1],
    }
    scene["world"]["boxes"].append(blocker)
    sight = Sightlines(scene, rig.cameras)
    ledger = []
    for i, (name, yaw) in enumerate(zip(SIDE_CAMERAS, (0, math.pi), strict=True)):
        transform = rig.poses([4, 0, 0.858, 0, 0, yaw], t=i)[name]
        sight.add(
            [{"camera_id": name, "t": i, "frame": i, "seq": i, "exposure_ns": i, "T_world_camera": transform}],
            ledger.append,
        )
    a, b = ledger[0]["segments"]
    assert a[0] == b[0] == "A01-north-L02" and a[2] < 4 < b[1]
    (clear,) = ledger[1]["segments"]
    assert clear[0] == a[0] and clear[1] < 4 < clear[2]
    assert set(sight.results()[0]["by_camera"]) == set(SIDE_CAMERAS)


@pytest.mark.parametrize("radial", [-0.18, 0.10])
def test_raw_frustum_intersections_land_on_the_distorted_sensor_edges(survey, radial):
    spec = editable_rig("04")
    lens = next(p for p in spec["profiles"] if p["profile_id"] == "lateral70")
    lens["D"] = [radial, 0.025, 0.002, 0.004, -0.001]
    name = "gimbal_left"
    next(c for c in spec["instances"] if c["camera_id"] == name)["output_mode"] = "raw"
    rig = CameraRig(spec)
    sight = Sightlines(survey[0], rig.cameras)
    matrix = rig.poses([4, 0, 0.85, 0, 0, 0.12])[name]
    sight.add([{"camera_id": name, "t": 0, "T_world_camera": matrix}])
    row = sight.results()[0]
    left, right = row["segments"][0]
    world = [[x, row["plane_y_m"], row["z"]] for x in (left, right)]
    camera = rig.cameras[name]
    # Allow a fraction of a pixel for the 4-pixel inverse-lens mesh.
    assert pixels(camera, matrix, world)[:, 0] == pytest.approx([0, camera["width"]], abs=0.01)


def test_reverse_example_with_a_mixed_camera_clock():
    spec = editable_rig("04")
    spec["rig_id"] = "inspection-04-mixed"
    next(c for c in spec["instances"] if c["camera_id"] == "down")["fps"] = 60
    scene = layout_scene(load_layout(LAYOUTS / "pair-reverse-lettuce.json"))
    result = preflight(scene, spec)
    assert result["clearance"]["airframe_04"]["separated"]
    assert not result["clearance"]["plant_travel"]["collision"]
    assert [c["tag_id"] for c in result["calibrations"]] == [0, 2]
    plan = scene["inspection_plan"]
    assert plan["transitions"][0]["end"] == "east"
    assert [w["yaw_deg"] for w in plan["checkpoints"]] == [-180, -180, 0, 0]
    assert [t["face"] for t in plan["targets"] if t["camera_id"] == "gimbal_left"] == [
        "south",
        "south",
        "north",
        "north",
    ]
