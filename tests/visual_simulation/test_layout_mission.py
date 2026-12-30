"""Exercise the actual 02 parser and YAML adapter without a flight controller."""

import json
import math
import socket
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest
import yaml

from ground_station_core.config import MAX_WAYPOINT_COUNT
from ground_station_core.models import WaypointFlightStrategy
from ground_station_core.ros_controller import validate_waypoint_task
from ground_station_core.upstream.mapping import parse_command
from visual_simulation.camera_rig import load_rig
from visual_simulation.inspection_media.peer import prepare_route, stage_route
from visual_simulation.layout import default_layout, layout_scene
from visual_simulation.recording import ROOT, sha256
from visual_simulation.scene import load_scene, save_scene
from visual_simulation.sitl.mission import Mission, _check_layout
from visual_simulation.sitl.station_link import (
    _check_layout_path,
    _dispatch,
    route_rows,
)


def test_shared_rig_ready_before_first_simulator_packet(monkeypatch):
    """A slow camera setup after spawn can overflow even a warmed renderer's input queue."""
    from visual_simulation.sitl.feed import Feed

    mission = Mission.__new__(Mission)
    mission.options = {"correction": "multi"}
    mission.ctrl, mission.stack = Mock(), Mock()
    feed = Feed.__new__(Feed)
    mission.node = SimpleNamespace(feed=feed)
    feed.rig, feed.shared, feed.cfg = object(), None, {"shared_camera": True}
    feed.ue = True
    feed.rec, feed.node = Mock(), mission.node
    camera = Mock()
    monkeypatch.setattr("visual_simulation.sitl.shared.SharedCamera", camera)
    monkeypatch.setattr("visual_simulation.sitl.odometry.Publisher", Mock())
    mission.stack.start_simulator.side_effect = RuntimeError("simulator unavailable")
    with pytest.raises(RuntimeError, match="simulator unavailable"):
        mission.start()
    assert feed.shared is camera.return_value
    feed.prepare_shared()
    camera.assert_called_once_with(feed.rec, feed.node)


def _layout():
    """Two camera events, two calibration-only stops and a single continuous return."""
    rows = [
        {"index": 1, "x": 0, "y": 0, "z": 1.25},
        {"index": 2, "x": 1, "y": 0, "z": 1.25, "tag_id": 0},
        {
            "index": 3,
            "x": 3,
            "y": 0,
            "z": 1.25,
            "inspection": True,
            "photo_no": "A01-L3",
        },
        {"index": 4, "x": 5, "y": 0, "z": 1.25},
        {"index": 5, "x": 5, "y": 1.7, "z": 1.25, "yaw_deg": -180},
        {
            "index": 6,
            "x": 3,
            "y": 1.7,
            "z": 1.25,
            "yaw_deg": -180,
            "inspection": True,
            "photo_no": "A02-L3",
        },
        {
            "index": 7,
            "x": 1,
            "y": 1.7,
            "z": 1.25,
            "yaw_deg": -180,
            "tag_id": 8,
            "continue_window": True,
        },
        {"index": 8, "x": 0, "y": 1.7, "z": 1.25, "yaw_deg": -180},
        {"index": 9, "x": 0, "y": 0, "z": 1.25},
    ]
    return {
        "waypoints": rows,
        "layout_hash": "a" * 64,
        "inspection_plan": {"plan_hash": "b" * 64, "waypoints": deepcopy(rows)},
    }


def _command(stage):
    data = dict(stage, id=str(uuid4()), type=1, clientNo="sim", commandNo="02")
    return parse_command(data, "sim")


def test_one_layout_ticket_keeps_turns_out_of_photos_and_uses_declared_windows(
    tmp_path,
):
    scene = _layout()
    route = prepare_route(_command(stage_route(scene)), scene, tmp_path)
    assert route.point_indexes == tuple(range(1, 10))
    assert route.photo_nos == ("", "", "A01-L3", "", "", "A02-L3", "", "", "")
    assert [i for i, p in enumerate(route.waypoints, 1) if p.is_inspection] == [3, 6]
    assert route.waypoints[5].yaw == -math.pi
    assert [
        (p.calibration_tag_id, p.continue_window)
        for p in route.waypoints
        if p.is_calibration
    ] == [(0, False), (8, True)]
    frozen = json.loads((tmp_path / "route.json").read_text())
    assert frozen["profile_sha256"] == sha256(tmp_path / "profile/layout.yaml")
    assert frozen["layout_hash"] == scene["layout_hash"]
    assert frozen["payload"]["routeId"] == "layout-" + frozen["plan_hash"]
    assert len(frozen["points"]) == len(scene["waypoints"])


def test_stale_or_tampered_plan_cannot_fall_back_to_ten_points(tmp_path):
    scene = _layout()
    altered = stage_route(scene)
    altered["taskPoints"][4]["x"] = 3
    with pytest.raises(ValueError, match="02"):
        prepare_route(_command(altered), scene, tmp_path)
    assert not (tmp_path / "route.json").exists()
    scene["waypoints"][3]["x"] += 1
    with pytest.raises(ValueError, match="冻结"):
        stage_route(scene)
    del scene["inspection_plan"]
    with pytest.raises(ValueError, match="缺少"):
        stage_route(scene)


def test_full_route_keeps_production_maximum_and_single_dispatch(tmp_path):
    scene = _layout()
    rows = scene["waypoints"]
    rows.extend(
        {"index": i, "x": 0, "y": i / 100, "z": 1.25}
        for i in range(len(rows) + 1, MAX_WAYPOINT_COUNT + 1)
    )
    scene["inspection_plan"]["waypoints"] = deepcopy(rows)
    route = prepare_route(_command(stage_route(scene)), scene, tmp_path)
    assert len(route.waypoints) == MAX_WAYPOINT_COUNT
    rows.append(dict(rows[-1], index=MAX_WAYPOINT_COUNT + 1))
    scene["inspection_plan"]["waypoints"] = deepcopy(rows)
    with pytest.raises(ValueError, match="最多"):
        _command(stage_route(scene))


@pytest.mark.parametrize("farm", ["fuyang", "jiande"])
def test_full_layout_roundtrip_preserves_02_coordinates_ids_and_calibration_modes(
    tmp_path, farm
):
    source = layout_scene(default_layout(farm))
    save_scene(source, tmp_path / "scene.yaml")
    scene = json.loads(json.dumps(load_scene(tmp_path / "scene.yaml")))
    plan = source["inspection_plan"]
    assert plan == scene["inspection_plan"]
    route = prepare_route(_command(stage_route(scene)), scene, tmp_path)
    points = validate_waypoint_task(
        route.waypoints,
        coordinate_frame="odom",
        strategy=WaypointFlightStrategy.LINE_FOLLOW,
    )
    for row, submitted in zip(plan["waypoints"], route_rows(points), strict=True):
        for key in ("x", "y", "z", "yaw_deg"):
            assert submitted[key] == pytest.approx(row[key])
    photos = [n for n in route.photo_nos if n]
    assert len(set(photos)) == len(photos)
    assert photos == [c["photo_no"] for c in plan["checkpoints"]]
    assert [
        (p.calibration_tag_id, p.continue_window) for p in points if p.is_calibration
    ] == [(job["tag_id"], job["mode"] == "NEXT") for job in plan["calibrations"]]


@pytest.mark.parametrize("name", ["short", "fuyang", "mixed"])
def test_old_profiles_keep_original_02_and_local_insertions(tmp_path, name):
    scene = load_scene("fuyang")
    if name == "short":
        scene["waypoints"] = scene["waypoints"][:2]
    elif name == "mixed":
        case = yaml.safe_load(
            (ROOT / "visual_simulation/inspection_media/mixed.yaml").read_text()
        )["cases"][0]
        scene.update(case["replace"])
    stage = stage_route(scene)
    assert stage["routeId"] == name
    route = prepare_route(_command(stage), scene, tmp_path)
    assert len(route.waypoints) == len(scene["waypoints"])
    assert len(stage["taskPoints"]) == (10 if name == "fuyang" else 2)
    if name == "mixed":
        assert route.point_indexes == (1, 0, 2)
        assert [(p.is_inspection, p.is_calibration) for p in route.waypoints] == [
            (False, False),
            (False, True),
            (True, True),
        ]


def test_camera_error_aborts_execution_but_allows_cleanup_observation(monkeypatch):
    mission = Mission.__new__(Mission)
    mission.node = SimpleNamespace(feed=SimpleNamespace(error="camera failure"))
    mission.poll_control = Mock()
    mission.rec = SimpleNamespace(timeline_error=None)
    mission.stack, mission.telemetry, mission.cleaning = Mock(), None, False
    monkeypatch.setattr("select.select", lambda *_: ([], [], []))
    with pytest.raises(RuntimeError, match="camera failure"):
        mission.wait(lambda: True, 1, "本轮任务")
    mission.node.feed.error = None
    mission.rec.timeline_error = "timeline failure"
    with pytest.raises(RuntimeError, match="timeline failure"):
        mission.wait(lambda: True, 1, "本轮任务")
    mission.cleaning = True
    assert mission.wait(lambda: True, 1, "确认降落")
    mission.stack.check.side_effect = RuntimeError("flight stack failed")
    with pytest.raises(RuntimeError, match="flight stack failed"):
        mission.wait(lambda: True, 1, "确认降落")


def test_unsupported_ue_live_tag_hiding_is_rejected_without_scheduling():
    feed = SimpleNamespace(ue=True, schedule=Mock())
    mission = SimpleNamespace(ctrl=Mock(), node=SimpleNamespace(feed=feed), rec=Mock(),
                              options={"video": {"backend": "ue"}})
    command = {"op": "inject", "action": "hide_tags", "duration_s": 2}
    client, server = socket.socketpair()
    with client, server:
        with pytest.raises(ValueError, match="UE"):
            _dispatch(mission, command, server)
        feed.schedule.inject.assert_not_called()
        assert _dispatch(mission, dict(command, action="camera_stop"), server) is None
        feed.schedule.inject.assert_called_once_with("camera_stop", 2)


def test_dual_aisle_preflight_checks_actual_selection_search_and_ground_station_edits(tmp_path):
    layout = default_layout("jiande", 2, bays=2)
    layout["route"]["levels"] = [2]
    scene = layout_scene(layout)
    options = {
        "inspection": True,
        "camera_rig": load_rig("04"),
        "sensors": "down,gimbal_left",
        "tag_search": True,
        "search_forward_clearance_m": 0.6,
    }
    rec = SimpleNamespace(
        path=tmp_path,
        manifest={"scene": scene, "experiment": options},
        event=Mock(),
        update=Mock(),
    )
    with pytest.raises(ValueError, match="gimbal_right"):
        _check_layout(rec)
    options.update(sensors="all", search_forward_clearance_m=1.0)
    with pytest.raises(ValueError, match="前向搜索"):
        _check_layout(rec)
    rec.update.assert_not_called()
    options.update(search_forward_clearance_m=0.6)
    _check_layout(rec)
    frozen = json.loads((tmp_path / "inspection_plan.json").read_text())
    assert (
        frozen["plan_hash"]
        == rec.update.call_args.kwargs["plan_preflight"]["plan_hash"]
    )
    route = prepare_route(_command(stage_route(scene)), scene, tmp_path)
    rows = route_rows(route.waypoints)
    before = SimpleNamespace(task_pose=(0, 0, 1.25, 0))
    _check_layout_path(rec, before, rows, search=True)
    assert rec.event.call_args.kwargs["result"]["clearance_m"] > 0
    rows[3]["y"] = layout["racks"][1]["y"]
    with pytest.raises(ValueError, match="净空"):
        _check_layout_path(rec, before, rows, search=True)
    rec.event.assert_called_once()
    options.update(inspection=False, camera_rig=load_rig("01"))
    _check_layout(rec)
    manual = rec.update.call_args.kwargs["plan_preflight"]
    assert manual["planning_rig_hash"] == load_rig("04")["rig_hash"] and "rig_hash" not in manual
