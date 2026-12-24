"""Geometric and observer-only replay contracts, independent of a GPU or flight stack."""

import os
from copy import deepcopy
from math import pi
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
import pytest
from PySide6.QtGui import QVector3D
from PySide6.QtWidgets import QApplication

from visual_simulation.camera import Projection, image_camera, scene_camera
from visual_simulation.recording import sha256
from visual_simulation.render3d import aircraft, frustum, position
from visual_simulation.scene import load_scene, tag_corners
from visual_simulation.workbench.gimbal import _product
from visual_simulation.workbench.window import WorkbenchWindow


@pytest.mark.parametrize(("yaw", "altitude"), [(0., 1.25), (pi/2, 1.25), (-pi/2, 2.75)])
def test_observer_axes_intrinsics_and_mount(yaw, altitude):
    scene = load_scene("fuyang")
    lens = image_camera(scene_camera(scene, "refresh"), {"rectify": True, "residual_px": 0})
    pose = [-.1, 0., altitude, 0., 0., yaw]
    camera = frustum(lens["width"], lens["height"], lens["K"], lens["T_fcu_camera"])
    body = aircraft(pose)
    assert position([1, -2, 3]) == QVector3D(100, 300, 200)
    pixels = []
    corners = tag_corners(scene["tags"][0])
    for xyz in corners:
        local = body["rotation"].conjugated().rotatedVector(position(xyz) - body["at"])
        ray = camera["rotation"].conjugated().rotatedVector(local - camera["at"])
        u = (-ray.x()/ray.z() - camera["left"]) / (camera["right"]-camera["left"])
        v = (ray.y()/ray.z() + camera["top"]) / (camera["top"]-camera["bottom"])
        pixels.append([u*lens["width"]-.5, v*lens["height"]-.5])
    ideal = Projection(pose, lens, scene["ground_z"]).project(corners)
    np.testing.assert_allclose(pixels, ideal, atol=.001)


@pytest.fixture
def window():
    app = QApplication.instance() or QApplication([])
    widget = WorkbenchWindow(scene="fuyang")
    yield widget
    widget.editor.saved = widget.editor.scene
    widget.close()
    app.processEvents()


def test_box_move_and_read_only_selection(window, monkeypatch):
    """Preview and freeze do not alter physical state, committed draft or launch anything."""
    app = window
    source = deepcopy(app.editor.scene)
    app.editor.move_object("boxes", 0, 0, [12, 3.75])
    assert app.editor.scene["world"]["boxes"][0]["center"] == [12, 3.75, 2]
    assert app.editor.scene["world"]["targets"] == source["world"]["targets"]
    app.editor.history(True)
    assert app.editor.scene == source
    starts = []
    monkeypatch.setattr(app.experiment, "launch", starts.append)
    app.attach_session()
    pose = [0., 0., .1, 0., 0., 0.]
    app.offsets[0].setValue(.02)
    app.update_session(source, pose, 2, "draft")
    assert app.world.pose == pose
    assert app.world.preview == pytest.approx([20.44, 0., 1.25, 0., 0., 0.])
    assert "Tag 4 NEXT" in app.tip.text()
    assert source["waypoints"][2]["x"] == 20.42
    app.live_freeze.click()
    app.update_session(None, None, None, "lost")
    assert app.world.pose == pose and app.context.text() == "draft"
    app.live_freeze.click()
    app.update_session(None, None, None, "lost")
    assert app.world.pose is app.world.preview is None
    app.launch()
    assert not starts


def test_media_relocates_and_rejects_other_ticket_or_damaged_product(tmp_path):
    path = tmp_path / "public/sitl/session-a/one.jpg"
    path.parent.mkdir(parents=True)
    path.write_bytes(b"processed")
    item = {"ftp_path": "/sitl/session-a/one.jpg", "session_id": "session-a", "state": "ready",
            "metadata": {"command_id": "03-a", "mission_sequence": 3}, "processed_sha256": sha256(path)}
    this = {"command_id": "03-a", "ticket": 3}
    assert _product(tmp_path, item, this) == path
    with pytest.raises(ValueError, match="票据"):
        _product(tmp_path, item, {**this, "ticket": 4})
    path.write_bytes(b"damaged")
    with pytest.raises(ValueError, match="摘要"):
        _product(tmp_path, item, this)


def test_replay_matches_pts_and_leaves_missing_samples_blank(window, monkeypatch):
    replay = window.gimbal
    replay.show()
    replay.video = SimpleNamespace(metadata=lambda index: {"index": index}, close=lambda: None)
    replay.indices = {0: 0, 71: 1}
    replay.exposures = [{"pts_ms": i} for i in (0, 36, 71)]
    replay.times = [5., 5.036, 5.071]
    replay.max_age = .05
    shown = []
    monkeypatch.setattr(replay.capture, "video", lambda _replay, idx, sample: shown.append((idx, sample)))
    replay.display(5.037)
    assert not shown and "缺少 PTS" in replay.capture.caption.text()
    replay.display(5.072)
    assert shown == [(1, replay.exposures[-1])]
    replay.display(6.)
    assert replay.current is None


def test_registered_scan_and_piecewise_plan_are_causal(tmp_path):
    from visual_simulation.recording import Recording
    from visual_simulation.workbench.planning import SUBDIVISIONS, PlanningReplay

    points = np.array([[1., 2., 3.]], dtype="<f4")
    np.save(tmp_path / "scan.npy", points)
    segment = {"duration": .5, "x": [1., 2., 3., 4.], "y": [0.]*4, "z": [1.25, 0., 0., 0.]}
    scan = {"t": 1., "count": 1, "path": "scan.npy"}
    plan = {"t": 1., "mode": 1, "ready": True, "segments": [segment, {**segment, "x": [5., 0., 0., 0.]}]}
    record = SimpleNamespace(path=tmp_path, streams={"scans": [scan], "plans": [plan, {"t": 1.01, "mode": 0}]},
                             manifest={"scene": load_scene("aisle"), "planner": {"frame": "map", "mode": "identity"}})
    record.at = Recording.at.__get__(record)
    replay = PlanningReplay()
    replay.seek(record, .5)
    assert replay.xyz is replay.lines is None
    replay.seek(record, 1.02)
    np.testing.assert_array_equal(replay.xyz, points)
    assert replay.lines[2*SUBDIVISIONS-1].tolist() == [3.25, 0., 1.25]
    assert replay.lines[2*SUBDIVISIONS].tolist() == [5., 0., 1.25]
    replay.seek(record, 1.3)
    assert replay.xyz is None and replay.lines is not None
    replay.seek(record, 2.)
    assert replay.lines is None
    record.manifest["planner"]["mode"] = "unknown"
    with pytest.raises(ValueError, match="恒等"):
        replay.seek(record, 1.02)


def test_strategy_round_trip_preserves_native_and_simulated_hover(window):
    from visual_simulation.experiment import load_experiment
    from visual_simulation.workbench.settings import Settings

    for strategy, native in (("hover_on_obstacle", True), ("hover_on_obstacle", False), ("avoid", True)):
        options = load_experiment({"strategy": strategy, "native_planner": native})
        assert Settings(window, options, 42).updated() == options
