"""A camera-free SITL run still has a physical clock, control evidence and replay."""

import json
import os
import sys

import pytest

from visual_simulation.metrics import evaluate, export
from visual_simulation.preflight import prepare
from visual_simulation.recording import Recorder, Recording
from visual_simulation.replay import check_recording


def _record(path):
    """Record one observed 5 s wait, then a second wait interrupted before its end."""
    options = {"video": {"backend": "none"}, "correction": "off", "timed_calibration": True}
    spec = prepare("sitl", "fuyang", None, options, 42)
    writer = Recorder(path, **spec)
    try:
        for seq, (t, active) in enumerate(((0., False), (.1, True), (5.1, False), (6., True))):
            pose = [float(seq), 0., 1., 0., 0., 0.]
            fields = {"stamp_ns": writer.started_ns + round(t * 1e9), "pose": pose}
            writer.append("truth", t, **fields)
            writer.append("ekf", t, **fields)
            writer.append("reference", t, **fields, seq=seq, waypoint=int(seq == 3), calibration=active)
        writer.event("calibration", "保持航点", t=.1)
    finally:
        writer.close("cancelled")
    return Recording(path)


def test_no_image_timeline_and_metrics_do_not_load_camera(tmp_path, monkeypatch):
    for name in ("cv2", "visual_simulation.camera", "visual_simulation.cameras.schema"):
        monkeypatch.setitem(sys.modules, name, None)
    path = tmp_path / "flight"
    record = _record(path)
    assert all(record.manifest[key] is None for key in ("camera", "image_camera", "calibration"))
    assert "--camera" not in record.manifest["reproduce"]
    assert not {p.name for p in path.iterdir()} & {"frames", "camera.yaml", "calibration.yaml", "rig_frames"}
    assert check_recording(path, record.manifest) == {"warnings": []}
    assert record.at("truth", .1)["pose"][0] == 1.
    output = tmp_path / "export"
    export(record, output)
    stats = json.loads((output / "metrics.json").read_text())
    assert stats == evaluate(Recording(path, metrics_only=True))
    assert not stats["camera"]["enabled"] and stats["camera"]["frames"] == 0
    assert stats["jobs"] == [] and stats["synchronization"]["journal_samples"] == 0
    assert [item["duration_s"] for item in stats["timed_holds"]] == [5., None]
    record.streams["reference"][2]["seq"] += 1
    assert evaluate(record)["timed_holds"][0]["duration_s"] is None
    with pytest.raises(ValueError, match="无图"):
        check_recording(path, dict(record.manifest, camera={"name": "refresh"}))


@pytest.fixture
def no_camera_ui(monkeypatch):
    if "QT_QPA_PLATFORM" not in os.environ:
        monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    from visual_simulation.workbench import window

    monkeypatch.setattr(window, "Renderer", lambda *_: pytest.fail("unexpected renderer"))
    monkeypatch.setattr(window, "load_camera", lambda *_: pytest.fail("unexpected lens"))
    return QApplication.instance() or QApplication([]), window


def test_workbench_steps_on_truth_without_simulating_exposures(tmp_path, no_camera_ui):
    app, window = no_camera_ui
    record = _record(tmp_path / "record")
    widget = window.WorkbenchWindow(record=record.path)
    try:
        assert widget.record and "无图" in widget.context.text() and "定时校准" in widget.context.text()
        assert widget.world.camera is None and not widget.overlay_file.isEnabled()
        assert widget.image.picture is None and "关闭虚拟成像" in widget.image.note
        assert widget.transport.next.text() == "下一位姿"
        widget.transport.step(1)
        assert widget.transport.t == .1
        widget.evidence.setCurrentWidget(widget.evidence.phases)
        assert widget.evidence.phases.rowCount() == 4
        widget.evidence.phase_jump(1, 0)
        assert widget.transport.t == 5.1
        widget.clone_record()
        assert widget.editing and widget.options["timed_calibration"] and widget.renderer is None
        spec = widget._input()
        assert spec["camera"] is None and spec["calibration"] is None
        output, args = window.prepare_run(spec["scene"], None, "sitl", spec["experiment"], 42, tmp_path / "draft")
        assert "--camera" not in args and not (output.parent / "camera.yaml").exists()
    finally:
        widget.close()
        app.processEvents()


def test_no_image_session_observer_uses_map_only(tmp_path, no_camera_ui):
    app, window = no_camera_ui
    record = _record(tmp_path / "record")
    scene = record.manifest["scene"]
    widget = window.WorkbenchWindow(scene=scene, camera=None)
    try:
        widget.attach_session(dict(record.manifest, station_id="isolated"))
        pose = record.at("truth", .1)["pose"]
        widget.update_session(scene, pose, 0, "定时校准")
        assert widget.world.pose == pose and widget.world.mode.currentIndex() == 0
        assert widget.world.camera is None and widget.image.picture is None
    finally:
        widget.close()
        app.processEvents()


def test_replay_separates_reused_tickets_and_checks_frozen_request(tmp_path):
    from visual_simulation.workbench.routes import replay_routes

    record = _record(tmp_path / "record")
    scene = record.manifest["scene"]
    executions = []
    for n in range(2):
        request = {"session": "test", "number": n + 1, "lease_generation": 8 + n, "photo_nos": [f"id-{n}"]}
        execution = {"ticket": 3, "points": [scene["waypoints"][n]], "request": request}
        executions.append(execution)
        record.streams["events"].append(dict(execution, stage="submitted", t=n + 1))
    record.manifest.update(station_id="test", executions=executions)
    _, first, second = replay_routes(record, scene)
    assert [r.scene["waypoints"][0]["photo_no"] for r in (first, second)] == ["id-0", "id-1"]
    assert "photo_no" not in scene["waypoints"][0]
    record.streams["events"][-1]["request"] = executions[0]["request"]
    with pytest.raises(ValueError, match="提交请求"):
        replay_routes(record, scene)
