"""Offscreen editor and replay checks using small public scenes and the shared recorder."""

from __future__ import annotations

import json
import os
import shutil
import sys
import time
from pathlib import Path
from tempfile import TemporaryDirectory

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtCore import QEventLoop, Qt, QTimer
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from visual_simulation.camera import load_camera
from visual_simulation.experiment import load_experiment
from visual_simulation.metrics import evaluate
from visual_simulation.recording import Recorder
from visual_simulation.sample import run
from visual_simulation.scene import load_scene
from visual_simulation.workbench.editor import GeneratorDialog
from visual_simulation.workbench.settings import Settings
from visual_simulation.workbench.window import WorkbenchWindow


def until(condition, timeout=5.):
    """Give the actual Qt event loop and the image decoder a chance to finish."""
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        loop = QEventLoop()
        QTimer.singleShot(15, loop.quit)
        loop.exec()
    assert condition()


@pytest.fixture
def window():
    app = QApplication.instance() or QApplication([])
    widget = WorkbenchWindow(camera="standard")
    widget.resize(1300, 760)
    widget.show()
    app.processEvents()
    yield widget
    widget.editor.saved = widget.editor.scene  # No modal prompts during teardown.
    widget.close()
    app.processEvents()


def sample_at(path, speed=1.):
    scene = load_scene({"name": "test", "waypoints": [
        {"x": x, "y": 0., "z": 1.} for x in (0., .5, 0.)
    ]})
    camera = load_camera("standard")
    settings = load_experiment({
        "sample": {"speed_m_s": speed, "hold_s": .1}, "video": {"fps": 10},
        "odin": {"outages": [[.27, .32]]},
    })
    writer = Recorder(path, scene, camera, camera, settings, 42, "sample")
    run(writer)
    writer.event("note", "检查交接字段", t=.314, job="A7", session="B2", revision=2, window=[0, 1])
    writer.close("success")
    return path


def test_scene_controls_drag_validate_and_round_trip(window, tmp_path):
    w = window
    until(lambda: w.image.shown is not None)
    assert len(w.map.fov) == 4
    w.pose.controls[5].setValue(90)
    w.pose.controls[2].setValue(2)
    QTest.mouseDClick(w.map, Qt.MouseButton.LeftButton, pos=w.map.screen((1., .3)).toPoint())
    assert w.pose.pose() == pytest.approx([1., .3, 2., 0., 0., 1.5708], abs=.01)
    until(lambda: w.image.shown[0] == w.image.target)

    w.editor.select("tags", 1)
    QTest.mousePress(w.map, Qt.MouseButton.LeftButton, pos=w.map.screen((3, 0)).toPoint())
    target = w.map.screen((3, .25)).toPoint()
    QTest.mouseMove(w.map, target)
    QTest.mouseRelease(w.map, Qt.MouseButton.LeftButton, pos=target)
    assert w.editor.scene["tags"][1]["y"] == pytest.approx(.25, abs=.01)
    assert w.editor.scene["waypoints"][1]["y"] == 0
    assert w.editor.scene["configured_tags"][1]["y"] == 0
    w.editor.select("configured_tags", 1)
    w.editor.reset.click()
    assert w.editor.table.item(1, 2).text() == str(w.editor.scene["tags"][1]["y"])
    w.editor.undo.click()
    assert w.editor.scene["configured_tags"][1]["y"] == 0
    w.editor.table.item(1, 2).setText("0.123")
    assert w.editor.scene["configured_tags"][1]["y"] == .123
    w.editor.undo.click()
    assert w.editor.scene["configured_tags"][1]["y"] == 0
    w.editor.redo.click()
    w.editor.select("lines", 0)
    w.editor.table.item(0, 3).setText("-1")
    assert w.editor.scene["lines"][0]["width"] == .015
    assert w.banner.isVisible()
    w.editor.remove.click()
    assert len(w.editor.scene["lines"]) == 1
    path = tmp_path / "saved.yaml"
    assert w.save(path=path)
    assert not w.editor.dirty
    assert w.load_scene(path)
    assert w.editor.scene == load_scene(path)
    w.map.measure.click()
    for point in ((1, 0), (2, 0)):
        QTest.mouseClick(w.map, Qt.MouseButton.LeftButton, pos=w.map.screen(point).toPoint())
    assert w.map.ruler_points[1][0] - w.map.ruler_points[0][0] == pytest.approx(1., abs=.02)


def test_generation_and_settings_do_not_drop_advanced_keys(window):
    w = window
    w.load_scene("broken")
    dialog = GeneratorDialog(w, w.editor.scene, seed=121)
    dialog.accept()
    total = sum(line["end"] - line["start"] for line in dialog.lines)
    assert total == pytest.approx(6.5)
    again = GeneratorDialog(w, w.editor.scene, seed=121)
    again.accept()
    assert again.lines == dialog.lines
    profile = load_experiment("stress")
    form = Settings(w, profile, 42)
    assert form.updated() == profile
    assert form.rectify.isChecked() and form.residual.value() == .25
    form.rectify.setChecked(False)
    assert not form.residual.isEnabled() and not form.updated()["video"]["rectify"]
    form.rectify.setChecked(True)
    form.residual.setValue(0)
    assert form.updated()["video"]["residual_px"] == 0
    form.bias[1].setValue(-.2)
    form.calibration.setText("refresh")
    result = form.updated()
    assert result["odin"]["bias"][1] == -.2
    assert result["calibration"] == "refresh"
    assert result["odin"]["outages"] == profile["odin"]["outages"]
    assert profile["odin"]["bias"][1] == .2
    gpu = Settings(w, profile, 42)
    gpu.gpu.setChecked(True)
    assert gpu.updated()["video"]["backend"] == "egl"
    assert gpu.updated()["video"]["rectify"] and gpu.updated()["video"]["residual_px"] == 0
    assert not gpu.residual.isEnabled()
    profile["calibration"] = load_camera("standard")
    form.populate(profile)
    assert form.updated() == profile


def test_tag_examples_and_log_import_are_separate_from_launch(window, tmp_path, monkeypatch):
    from visual_simulation.workbench import processes

    calls = []
    monkeypatch.setattr(processes, "RUNS", tmp_path)
    monkeypatch.setattr(processes.Child, "start", lambda self, program, args: calls.append(args))
    w = window
    for case, correction in zip(w.tag_plan["cases"], ("off", "single", "multi", "off"), strict=True):
        w.load_tag_example(case)
        assert w.editor.scene["waypoints"][-1]["x"] == 13.22
        assert w.editor.scene["waypoints"][-1]["tag_id"] == 2
        assert w.mode.currentText() == "本地 SITL" and w.options["correction"] == correction
        assert w.renderer.camera["rectified"] and w.camera["name"] == "refresh"
        assert not calls and w.pending is None
    w.load_tag_example(w.tag_plan["cases"][2])
    w.launch(flight=("local.BIN", 3))
    try:
        args, = calls
        assert args[:6] == ["-m", "visual_simulation", "from-log", "local.BIN", "--flight", "3"]
        assert "--mode" not in args
        options = load_experiment(args[args.index("--experiment") + 1])
        assert options["correction"] == "off" and not any(options["odin"]["bias"])
    finally:
        w._done(130)


def test_log_picker_lists_intervals_before_rendering_an_ev_segment(window, tmp_path, monkeypatch):
    from PySide6.QtWidgets import QFileDialog, QInputDialog

    from visual_simulation.workbench import processes

    calls = []
    monkeypatch.setattr(processes, "RUNS", tmp_path)
    monkeypatch.setattr(processes.Child, "start", lambda self, program, args: calls.append(args))
    monkeypatch.setattr(QFileDialog, "getOpenFileName", lambda *_: ("local.BIN", ""))
    monkeypatch.setattr(QInputDialog, "getItem", lambda parent, title, prompt, items, *_: (items[1], True))
    window.pick_log()
    listing, = calls
    assert listing[2:5] == ["from-log", "local.BIN", "--intervals"]
    catalog = [{"kind": "ARM", "number": 1, "label": "ARM 1"},
               {"kind": "EV", "number": 1, "label": "EV 1 · 缺少 ARM 起点"}]
    Path(listing[listing.index("--output") + 1]).write_text(json.dumps(catalog))
    window._done(0)
    try:
        assert len(calls) == 2 and calls[1][2:6] == ["from-log", "local.BIN", "--segment", "1"]
    finally:
        window._done(130)


def test_motion_compares_truth_at_each_source_time_and_marks_unsampled_gaps(window, tmp_path):
    w = window
    camera = load_camera("standard")
    writer = Recorder(tmp_path, load_scene(), camera, camera, load_experiment(), 42, "sample")
    for t in (0., .02, .1):
        writer.append("truth", t, pose=[t, 0., 1., 0., 0., 0.])
    writer.append("raw", .01, pose=[.01, 0., 1., 0., 0., 0.])
    writer.append("extnav", .01, pose=[.015, 0., 1., 0., 0., 0.])
    writer.append("raw", .06, pose=[.06, 0., 1., 0., 0., 0.])
    writer.close("complete")
    assert w.open_record(tmp_path)
    assert w.transport.t == 0 and w.frame_details is None
    w.transport.seek(.02)
    assert w.map.readouts["raw"].text().endswith("0.000 m")
    assert w.map.readouts["extnav"].text().endswith("0.005 m")
    w.transport.seek(.1)
    assert w.map.readouts["raw"].text().endswith("—")
    assert w.trace.records[0][1]["raw_xy"] == [(.01, 0.), (.06, None)]


def test_v5_event_only_execution_replays_without_a_live_controller(window, tmp_path):
    """Early V5 runs saved each submitted route on its event, before manifest.executions."""
    original = load_scene({"name": "history", "waypoints": [{"x": 0., "y": 0., "z": 1.}]})
    camera = load_camera("standard")
    cfg = load_experiment({"sample": {"hold_s": .5}, "video": {"fps": 10}})
    writer = Recorder(tmp_path, original, camera, camera, cfg, 42, "sitl")
    writer.update(driver="v5", station_id="history")
    run(writer)
    edited = [{"x": 1.25, "y": 0., "z": 1.}]
    writer.event("submitted", "V5", t=.2, ticket=7, points=edited)
    writer.close("complete")

    assert window.open_record(tmp_path)
    assert [route.time for route in window.routes] == [0., .2]
    assert not window.record.manifest.get("executions")
    window.transport.seek(.3)
    assert window.map.scene["waypoints"][0]["x"] == 1.25
    window.transport.seek(.1)
    assert window.map.scene["waypoints"][0]["x"] == 0.
    assert evaluate(window.record)["status"] == "complete"


def test_history_opens_at_first_picture_and_can_seek_before_it(window, tmp_path):
    path = sample_at(tmp_path / "delayed")
    timeline = path / "timeline.jsonl"
    # Keep early navigation and event rows but omit the frame scheduled at t=0.
    rows = [json.loads(line) for line in timeline.read_text().splitlines()]
    keep = [row for row in rows if row["stream"] != "frames" or row["t"] > 0]
    timeline.write_text("".join(json.dumps(row) + "\n" for row in keep))
    assert window.open_record(path)
    assert window.transport.t == pytest.approx(.1)
    assert window.frame_details["capture"]["frame"] == 2
    until(lambda: window.image.shown and window.image.shown[0] == window.image.target)
    window.transport.seek(0.)
    assert window.frame_details is None and window.map.rows["truth"]


def test_map_tracks_follow_view_and_record_changes_only(window, tmp_path):
    assert window.open_record(sample_at(tmp_path / "A"))
    view = window.map
    first = view._track_image()
    window.transport.seek(.2)
    assert view._track_image() is first
    view.set_centre(view.centre + [.2, 0])
    moved = view._track_image()
    assert moved != first
    view.show_layer["raw"].setChecked(False)
    hidden = view._track_image()
    assert hidden is not moved
    window.compare_to(sample_at(tmp_path / "B", speed=.5))
    assert view._track_image() is not hidden
    view.set_records(None)
    assert view.track_layer is None


def test_one_cursor_for_frames_events_chart_map_and_export(window, tmp_path):
    w = window
    assert w.open_record(sample_at(tmp_path / "A"))
    w.transport.step(1)
    assert w.transport.t == pytest.approx(.1)
    w.transport.seek(.3)
    assert w.map.rows["raw"] is None
    assert w.map.rows["extnav"] is None
    assert w.map.rows["ekf"] is None
    w.evidence.search.setText("revision=2")
    visible = [i for i in range(w.evidence.events.rowCount()) if not w.evidence.events.isRowHidden(i)]
    assert len(visible) == 1
    w.evidence.pick(visible[0], 0)
    assert w.transport.t == w.map.t == w.trace.t == w.evidence.t == .314
    assert "A7" in w.evidence.details.text()
    until(lambda: w.image.shown is not None and w.image.shown[0] == w.image.target)
    assert w.image.shown[0][1] == 4
    w.transport.step(-1)
    assert w.transport.t == .3
    w.transport.step(1, event=True)
    assert w.transport.t == .314

    QTest.mouseClick(w.trace, Qt.MouseButton.LeftButton, pos=w.trace.rect_data().center().toPoint())
    assert w.transport.t == pytest.approx(w.transport.duration/2, abs=.01)
    w.transport.seek(.2)
    QTest.mouseClick(w.map, Qt.MouseButton.LeftButton, pos=w.map.screen((.25, 0)).toPoint())
    assert w.transport.t == pytest.approx(.35, abs=.01)
    w.compare_to(sample_at(tmp_path / "B", speed=.5))
    w.alignment.setCurrentIndex(1)
    assert w.evidence.other_t == pytest.approx(.6, abs=.02)
    w.transport.seek(.95)  # Same X, on the return leg.
    assert w.evidence.other_t == pytest.approx(1.7, abs=.02)
    w.evidence.setCurrentWidget(w.evidence.metrics)
    assert w.evidence.stats == [evaluate(w.record), evaluate(w.other)]
    until(lambda: w.image.shown[0] == w.image.target)
    output = tmp_path / "export"
    w.export_to(output)
    assert json.loads((output/"A"/"metrics.json").read_text()) == w.evidence.stats[0]
    assert json.loads((output/"B"/"metrics.json").read_text()) == w.evidence.stats[1]
    assert (output/"workbench.png").stat().st_size > 0
    assert (output/"image.png").stat().st_size > 0
    assert (output/"aligned.csv").is_file()


@pytest.mark.parametrize("followed", [False, True])
def test_completed_record_loads_products_once(window, tmp_path, monkeypatch, followed):
    path = tmp_path / "finished"
    camera = load_camera("standard")
    writer = Recorder(path, load_scene(), camera, camera, load_experiment(), 42, "sample")
    writer.event("leg", "开始", t=.01)
    writer.close("success")
    loaded = []
    monkeypatch.setattr(window, "_load_products", loaded.append)
    window.pending = path
    if followed:
        window._tick()
        assert window.record is not None and not loaded
    window._done(0)
    assert window.record is not None and loaded == [window.record]


def test_freeze_does_not_stop_recording_and_refresh_catches_up(window, tmp_path):
    w = window
    camera = load_camera("standard")
    path = tmp_path / "live"
    rec = Recorder(path, load_scene(), camera, camera, load_experiment(), 42, "sample")
    rec.event("leg", "开始", t=.01)
    w.pending = path
    try:
        w._tick()
        assert w.transport.freeze.isChecked()
        w.transport.freeze.click()
        rec.event("leg", "后台推进", t=1.25)
        w._tick()
        assert w.transport.t == .01
        assert w.badge.text() == "冻结显示"
        w.transport.freeze.click()
        w._tick()
        assert w.transport.t == 1.25
        assert w.badge.text() == "实验实时"
        w.evidence.setCurrentWidget(w.evidence.metrics)
        assert w.evidence.stats is None
        w.transport.freeze.click()
    finally:
        rec.close("success")
        w._done(0)
    assert w.badge.text() == "记录回放"
    assert w.evidence.stats == [evaluate(w.record)]
    assert not w.volumes.isEnabled()


def test_archive_directory_is_optional_and_scoped_to_the_current_export(window, tmp_path, monkeypatch):
    from PySide6.QtWidgets import QFileDialog, QInputDialog, QMessageBox

    camera = load_camera("refresh")
    history = tmp_path / "history"
    Recorder(history, load_scene("mixed"), camera, camera, load_experiment("multi"), 97, "sitl").close("cancelled")
    assert window.open_record(history)
    (history / "original-archive.json").touch()
    calls = []
    buttons = QMessageBox.StandardButton
    answers = iter([buttons.Cancel, buttons.Yes, buttons.Yes, buttons.No])
    monkeypatch.setattr(QMessageBox, "question", lambda *_: next(answers))
    monkeypatch.setattr(QFileDialog, "getExistingDirectory", lambda *_: str(tmp_path))
    monkeypatch.setattr(window, "_start", lambda out, args, **kw: calls.append((kw["module"], args)))
    for module in ("ue.record", "ue.record", "inspection_review", "inspection_review"):
        window.derive(module)
    assert [name for name, _ in calls] == ["visual_simulation.ue.record", *["visual_simulation.inspection_review"] * 2]
    assert all(args[-2:] == ["--original-volumes", str(tmp_path)] for _, args in calls[:2])
    assert "--original-volumes" not in calls[-1][1] and "--verify-images" in calls[-1][1]
    answers = iter([buttons.Open, buttons.Open])
    path = str(tmp_path / "receiver.json")
    monkeypatch.setattr(QFileDialog, "getOpenFileName", lambda *_: (path, ""))
    prompts = iter([("", False), ("f" * 64, True)])
    monkeypatch.setattr(QInputDialog, "getText", lambda *_: next(prompts))
    window.derive("ue.record")
    window.derive("inspection_review", with_replay=True)
    assert len(calls) == 4 and "--with-replay" in calls[-1][1]
    assert calls[-1][1][-3:] == ["--original-report", path, "f" * 64]


def test_clone_sitl_settings_and_inspect_cli_without_starting_it(window, tmp_path, monkeypatch):
    from visual_simulation.workbench import processes

    calls = []
    monkeypatch.setattr("visual_simulation.workbench.window.resources", lambda _: [])
    monkeypatch.setattr(processes, "RUNS", tmp_path / "drafts")
    monkeypatch.setattr(processes.Child, "start", lambda self, program, args: calls.append((program, args)))
    scene, camera, profile = load_scene("mixed"), load_camera("refresh"), load_experiment("multi")
    history = tmp_path / "history"
    writer = Recorder(history, scene, camera, camera, profile, 97, "sitl")
    writer.close("cancelled")
    w = window
    assert w.open_record(history)
    assert not calls
    w.clone.trigger()
    assert w.editing and w.mode.currentText() == "本地 SITL"
    w.start.click()
    try:
        (program, args), = calls
        assert program == sys.executable
        assert args[:3] == ["-m", "visual_simulation", "run"]
        flags = dict(zip(args[3::2], args[4::2]))
        assert flags["--mode"] == "sitl" and flags["--seed"] == "97"
        assert load_scene(flags["--scene"]) == scene
        assert load_camera(flags["--camera"]) == camera
        assert load_experiment(flags["--experiment"]) == profile
        assert flags["--output"] == str(w.pending)
        assert w.pending.is_relative_to(tmp_path / "drafts")
        assert w.badge.text() == "准备实验" and not w.history.isEnabled()
    finally:
        w._done(130)


@pytest.fixture
def cli_output(tmp_path, monkeypatch):
    """The real child cannot inherit Python mocks. Prefer an independent test volume."""
    from visual_simulation.workbench import processes, window

    # The slow cancellation trajectory must pass preflight for the full 2.7 GiB run.
    shm = Path("/dev/shm")
    parent = shm if shm.is_mount() and shutil.disk_usage(shm).free >= 4 * 2**30 else tmp_path
    with TemporaryDirectory(dir=parent) as output:
        monkeypatch.setattr(processes, "RUNS", Path(output))
        monkeypatch.setattr(window, "RUNS", Path(output))
        yield


@pytest.mark.integration
def test_launch_and_cancel_only_the_offline_cli(window, cli_output):
    w = window
    w.mode.setCurrentText("定姿样例")
    w.pose.controls[1].setValue(.245)
    w.start.click()
    until(lambda: w.pending is None)
    assert w.record.manifest["status"] == "complete"
    assert w.record.manifest["experiment"]["sample"]["pose"][1] == .245
    completed = w.record.path
    w.back.click()
    w.mode.setCurrentText("几何样例")
    w.options["sample"]["speed_m_s"] = .05
    w.start.click()
    try:
        until(lambda: w.record is not None)
        assert w.experiment.running
        assert w.record.path != completed
    finally:
        w.stop.click()
        until(lambda: w.pending is None)
    assert w.record.manifest["status"] == "cancelled"
    assert w.experiment.exitCode() == 130
    assert not w.experiment.running
