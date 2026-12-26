"""Offscreen Qt layout edits, observer state and the V5 route submission boundary."""

from __future__ import annotations

import json
import socket
import time
from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace

import pytest
import yaml
from PySide6.QtCore import QSignalBlocker
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QLabel,
    QPushButton,
    QWidget,
)

from ground_station_core.config import LINE_FOLLOW_PROTOCOL
from ground_station_core.models import CommandResult, FlightMode, VehicleSnapshot
from tests.support.qt import _close_window, _operational_snapshot
from tests.visual_simulation.test_ue_bridge import read_packet
from tests.visual_simulation.test_workbench import until
from visual_simulation.camera import load_camera
from visual_simulation.camera_rig import CameraRig
from visual_simulation.experiment import load_experiment
from visual_simulation.factory.evaluate import demonstration
from visual_simulation.layout import load_layout
from visual_simulation.recording import Recorder
from visual_simulation.scene import load_scene
from visual_simulation.session import Session, decode_snapshot
from visual_simulation.sitl import station_link
from visual_simulation.station import StationWindow, _read_preview, choose_session
from visual_simulation.workbench.editor import LayoutDialog
from visual_simulation.workbench.unreal import observer_data
from visual_simulation.workbench.window import LAYOUTS, WorkbenchWindow


@pytest.fixture
def bench(monkeypatch):
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.setenv("VISUAL_SIM_UE_PORT", "0")
    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow(LAYOUTS / "two.json")
    window.resize(1450, 900)
    window.show()
    app.processEvents()
    yield window
    window.editor.saved = window.editor.scene
    window.close()
    app.processEvents()


def test_edit_round_trip_and_rejected_layout_preserves_previous_revision(bench, tmp_path, monkeypatch):
    assert bench.load_scene(LAYOUTS / "three.json")
    editor = bench.editor
    start = editor.scene
    editor.select("racks", 1)
    assert len(list(bench.map._handles())) == len(editor.layout_data["racks"])
    editor.table.item(1, list(editor.fields).index("pitch_m")).setText("0.495")
    assert editor.layout_data["revision"] == start["world"]["layout"]["revision"] + 1
    assert "R02" in editor.hint.text()
    good = editor.scene
    editor.table.item(1, list(editor.fields).index("y")).setText(str(editor.layout_data["racks"][0]["y"]))
    assert editor.scene is good and bench.banner.isVisible()
    editor.select("lines", 0)
    old = editor.scene["lines"][0]["start"]
    editor.move_object("lines", 0, 0, (old[0]+.05, old[1]))
    assert editor.scene["lines"][0]["start"] != old
    editor.select("tags", 0)
    tag = editor.scene["tags"][0]
    editor.move_object("tags", 0, 0, (tag["x"]+.01, tag["y"]))
    assert editor.scene["tags"][0]["x"] == pytest.approx(tag["x"]+.01)
    editor.select("configured_tags", 0)
    editor.restore_default()
    assert "configured_tags" not in editor.layout_data
    editor.table.item(0, list(editor.fields).index("x")).setText("1.005")
    assert editor.layout_data["configured_tags"][0]["x"] == pytest.approx(1.005)
    editor.select("targets", 0)
    center = editor.scene["world"]["targets"][0]["center"]
    editor.move_object("targets", 0, 0, [center[0]+.001, center[1]])
    assert editor.layout_data["targets"][0]["center"][0] == pytest.approx(center[0]+.001)
    edited = editor.scene
    editor.history(True)
    assert editor.scene != edited
    editor.history(False)
    assert editor.scene == edited
    for layer in ("lines", "tags", "background"):
        bench.map.show_layer[layer].setChecked(False)
        assert bench.map.ground is not None
        assert editor.scene == edited
    assert bench.save(path=tmp_path / "edited.json")
    assert load_scene(tmp_path / "edited.json")["layout_hash"] == edited["layout_hash"]
    assert load_layout(tmp_path / "edited.json") == editor.layout_data
    assert not bench.load_scene(LAYOUTS / "wrong-version.json") and editor.scene == edited
    draft = deepcopy(editor.layout_data)
    draft["tags"][1]["id"] = draft["tags"][0]["id"]
    dialog = LayoutDialog(bench, editor.layout_data)
    dialog.editor.setPlainText(yaml.safe_dump(draft))
    dialog.check()
    assert dialog.error.text()
    invalid = tmp_path / "draft.json"
    monkeypatch.setattr("visual_simulation.workbench.editor.QFileDialog.getSaveFileName",
                        lambda *_args: (str(invalid), ""))
    dialog.save_draft()
    assert load_layout(invalid, draft=True)["draft"]
    assert not bench.load_scene(invalid) and editor.scene == edited
    dialog.close()


def test_print_wear_is_not_a_calibration_edit(bench):
    assert bench.load_scene("standard")
    editor = bench.editor
    previous = editor.scene
    modified = deepcopy(previous)
    modified["tags"][0]["defects"] = [{"kind": "wear", "strength": .5, "rect": [0., 0., .4, .2], "seed": 13}]
    assert editor.commit(modified)
    assert editor.scene.get("configured_tags") == previous.get("configured_tags")
    editor.select("configured_tags", 0)
    assert "defects" not in editor._items(editor.scene)[0]


def test_v5_selector_preserves_valid_map_after_bad_import_and_resolves_the_selected_rig(tmp_path, monkeypatch):
    """Stop before the owner handover. No worker, upstream or network may be opened."""
    app = QApplication.instance() or QApplication([])
    owner = QWidget()
    owner._environment = None
    owner._ros = SimpleNamespace(snapshot=VehicleSnapshot, ready=False)
    owner._environment_active = owner._workflow_busy = owner._communication_busy = owner._shutting_down = False
    owner._pending_commands = owner._upstream_sequence = None
    owner.auto_connect_checkbox = QCheckBox()
    bad = tmp_path / "future.json"
    bad.write_text(json.dumps(dict(load_layout(LAYOUTS / "three.json"), schema_version=999)))
    choices = iter((LAYOUTS / "three.json", bad))
    monkeypatch.setattr("visual_simulation.station.QFileDialog.getOpenFileName", lambda *_a: (str(next(choices)), ""))
    selected = []

    def inspect_dialog(dialog):
        imported = next(b for b in dialog.findChildren(QPushButton) if b.text().startswith("导入布局"))
        scenes = next(c for c in dialog.findChildren(QComboBox) if c.findText("建德 · 五廊") >= 0)
        rig = next(c for c in dialog.findChildren(QComboBox) if c.findData("04") >= 0)
        egl = next(b for b in dialog.findChildren(QCheckBox) if b.text().startswith("EGL"))
        assert not rig.isEnabled()
        imported.click()
        current = scenes.currentData()
        assert current == str((LAYOUTS / "three.json").resolve()) and egl.isEnabled()
        egl.click()
        assert rig.isEnabled()
        rig.setCurrentIndex(rig.findData("01"))
        imported.click()
        assert current == scenes.currentData()
        assert any("保留当前场景" in label.text() for label in dialog.findChildren(QLabel))
        return QDialog.DialogCode.Accepted

    class EndOfSelection(Exception):
        pass

    def inspect_session(_, scene, options):
        selected.append(Session(tmp_path, scene, options))
        raise EndOfSelection

    monkeypatch.setattr("visual_simulation.station.Session", inspect_session)
    monkeypatch.setattr(QDialog, "exec", inspect_dialog)
    try:
        with pytest.raises(EndOfSelection):
            choose_session(owner)
        assert selected[0].options["camera_rig"]["aircraft_id"] == "01"
        assert selected[0].options["video"]["backend"] == "egl" and not selected[0].options["inspection"]
        assert selected[0].scene["layout_hash"] == load_scene(LAYOUTS / "three.json")["layout_hash"]
    finally:
        owner.close()
        app.processEvents()


def test_observer_rejects_stale_physical_binding(tmp_path):
    site = tmp_path / "fuyang"
    detail = site / "detail"
    detail.mkdir(parents=True)
    (detail / "scene.json").write_text(json.dumps({"farm": "fuyang", "layout_hash": "old"}))
    (site / "scene.json").write_text(json.dumps({"farm": "fuyang", "layout_hash": "new"}))
    assert observer_data(tmp_path, "fuyang", "new") is False
    assert observer_data(tmp_path, "fuyang", "old") is True
    for name, digest in (("jiande", "new"), ("fuyang", "absent"), ("fuyang", None)):
        with pytest.raises(ValueError, match="布局"):
            observer_data(tmp_path, name, digest)


def test_local_observer_selects_matching_light_mode_and_reports_failed_close(bench, tmp_path, monkeypatch):
    """A detailed layer retains its own live profile. Only native halls use the 04 grid."""
    link = bench.world.unreal
    scene = bench.world.scene
    folder = tmp_path / scene["world"]["crop"]["site"]
    detail = folder / "detail"
    detail.mkdir(parents=True)
    launches, warnings = [], []
    metadata = json.dumps({"layout_hash": scene["layout_hash"]})
    monkeypatch.setenv("VISUAL_SIM_UE", str(tmp_path / "viewer"))
    monkeypatch.setenv("VISUAL_SIM_UE_DATA", str(tmp_path))
    monkeypatch.setattr(link.process, "start", lambda binary, args: launches.append(args))
    monkeypatch.setattr("visual_simulation.workbench.unreal.checked_asset", lambda *args: tmp_path)
    link.panel.warning.connect(warnings.append)
    for layer in (folder, detail):
        (layer / "scene.json").write_text(metadata)
        link.button.setChecked(True)
        link.stop()
    assert launches[0][-2:] == ["-Mega", "-LightDownsample=1"]
    assert launches[1][-2:] == ["-Detail", "-FarmProfile=Live"]
    assert "-Mega" not in launches[1]
    link._finished(143)
    assert "143" in warnings[-1] and link.button.isEnabled()


def test_incomplete_inspection_assembly_cannot_reach_the_process_launcher(bench, monkeypatch):
    """Exercise the same geometry, coverage and assembly checks as the private worker."""
    config = load_experiment("inspection04", camera_rig="03")
    bench.options = config
    bench.mode.setCurrentIndex(1)
    monkeypatch.setattr("visual_simulation.workbench.window.prepare_run",
                        lambda *_a, **_k: pytest.fail("invalid flight escaped layout validation"))
    monkeypatch.setattr(bench.experiment, "launch", lambda *_a: pytest.fail("worker started"))
    bench.launch()
    assert bench.pending is None and bench.editing and "双侧巡检" in bench.message.text()


@pytest.mark.integration
@pytest.mark.parametrize("farm", ["fuyang", "jiande"])
def test_factory_observer_reconnect_seek_and_gimbal(bench, tmp_path, farm):
    """No UE process or hardware. Compare complete packets before and after a rewind."""
    scene = load_scene(LAYOUTS / (farm + ".json"))
    lens = load_camera("refresh")
    config = load_experiment(camera_rig="04", backend="egl")
    bench.options = config
    assert bench.load_scene(scene)
    link = bench.world.unreal
    link.button.click()

    def receive(stream):
        for _ in range(3):
            QApplication.processEvents()
        return read_packet(stream)

    with socket.create_connection(("127.0.0.1", link.serverPort()), timeout=5) as sock, sock.makefile("rb") as f:
        idle = receive(f)
        assert idle[0]["source"] == "edit" and idle[0]["paused"]
        bench.world.demo.click()
        bench.world.timer.stop()
        assert receive(f)[0]["source"] == "demo"
        bench.world.started = time.perf_counter() - 4.3
        bench.world._step()
        animated = receive(f)[0]
        assert not animated["paused"] and animated["source"] == "demo"
        camera = CameraRig(config["camera_rig"])
        for row in bench.world.samples[:animated["frame"]+1]:
            camera.poses(row["pose"], row["t"])
        assert animated["gimbals"] == camera.gimbals
        bench.world.demo.click()
        assert receive(f) == idle
        link.button.click()
        assert not link.isListening()
    writer = Recorder(tmp_path / "record", scene, lens, lens, config, 42, "sample")
    for i in range(100):
        sample = demonstration(scene["world"], i/60)
        writer.append("drive", **sample, source_s=10+sample["t"])
        writer.append("truth", t=sample["t"], pose=sample["pose"], velocity=[0, 0, 0])
        if i % 2 == 0:
            writer.append("rig", t=sample["t"], frame=i, gimbals={"left": [0., i/1000, 0.]})
    writer.close("complete")
    assert bench.open_record(writer.path)
    bench.transport.seek(1.25)
    link.button.click()
    port = link.serverPort()

    with socket.create_connection(("127.0.0.1", port), timeout=5) as sock, sock.makefile("rb") as f:
        sample = receive(f)
        header = sample[0]
        assert header["layout_hash"] == scene["layout_hash"]
        assert header["scene"] == farm and header["source"] == "replay"
        assert header["frame"] == 75 and header["plant_source_s"] == pytest.approx(11.25)
        assert header["gimbals"] == {"left": [0., .074, 0.]}
        assert header["rig_hash"] == config["camera_rig"]["rig_hash"]
        assert header["camera_ids"] == ["down", "gimbal_left", "gimbal_right"]
        assert header["paused"] and not header["playback_speed"]
        bench.transport.seek(0.)
        assert receive(f)[1] == b""
        bench.transport.seek(1.25)
        assert receive(f) == sample
    until(lambda: link.peer is None)
    assert link.isListening() and "重连" in link.button.text()
    with socket.create_connection(("127.0.0.1", port), timeout=5) as sock, sock.makefile("rb") as f:
        assert receive(f) == sample
        # Advance explicitly. Avoid timing-dependent samples while pumping the Qt event loop.
        with QSignalBlocker(bench.transport.timer):
            bench.transport.speed.setCurrentText("2×")
            bench.transport.toggle()
            running = receive(f)[0]
            assert running["playback_speed"] == 2 and not running["paused"]
            bench.transport.pause()
            assert receive(f) == sample
        assert bench.load_scene(LAYOUTS / "two.json")
        assert not link.isListening() and not bench.transport.t and not bench.transport.scrub.value()
        assert link.motion is None and not link.live_rig
        assert not f.read(1)


def test_v5_uses_local_waypoint_transport_and_renders_locked_progress(tmp_path):
    """Use the real V5 buttons and a private socket pair. No simulated flight process starts."""
    app = QApplication.instance() or QApplication([])
    visual = Session(tmp_path, LAYOUTS / "two.json")
    station = StationWindow(visual, watch=False)
    station._timer.stop()
    station.show()
    local, stub = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with local, stub:
        try:
            stub.settimeout(1)
            visual.id, visual.path, visual.ready, visual.channel = "qt-test", tmp_path, True, local
            visual.revision, visual.draft = 0, None
            visual._snapshot = replace(_operational_snapshot(armed=False), line_follow_protocol=LINE_FOLLOW_PROTOCOL)
            station._connection_mode, station._environment_active = "simulation", True
            station._refresh()
            panel = station.waypoints
            panel.strategy_combo.setCurrentIndex(3)
            panel.table.selectRow(1)
            station._refresh()
            station._observe()
            app.processEvents()
            draft, _ = _read_preview(tmp_path, visual.id, 0)
            assert not visual.number and draft["selected"] == 1 and draft["profile"] == [3, 2, 1]
            assert len(draft["points"]) == len(visual.scene["waypoints"])
            assert panel.strategy_combo.isEnabled()
            visual._snapshot = replace(
                _operational_snapshot(armed=True), line_follow_protocol=LINE_FOLLOW_PROTOCOL,
                flight_strategy=station_link.Strategy.LINE_FOLLOW, waypoint_configuration_locked=True,
                locked_reference_generator=station_link.Generator.TRAPEZOIDAL_PROFILE,
                locked_tracking_controller=station_link.Tracker.TRAJECTORY_PD_DOB,
            )
            station._refresh()
            assert not any(c.isEnabled() for c in (panel.strategy_combo, panel.reference_combo, panel.tracking_combo))
            assert panel.send_button.isEnabled()
            panel.send_button.click()
            command = json.loads(stub.recv(131072))
            assert command["op"] == "waypoints" and command["profile"] == [3, 2, 1]
            count = len(panel.waypoints)
            assert command["session"] == visual.id and len(command["points"]) == count
            ticket = command["number"]
            # The real worker runs set_rates before any V5 requests. Its sequence is different.
            authority = replace(visual._snapshot, active_mode=FlightMode.WAYPOINT,
                                active_command_sequence=ticket+1, waypoint_index=4, waypoint_count=count)
            assert station_link._display_snapshot(authority, {})["active_command_sequence"] == 0
            packet = station_link._display_snapshot(authority, {ticket+1: ticket})
            visual._snapshot = decode_snapshot(json.loads(json.dumps(packet)))
            station._refresh()
            assert authority.active_command_sequence == ticket+1
            assert panel.matches_task(visual.snapshot()) and panel.table.row_status(3) == "前往中"
            visual._results.append(CommandResult(1, ticket, "waypoints", True, "界面模拟回执", True, count, count))
            visual._snapshot = replace(visual._snapshot, active_mode=FlightMode.HOVER, waypoint_index=count)
            station._refresh()
            assert panel.completed_count == count and "界面模拟回执" in station.activity_banner.message_label.text()
        finally:
            visual.ready = False
            _close_window(station)


def test_v5_draft_cannot_move_prints_or_flip_opposite_rack_markers(bench, tmp_path):
    from visual_simulation.render3d import _bounds, _plate_backing, _textures

    original = bench.editor.scene
    draft = dict(original, waypoints=[{"x": 0., "y": 0., "z": 1.}])
    draft.pop("segments", None)
    with pytest.raises(ValueError):
        load_scene(draft)
    textures = list(_textures(draft, *_bounds(draft), tmp_path))
    plates = [texture for texture in textures if texture["plate"]]
    targets = original["world"]["targets"]
    assert len(plates) == len(targets)
    assert {t["normal_y"] for t in targets} == {-1, 1}
    for plate, target in zip(plates, targets):
        sign, depth = target["normal_y"], target["size"][1]
        y = target["center"][1] + sign * depth / 2
        backing = _plate_backing(target)
        mid = -backing["at"].z() / 100
        half = backing["scale"].z() / 2
        assert mid - sign * half == pytest.approx(y - sign * depth)
        assert sign * (y - mid) > half > 0.
        assert plate["at"].z() == pytest.approx(-100*y)
        assert plate["rotation"].isIdentity() == (target["normal_y"] == -1)
    assert len(bench.editor.scene["waypoints"]) > 1
