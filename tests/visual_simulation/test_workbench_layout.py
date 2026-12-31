"""Offscreen Qt layout edits, observer state and the ground_station route submission boundary."""

from __future__ import annotations

import json
import socket
import sys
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
from ground_station_core.models import FlightMode, VehicleSnapshot
from tests.support.qt import _close_window, _operational_snapshot
from tests.visual_simulation.test_ue_bridge import receive_packet
from tests.visual_simulation.test_workbench import until
from visual_simulation.camera import load_camera
from visual_simulation.camera_rig import CameraRig, editable_rig, save_rig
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


def test_four_modes_share_frozen_inputs_and_only_launch_on_demand(bench, tmp_path, monkeypatch):
    from visual_simulation import preflight
    from visual_simulation.workbench import processes, window

    launches, dialogs = [], []
    monkeypatch.setattr(processes, "RUNS", tmp_path)
    monkeypatch.setattr(window, "RUNS", tmp_path)
    monkeypatch.setattr(window, "details", lambda _, title, text: dialogs.append(text))
    monkeypatch.setattr(bench.experiment, "start", lambda exe, args: launches.append((exe, args)))
    source = LAYOUTS / "pair-closed.json"
    assert bench.load_scene(source)
    modes = bench.platform_mode
    assert {modes.itemText(i) for i in range(modes.count())} == {"快速仿真", "高保真仿真", "后台实验", "场景探索"}
    assert modes.currentText() == "快速仿真" and bench.mode.currentText() == "本地 SITL"
    for name, backend in (("快速仿真", "egl"), ("高保真仿真", "ue")):
        modes.setCurrentText(name)
        baseline = preflight.prepare("sitl", source, "refresh", load_experiment("inspection04", backend=backend), 42)
        assert bench._input() == baseline
        bench.preflight.click()
        assert dialogs[-1] == preflight.describe(baseline, output=tmp_path)
        assert ("科研照明 · MegaLights 2" in dialogs[-1]) == (backend == "ue")
    assert not launches and not list(tmp_path.iterdir())
    bench.start.click()
    assert "VISUAL_SIM_UE" in bench.message.text() and not launches
    monkeypatch.setattr(window, "resources", lambda spec: [])
    bench.start.click()
    assert not modes.isEnabled() and bench.pending
    _, args = launches.pop()
    assert args[:3] == ["-m", "visual_simulation", "run"]
    flags = dict(zip(args[3::2], args[4::2], strict=True))
    assert preflight.prepare(flags["--mode"], flags["--scene"], flags["--camera"],
                             flags["--experiment"], int(flags["--seed"])) == baseline
    bench._done(130)

    monkeypatch.setenv("DISPLAY", ":99")
    modes.setCurrentText("后台实验")
    bench.resume = tmp_path
    bench.preflight.click()
    _, preview = launches.pop()
    assert "--preflight" in preview
    bench.evidence.log.setPlainText("站点 A 缺少布局\n站点 B 缺少镜头")
    bench._done(1)
    assert dialogs[-1] == "站点 A 缺少布局\n站点 B 缺少镜头"
    bench.start.click()
    assert not bench.experiment.processEnvironment().contains("DISPLAY")
    _, args = launches.pop()
    assert args[:3] == ["-m", "visual_simulation", "batch"] and args[-1] == "--resume"
    bench._done(130)
    monkeypatch.setenv("VISUAL_SIM_UE_EXPLORE", sys.executable)
    modes.setCurrentText("场景探索")
    assert not launches
    bench.start.click()
    _, args = launches.pop()
    assert "-Explore" in args and not any(arg.startswith(("-Sensor", "-Observe", "-Port")) for arg in args)
    assert bench.experiment.processEnvironment().contains("DISPLAY")
    layout = next(arg.split("=", 1)[1] for arg in args if arg.startswith("-LayoutFile="))
    assert load_layout(layout) == load_layout(source)
    bench._done(0)
    assert bench.editing and not launches


@pytest.mark.parametrize("mesh_version", (1, 2))
def test_run_snapshot_retains_legacy_mesh(tmp_path, mesh_version):
    from visual_simulation.layout import layout_scene
    from visual_simulation.workbench.processes import prepare_run

    scene = layout_scene(LAYOUTS / "pair-closed.json", mesh_version=mesh_version)
    options = load_experiment("inspection04")
    _, args = prepare_run(scene, load_camera("refresh"), "sitl", options, 42, parent=tmp_path)
    assert load_scene(args[args.index("--scene") + 1], rig=options["camera_rig"]) == scene


def test_unchanged_settings_and_tag_example_keep_scene_defaults(bench, monkeypatch):
    """Confirming a dialog must not pin the multi-camera rig in a sample or a tag example."""
    from visual_simulation.workbench.settings import Settings

    monkeypatch.setattr(Settings, "exec", lambda dialog: dialog.accept() or dialog.result())
    bench.configure()
    for label in ("几何样例", "定姿样例"):
        bench.mode.setCurrentText(label)
        assert bench._input()["mode"] == "sample"
        assert not bench.options["camera_rig"]
    bench.mode.setCurrentText("本地 SITL")
    assert bench._input()["experiment"]["inspection"]
    bench.load_tag_example(bench.tag_plan["cases"][1])
    assert bench.options["correction"] == "single"
    assert bench.load_scene(LAYOUTS / "pair-closed.json")
    assert bench._input()["experiment"] == load_experiment("inspection04")


def test_imported_04_keeps_its_exposure_until_the_preset_is_selected(bench, tmp_path, monkeypatch):
    from visual_simulation.workbench.settings import Settings

    def apply(change):
        def accept(dialog):
            change(dialog)
            dialog.accept()
            return dialog.result()

        monkeypatch.setattr(Settings, "exec", accept)
        bench.configure()

    path = tmp_path / "rig.json"
    frozen = save_rig("04", path)
    monkeypatch.setattr("visual_simulation.workbench.settings.QFileDialog.getOpenFileName", lambda *_: (str(path), ""))
    assert bench.options["camera_rig"] == frozen
    apply(Settings.open_rig)
    bench.platform_mode.setCurrentText("高保真仿真")
    assert bench.options["video"]["backend"] == "ue" and bench.options["camera_rig"] == frozen
    bench.platform_mode.setCurrentText("快速仿真")
    apply(lambda form: form.ue.click())
    assert bench.options["video"]["backend"] == "ue" and bench.options["camera_rig"] == frozen
    apply(lambda form: form.rig.setCurrentText("04"))
    assert bench.options == load_experiment("inspection04-ue")
    bench.platform_mode.setCurrentText("快速仿真")
    assert bench.options == load_experiment("inspection04")


def test_cloned_04_is_fixed_only_for_the_cloned_experiment(bench):
    assert bench.load_scene(LAYOUTS / "pair-closed.json")
    bench.record = SimpleNamespace(manifest=bench._input(), streams={})
    bench.clone_record()
    bench.platform_mode.setCurrentText("高保真仿真")
    assert bench.options["camera_rig"] == load_experiment("inspection04")["camera_rig"]
    bench.load_tag_example(bench.tag_plan["cases"][1])
    assert bench.load_scene(LAYOUTS / "pair-closed.json")
    assert not bench.rig_pinned
    bench.platform_mode.setCurrentText("高保真仿真")
    assert bench.options == load_experiment("inspection04-ue")


def test_changed_mount_replans_the_map_and_rows_without_editing_the_layout(bench, monkeypatch):
    assert bench.load_scene(LAYOUTS / "pair-closed.json")
    editor = bench.editor
    before = editor.scene
    index = next(i for i, p in enumerate(before["waypoints"]) if p["kind"] == "calibration")
    editor.select("waypoints", index)
    assert editor.commit(dict(editor.layout_data, revision=editor.layout_data["revision"] + 1))
    moved = editable_rig("04")
    next(c for c in moved["instances"] if c["role"] == "navigation")["T_mount_camera"][0][3] += .003
    options = load_experiment("inspection04", camera_rig=moved)
    dialog = SimpleNamespace(exec=lambda: True, options=options, rig_pinned=True,
                             seed=SimpleNamespace(value=lambda: 42))
    monkeypatch.setattr("visual_simulation.workbench.window.Settings", lambda *args, **kwargs: dialog)
    bench.configure()
    planned = bench._input()["scene"]
    assert editor.dirty and "waypoints" not in editor.layout_data["route"]
    assert bench.map.scene["waypoints"] == planned["waypoints"] != before["waypoints"]
    assert float(editor.table.item(index, list(editor.fields).index("x")).text()) == planned["waypoints"][index]["x"]
    editor.history(True)
    assert not editor.dirty and editor.scene["waypoints"] == planned["waypoints"]
    editor.history(False)
    assert editor.dirty and editor.scene == planned
    editor.saved = None  # An imported layout draft has no saved scene yet.
    assert editor.dirty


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


def test_layout_dialog_preserves_physical_revision_for_presentation_changes(bench):
    original = bench.editor.scene
    layout = bench.editor.layout_data
    dialog = LayoutDialog(bench, layout)
    proposed = dict(layout, presentation={"bees": True, "petals": False})
    displayed = dialog.validate(proposed)
    assert displayed["world"]["layout"] == proposed
    assert displayed["layout_digests"] == original["layout_digests"]
    assert displayed["inspection_plan"] == original["inspection_plan"]
    assert "更新观察窗展示" in dialog.report.text()
    proposed = deepcopy(proposed)
    proposed["lines"][0]["defects"] = [{"kind": "wear", "strength": .3, "seed": 1}]
    worn = dialog.validate(proposed)
    assert worn["world"]["layout"]["revision"] == layout["revision"] + 1
    assert worn["layout_digests"]["route_hash"] == original["layout_digests"]["route_hash"]
    assert "重新评分" in dialog.report.text()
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


def test_ground_station_selector_preserves_valid_map_after_bad_import_and_resolves_the_selected_rig(tmp_path, monkeypatch):
    """Stop before the owner handover. No worker, upstream or network may be opened."""
    from PySide6.QtWidgets import QPlainTextEdit

    app = QApplication.instance() or QApplication([])
    owner = QWidget()
    owner._environment = None
    owner._ros = SimpleNamespace(snapshot=VehicleSnapshot, ready=False)
    owner._environment_active = owner._workflow_busy = owner._communication_busy = owner._shutting_down = False
    owner._pending_commands = owner._upstream_sequence = None
    owner.auto_connect_checkbox = QCheckBox()
    source, bad = tmp_path / "private.json", tmp_path / "future.json"
    custom = dict(load_layout(LAYOUTS / "three.json"), revision=45, layout_id="station-edit")
    source.write_text(json.dumps(custom))
    bad.write_text(json.dumps(dict(custom, schema_version=999)))
    assembly = tmp_path / "camera_rig.json"
    moved = editable_rig("04")
    next(m for m in moved["mounts"] if m["mount_id"] == "gimbal2")["T_parent_mount"][0][3] += .003
    next(c for c in moved["instances"] if c["role"] == "navigation")["output_mode"] = "raw"
    frozen = save_rig(moved, assembly)
    choices = iter((source, source, bad, assembly, bad))
    monkeypatch.setattr("visual_simulation.station.QFileDialog.getOpenFileName", lambda *_a: (str(next(choices)), ""))
    selected = []

    def check_resources(spec, *, manual):
        assert manual
        selected.append(spec)
        return ["VISUAL_SIM_UE"] if spec["experiment"]["video"]["backend"] == "ue" else []

    def inspect_dialog(dialog):
        imported = next(b for b in dialog.findChildren(QPushButton) if b.text().startswith("导入布局"))
        import_rig = next(b for b in dialog.findChildren(QPushButton) if b.text().startswith("导入装配"))
        confirm = next(b for b in dialog.findChildren(QPushButton) if b.text() == "预检")
        review = dialog.findChild(QPlainTextEdit)
        scenes = next(c for c in dialog.findChildren(QComboBox) if c.findData(str(LAYOUTS / "jiande-04.json")) >= 0)
        current = scenes.findData(str(LAYOUTS / "jiande-04.json"))
        prior = scenes.findData(str(LAYOUTS / "jiande.json"))
        assert current < prior and "r2" in scenes.itemText(current) and "r1" in scenes.itemText(prior)
        rig = next(c for c in dialog.findChildren(QComboBox) if c.findData("04") >= 0)
        backend = next(c for c in dialog.findChildren(QComboBox) if c.findData("egl") >= 0)
        observer = next(b for b in dialog.findChildren(QCheckBox) if "只读工作台" in b.text())
        assert not rig.isEnabled() and not import_rig.isEnabled()
        imported.click()
        assert scenes.currentData() == str(source) and backend.currentData() == "egl"
        assert rig.isEnabled() and rig.currentData() == "04"
        confirm.click()
        assert "station-edit r45" in review.toPlainText() and "8333.333" in review.toPlainText()
        count = scenes.count()
        source.write_text(json.dumps(dict(custom, revision=46)))
        imported.click()
        assert "r46" in scenes.currentText() and scenes.count() == count
        assert confirm.text() == "预检"
        confirm.click()
        assert "station-edit r46" in review.toPlainText()
        observer.click()
        assert "启动" in confirm.text() and not dialog.result()
        backend.setCurrentIndex(backend.findData("ue"))
        assert confirm.text() == "预检" and review.isHidden()
        confirm.click()
        assert "2564.884" in review.toPlainText() and "VISUAL_SIM_UE" in review.toPlainText()
        assert confirm.text() == "预检" and not dialog.result()
        backend.setCurrentIndex(backend.findData("egl"))
        rig.setCurrentIndex(rig.findData("01"))
        imported.click()
        assert str(source) == scenes.currentData()
        assert any("保留当前场景" in label.text() for label in dialog.findChildren(QLabel))
        confirm.click()
        assert "启动" in confirm.text() and not dialog.result()
        import_rig.click()
        assert confirm.text() == "预检" and rig.currentData() == frozen
        assembly.unlink()
        import_rig.click()
        assert rig.currentData() == frozen
        assert any("保留当前装配" in label.text() for label in dialog.findChildren(QLabel))
        backend.setCurrentIndex(backend.findData("ue"))
        confirm.click()
        assert "8333.333" in review.toPlainText() and "对照差异" in review.toPlainText()
        return QDialog.DialogCode.Rejected

    monkeypatch.setattr("visual_simulation.station.resources", check_resources)
    monkeypatch.setattr(QDialog, "exec", inspect_dialog)
    try:
        choose_session(owner)
        assert selected[3]["experiment"]["camera_rig"]["aircraft_id"] == "01"
        assert selected[-1]["experiment"]["camera_rig"] == frozen
        assert not selected[-1]["experiment"]["video"]["rectify"]
        assert [s["experiment"]["video"]["backend"] for s in selected] == ["egl", "egl", "ue", "egl", "ue"]
        assert not any(s["experiment"]["inspection"] for s in selected)
        assert selected[0]["scene"]["layout_hash"] != selected[1]["scene"]["layout_hash"]
        assert {s["scene"]["layout_hash"] for s in selected[1:]} == {load_scene(source)["layout_hash"]}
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
    from visual_simulation.recording import sha256
    from visual_simulation.ue.bridge import world_geometry

    link = bench.world.unreal
    link.target.setCurrentIndex(link.target.findData("local"))
    scene = bench.world.scene
    folder = tmp_path / scene["world"]["crop"]["site"]
    detail = folder / "detail"
    detail.mkdir(parents=True)
    launches, warnings = [], []
    layout = scene["world"]["layout"]
    metadata = dict(world_geometry(scene["world"]), layout_id=layout["layout_id"],
                    revision=layout["revision"], **scene["layout_digests"])
    monkeypatch.setenv("VISUAL_SIM_UE", str(tmp_path / "viewer"))
    monkeypatch.setenv("VISUAL_SIM_UE_DATA", str(tmp_path))
    monkeypatch.setattr(link.process, "start", lambda binary, args: launches.append(args))
    monkeypatch.setattr("visual_simulation.workbench.unreal.checked_asset", lambda *args: tmp_path)
    link.panel.warning.connect(warnings.append)
    for layer in (folder, detail):
        for name, key in (("geometry.bin", "geometry_sha256"), ("organs.bin", "organ_hash")):
            (layer / name).write_bytes(b"native")
            metadata[key] = sha256(layer / name)
        (layer / "scene.json").write_text(json.dumps(metadata))
        link.button.setChecked(True)
        link.stop()
    assert launches[0][-2:] == ["-Mega", "-LightDownsample=1"]
    assert launches[1][-2:] == ["-Detail", "-FarmProfile=Live"]
    assert "-Mega" not in launches[1]
    (detail / "scene.json").write_text(json.dumps(dict(metadata, mesh_version=metadata["mesh_version"] + 1)))
    link.button.click()
    assert not link.isListening() and len(launches) == 2 and "mesh_version" in warnings[-1]
    (detail / "scene.json").write_text(json.dumps(metadata))
    (detail / "organs.bin").write_bytes(b"stale")
    link.button.click()
    assert not link.isListening() and len(launches) == 2 and "organs.bin" in warnings[-1]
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

    with socket.create_connection(("127.0.0.1", link.serverPort()), timeout=5) as sock, sock.makefile("rb") as f:
        idle = receive_packet(f)
        assert idle[0]["source"] == "edit" and idle[0]["paused"]
        bench.world.demo.click()
        bench.world.timer.stop()
        assert receive_packet(f)[0]["source"] == "demo"
        bench.world.started = time.perf_counter() - 4.3
        bench.world._step()
        animated = receive_packet(f)[0]
        assert not animated["paused"] and animated["source"] == "demo"
        camera = CameraRig(config["camera_rig"])
        for row in bench.world.samples[:animated["frame"]+1]:
            camera.poses(row["pose"], row["t"])
        assert animated["gimbals"] == camera.gimbals
        bench.world.demo.click()
        assert receive_packet(f) == idle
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
        sample = receive_packet(f)
        header = sample[0]
        assert header["layout_hash"] == scene["layout_hash"]
        assert header["scene"] == farm and header["source"] == "replay"
        assert header["frame"] == 75 and header["plant_source_s"] == pytest.approx(11.25)
        assert header["gimbals"] == {"left": [0., .074, 0.]}
        assert header["rig_hash"] == config["camera_rig"]["rig_hash"]
        assert header["camera_ids"] == ["down", "gimbal_left", "gimbal_right"]
        assert header["paused"] and not header["playback_speed"]
        bench.transport.seek(0.)
        assert receive_packet(f)[1] == b""
        bench.transport.seek(1.25)
        assert receive_packet(f) == sample
    until(lambda: link.peer is None)
    assert link.isListening() and "重连" in link.button.text()
    with socket.create_connection(("127.0.0.1", port), timeout=5) as sock, sock.makefile("rb") as f:
        assert receive_packet(f) == sample
        # Advance explicitly. Avoid timing-dependent samples while pumping the Qt event loop.
        with QSignalBlocker(bench.transport.timer):
            bench.transport.speed.setCurrentText("2×")
            bench.transport.toggle()
            running = receive_packet(f)[0]
            assert running["playback_speed"] == 2 and not running["paused"]
            bench.transport.pause()
            assert receive_packet(f) == sample
        assert bench.load_scene(LAYOUTS / "two.json")
        assert not link.isListening() and not bench.transport.t and not bench.transport.scrub.value()
        assert link.motion is None and not link.live_rig
        assert not f.read(1)


def test_ground_station_uses_local_waypoint_transport_and_renders_locked_progress(tmp_path):
    """Use the real ground_station buttons and a private socket pair. No simulated flight process starts."""
    app = QApplication.instance() or QApplication([])
    visual = Session(tmp_path, LAYOUTS / "two.json")
    station = StationWindow(visual, watch=False)
    station._timer.stop()
    station.show()
    local, stub = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with local, stub:
        try:
            stub.settimeout(1)
            visual.id, visual.path, visual.channel = "qt-test", tmp_path, local
            visual.revision, visual.draft = 0, None
            visual.client_instance, visual.connection_generation, visual._received_at = 5, 2, time.monotonic()
            visual._snapshot = replace(_operational_snapshot(armed=False), line_follow_protocol=LINE_FOLLOW_PROTOCOL,
                                       lease_owner=visual.source_id, lease_client_instance=visual.client_instance)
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
                lease_owner=visual.source_id, lease_client_instance=visual.client_instance,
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
            assert (command["client_instance"], command["connection_generation"], command["lease_generation"]) == (5, 2, 41)
            count = len(panel.waypoints)
            assert command["session"] == visual.id and len(command["points"]) == count
            ticket = command["number"]
            # The real worker runs set_rates before any ground_station requests. Its sequence is different.
            authority = replace(visual._snapshot, active_mode=FlightMode.WAYPOINT,
                                active_command_source_id=visual.source_id, active_command_lease_generation=41,
                                active_command_sequence=ticket+1, waypoint_index=4, waypoint_count=count)
            assert station_link._display_snapshot(authority, {})["active_command_sequence"] == 0
            packet = station_link._display_snapshot(authority, {authority.active_command_identity: ticket})
            visual._snapshot = decode_snapshot(json.loads(json.dumps(packet)))
            station._refresh()
            assert authority.active_command_sequence == ticket+1
            assert panel.matches_task(visual.snapshot()) and panel.table.row_status(3) == "前往中"
            visual._accept({"session": visual.id, "result": {
                "ticket": ticket, "command": "waypoints", "success": True, "message": "界面模拟回执", "final": True,
                "waypoint_index": count, "waypoint_count": count, "source_id": visual.source_id, "lease_generation": 41,
            }})
            visual._snapshot = replace(visual._snapshot, active_mode=FlightMode.HOVER, waypoint_index=count)
            station._refresh()
            assert panel.completed_count == count and "界面模拟回执" in station.activity_banner.message_label.text()
        finally:
            visual._received_at = None
            _close_window(station)


def test_ground_station_draft_cannot_move_prints_or_flip_opposite_rack_markers(bench, tmp_path):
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
