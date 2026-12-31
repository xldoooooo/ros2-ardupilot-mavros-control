"""Original-window SITL settings with a real Qt event loop and no ROS or worker launch."""

import json
from threading import Event
from time import monotonic

import pytest
from PySide6.QtCore import QEventLoop, QTimer
from PySide6.QtTest import QSignalSpy
from PySide6.QtWidgets import QDialog

from tests.support.qt import _application, _wait_for
from visual_simulation import station_settings as settings
from visual_simulation.camera_rig import editable_rig, save_rig
from visual_simulation.cameras.schema import AIRCRAFT_RIGS
from visual_simulation.experiment import load_experiment
from visual_simulation.layout import LAYOUTS, layout_hash, load_layout


@pytest.fixture
def destination(tmp_path, monkeypatch):
    """Leave the session constructor and summary intact, isolate machine-specific checks."""
    root = tmp_path / "uncreated"

    def capacity(spec, output, *, manual):
        assert manual and output == root and spec["mode"] == "sitl"

    def check_resources(spec, *, manual):
        assert manual and spec["mode"] == "sitl"
        return []

    monkeypatch.setattr(settings, "resources", check_resources)
    monkeypatch.setattr("visual_simulation.session.check_storage", capacity)
    yield root
    assert not root.exists()


def test_choice_does_not_start_or_leak_host_settings(destination):
    default = settings.prepare_session(destination, {})
    assert default.options == load_experiment("timed")
    assert default.worker is default.path is default.thread is None
    off = settings.prepare_session(destination, {"calibration": "off", "scene": "tag13"})
    assert off.calibration_mode == "off" and off.spec["camera"] is None
    visual = settings.prepare_session(destination, {"calibration": "multi", "business": True,
                                                   "media_source": "sample", "seed": 17})
    assert visual.spec["camera"]["name"] == "refresh" and visual.spec["seed"] == 17
    assert visual.options["video"]["backend"] == "opencv" and visual.calibration_mode == "multi"
    assert not visual.options["timed_calibration"] and not visual.options["inspection"]
    assert not {"business", "media_source"} & visual.options.keys()
    for refused in ({"scene": "/other/scene.yaml"}, {"business": 1}, {"calibration": "single"},
                    {"url": "field"}, {"media_source": "hardware"}, {"seed": True}):
        with pytest.raises(ValueError):
            settings.prepare_session(destination, refused)


def test_accept_requires_fresh_preflight_and_retains_only_the_selected_copy(destination, monkeypatch):
    app = _application()
    previous = {"scene": "standard", "calibration": "off", "seed": 23}

    def choose(dialog):
        dialog.resize(530, 340)
        dialog.show()
        app.processEvents()
        assert dialog.confirm.isVisible() and not dialog.confirm.isEnabled()
        assert dialog.width() <= 530 and dialog.height() <= 340
        assert "与上次相同" in dialog.review.toPlainText()
        assert not dialog.fields["media_source"].isEnabled()
        dialog.fields["business"].setCurrentIndex(1)
        assert dialog.fields["media_source"].isEnabled()
        dialog.fields["media_source"].setCurrentIndex(1)
        assert "03" in dialog.review.toPlainText()
        dialog.fields["calibration"].setCurrentIndex(0)
        dialog.check.click()
        _wait_for(dialog.confirm.isEnabled)
        assert "关闭 → 定时" in dialog.review.toPlainText() and "BIN" in dialog.review.toPlainText()
        dialog.seed.setValue(71)
        assert dialog.selection is None and not dialog.confirm.isEnabled()
        dialog.accept()
        assert dialog.isVisible()
        dialog.check.click()
        _wait_for(dialog.confirm.isEnabled)
        dialog.confirm.click()
        return dialog.result()

    monkeypatch.setattr(settings._SettingsDialog, "exec", choose)
    session, selection = settings.select_session(None, destination, previous)
    assert selection == dict(previous, seed=71, business=True, calibration="timed", media_source="off",
                             camera_rig=None, backend="none", profile="fuyang", shared_camera=False,
                             shared_recording=False, tag_search=False, watch=False)
    assert previous == {"scene": "standard", "calibration": "off", "seed": 23}
    assert session.scene["name"] == "standard" and session.spec["seed"] == 71 and not session.busy


def test_failed_version_or_capacity_keeps_start_disabled(destination, monkeypatch):
    app = _application()
    previous = {"business": True}
    dialog = settings._SettingsDialog(None, destination, previous)
    dialog.show()
    try:
        assert dialog.fields["business"].isEnabled() and dialog._current()["business"]
        dialog.fields["business"].setCurrentIndex(0)
        assert not dialog._current()["business"] and not dialog.fields["media_source"].isEnabled()
        assert "上位机巡检 → 离线手动" in dialog.review.toPlainText()
        monkeypatch.setattr(settings, "resources", lambda spec, *, manual: ["请重建隔离栈"])
        dialog.check.click()
        _wait_for(dialog.check.isEnabled)
        assert not dialog.confirm.isEnabled() and "重建隔离栈" in dialog.review.toPlainText()

        def insufficient_space(*args, **kwargs):
            raise ValueError("容量不足")

        monkeypatch.setattr(settings, "resources", lambda spec, *, manual: [])
        monkeypatch.setattr("visual_simulation.session.check_storage", insufficient_space)
        dialog.check.click()
        _wait_for(dialog.check.isEnabled)
        assert not dialog.confirm.isEnabled() and "容量不足" in dialog.review.toPlainText()
    finally:
        dialog.close()
        app.processEvents()


@pytest.mark.parametrize("action", ["cancel", "revert", "watch"])
def test_pending_preflight_survives_only_observer_changes(destination, monkeypatch, action):
    app = _application()
    running, release = Event(), Event()

    def slow_resources(spec, *, manual):
        running.set()
        assert release.wait(5)
        return []

    monkeypatch.setattr(settings, "resources", slow_resources)
    dialog = settings._SettingsDialog(None, destination, {})
    dialog.show()
    try:
        dialog.check.click()
        _wait_for(running.is_set)
        completed = QSignalSpy(dialog._pending.finished)
        if action == "cancel":
            dialog.reject()
            assert dialog.result() == QDialog.DialogCode.Rejected
        elif action == "watch":
            dialog.flags["watch"].click()
        else:
            dialog.seed.setValue(7)
            dialog.seed.setValue(42)
        release.set()
        _wait_for(completed.count)
        app.processEvents()
        if action == "watch":
            assert dialog.confirm.isEnabled() and dialog.selection[1]["watch"]
            assert "watch" not in dialog.selection[0].options
        else:
            assert dialog.selection is None and not dialog.confirm.isEnabled()
    finally:
        release.set()
        dialog.close()
        app.processEvents()


def test_research_choices_are_manual_and_incompatible_inputs_are_rejected(destination):
    profile = {"scene": "factory", "backend": "egl", "calibration": "multi", "profile": "multi", "tag_search": True,
               "shared_camera": True, "shared_recording": True, "watch": True, "business": True}
    session = settings.prepare_session(destination, profile)
    assert session.strategies.keys() == {"straight", "line"}
    assert session.options["odin"]["bias"] == [0, 0.20, 0]
    assert session.options["tag_search"] and session.options["shared_camera"] and session.options["shared_recording"]
    assert session.options["video"]["rectify"] and session.options["video"]["backend"] == "egl"
    assert not session.options["inspection"] and not {"watch", "business", "media_source"} & session.options.keys()
    for scene in ("strawberry_fuyang", "strawberry_jiande"):
        crop = settings.prepare_session(destination, dict(profile, scene=scene, backend="ue"))
        assert crop.options["video"]["backend"] == "ue" and not crop.options["camera_rig"]
    native = settings.prepare_session(destination, {"scene": "aisle", "profile": "multi"})
    assert native.strategies.keys() == {"straight", "hover_on_obstacle", "avoid"}
    assert native.options["strategy"] == "hover_on_obstacle" and native.calibration_mode == "off"
    assert native.options["odin"] == session.options["odin"] and native.spec["camera"] is None
    for refused in ({"watch": 1}, {"profile": "unknown"}, {"camera_rig": "/other/rig.json"},
                    {"scene": "aisle", "calibration": "timed"}, {"shared_camera": True},
                    {"scene": "factory", "backend": "ue"}, {"backend": "egl"},
                    {"backend": "none", "calibration": "multi"}, {"backend": "opencv", "camera_rig": "03"},
                    {"backend": "opencv", "shared_recording": True}, {"tag_search": True}):
        with pytest.raises(ValueError):
            settings.prepare_session(destination, refused)


def _select(dialog, name, value):
    combo = dialog.fields[name]
    index = combo.findData(value)
    assert index >= 0 and combo.model().item(index).isEnabled()
    combo.setCurrentIndex(index)


def test_cylinder_locks_scan_only_inputs_without_changing_aisle(destination):
    """Both scenes use the native planner. Only the cylinder demo requires no image backend."""
    app = _application()
    previous = {"scene": "factory", "backend": "egl", "camera_rig": "04", "calibration": "multi",
                "shared_camera": True, "shared_recording": True, "tag_search": True}
    dialog = settings._SettingsDialog(None, destination, previous)
    dialog.show()
    try:
        _select(dialog, "scene", "cylinder")
        for key in ("backend", "camera_rig", "calibration"):
            assert not dialog.fields[key].isEnabled()
        for key in ("shared_camera", "shared_recording", "tag_search"):
            assert not dialog.flags[key].isEnabled() and not dialog.flags[key].isChecked()
        assert "圆柱演示" in dialog.review.toPlainText()
        dialog.check.click()
        _wait_for(dialog.confirm.isEnabled)
        session, choice = dialog.selection
        assert choice["backend"] == "none" and choice["camera_rig"] is None and choice["calibration"] == "off"
        assert session.options["native_planner"] and session.scene["world"]["cylinder_demo"]["automatic"]
        assert session.spec["camera"] is session.spec["calibration"] is None
        assert session.options == settings.prepare_session(destination, {"scene": "cylinder"}).options
        _select(dialog, "scene", "aisle")
        assert dialog.fields["backend"].isEnabled() and not dialog.confirm.isEnabled()
        _select(dialog, "backend", "opencv")
        assert settings.prepare_session(destination, dialog._current()).spec["camera"] is not None
    finally:
        dialog.close()
        app.processEvents()
    for incompatible in ({"backend": "opencv"}, {"calibration": "timed"}, {"shared_camera": True}):
        with pytest.raises(ValueError):
            settings.prepare_session(destination, dict(incompatible, scene="cylinder"))


def test_sensor_capabilities_follow_scene_and_mode(destination):
    app = _application()
    dialog = settings._SettingsDialog(None, destination, {})
    dialog.show()
    try:
        backend, rig = dialog.fields["backend"], dialog.fields["camera_rig"]
        search, share, record = (dialog.flags[key] for key in ("tag_search", "shared_camera", "shared_recording"))
        assert [rig.itemData(i) for i in range(1, rig.count())] == list(AIRCRAFT_RIGS)
        assert not any(widget.isEnabled() for widget in (rig, dialog.open_rig, search, share, record))
        _select(dialog, "calibration", "multi")
        assert backend.currentData() == "opencv" and not backend.model().item(backend.findData("none")).isEnabled()
        search.click()
        share.click()
        record.click()
        assert all(widget.isChecked() for widget in (search, share, record))
        share.click()
        assert not record.isChecked() and not record.isEnabled()
        _select(dialog, "scene", "factory")
        assert backend.model().item(backend.findData("egl")).isEnabled()
        assert not backend.model().item(backend.findData("ue")).isEnabled()
        _select(dialog, "scene", "strawberry_fuyang")
        _select(dialog, "backend", "ue")
        _select(dialog, "camera_rig", "03")
        _select(dialog, "scene", "aisle")
        assert not dialog.fields["calibration"].isEnabled()
        assert not any(widget.isEnabled() for widget in (rig, dialog.open_rig, search, share, record))
        assert not any(widget.isChecked() for widget in (search, share, record))
        assert dialog._current()["camera_rig"] is None and dialog._current()["calibration"] == "off"
        assert "原生规划" in dialog.review.toPlainText()
        dialog.check.click()
        _wait_for(dialog.confirm.isEnabled)
        assert dialog.selection[0].options["native_planner"]
        _select(dialog, "scene", "fuyang")
        assert dialog.fields["calibration"].isEnabled() and not dialog.confirm.isEnabled()
    finally:
        dialog.close()
        app.processEvents()


def test_layout_revisions_and_assembly_imports_survive_invalid_edits(destination, tmp_path, monkeypatch):
    """Exercise both image backends without starting rendering or touching the station's connections."""
    app = _application()
    source, bad, assembly = tmp_path / "own.json", tmp_path / "future.json", tmp_path / "rig.json"
    custom = dict(load_layout(LAYOUTS / "three.json"), revision=45, layout_id="station-edit")
    source.write_text(json.dumps(custom))
    bad.write_text(json.dumps(dict(custom, schema_version=999)))
    moved = editable_rig("04")
    next(m for m in moved["mounts"] if m["mount_id"] == "gimbal2")["T_parent_mount"][0][3] += .003
    next(c for c in moved["instances"] if c["role"] == "navigation")["output_mode"] = "raw"
    frozen = save_rig(moved, assembly)
    choices = iter((source, source, bad, assembly, bad))
    monkeypatch.setattr(settings.QFileDialog, "getOpenFileName", lambda *_a: (str(next(choices)), ""))
    selected = []

    def check_resources(spec, *, manual):
        assert manual
        selected.append(spec)
        return ["VISUAL_SIM_UE"] if spec["experiment"]["video"]["backend"] == "ue" else []

    monkeypatch.setattr(settings, "resources", check_resources)
    dialog = settings._SettingsDialog(None, destination, {})
    dialog.show()

    def check(*labels, missing=False):
        dialog.check.click()
        # Give the real coverage calculation a Qt loop that releases the Python GIL.
        loop = QEventLoop()
        deadline = monotonic() + 30
        while not dialog.check.isEnabled() and monotonic() < deadline:
            QTimer.singleShot(25, loop.quit)
            loop.exec()
        assert dialog.check.isEnabled()
        assert all(label in dialog.review.toPlainText() for label in labels), dialog.review.toPlainText()
        assert dialog.confirm.isEnabled() != missing

    try:
        scenes, rig = dialog.fields["scene"], dialog.fields["camera_rig"]
        current, prior = (scenes.findData(str(LAYOUTS / name)) for name in ("jiande-04.json", "jiande.json"))
        assert 0 <= current < prior and "r2" in scenes.itemText(current) and "r1" in scenes.itemText(prior)
        dialog.open_layout.click()
        assert scenes.currentData() == str(source) and dialog.fields["backend"].currentData() == "egl"
        assert rig.isEnabled() and rig.currentData() == "04" and dialog.flags["shared_camera"].isChecked()
        check("station-edit r45", "8333.333")
        count = scenes.count()
        source.write_text(json.dumps(dict(custom, revision=46)))
        dialog.open_layout.click()
        assert "r46" in scenes.currentText() and scenes.count() == count and not dialog.confirm.isEnabled()
        check("station-edit r46")
        dialog.flags["watch"].click()
        assert dialog.confirm.isEnabled() and dialog.selection[1]["watch"]
        _select(dialog, "backend", "ue")
        assert not dialog.confirm.isEnabled() and not rig.model().item(0).isEnabled()
        check("2564.884", "VISUAL_SIM_UE", missing=True)
        _select(dialog, "backend", "egl")
        _select(dialog, "camera_rig", "01")
        dialog.open_layout.click()
        assert scenes.currentData() == str(source) and "保留当前场景" in dialog.status.text()
        check("机型 01")
        dialog.open_rig.click()
        assert not dialog.confirm.isEnabled() and rig.currentData() == frozen
        assembly.unlink()
        dialog.open_rig.click()
        assert rig.currentData() == frozen and "保留当前装配" in dialog.status.text()
        _select(dialog, "backend", "ue")
        check("8333.333", "对照差异", missing=True)
        assert selected[-1]["experiment"]["camera_rig"] == frozen
        assert not selected[-1]["experiment"]["video"]["rectify"]
        assert [s["experiment"]["video"]["backend"] for s in selected] == ["egl", "egl", "ue", "egl", "ue"]
        assert not any(s["experiment"]["inspection"] for s in selected)
        assert selected[0]["scene"]["layout_hash"] != selected[1]["scene"]["layout_hash"]
        assert {s["scene"]["layout_hash"] for s in selected[1:]} == {layout_hash(load_layout(source))}
        previous = json.loads(json.dumps(dialog._current()))
        restored = settings._SettingsDialog(None, destination, previous)
        try:
            assert restored._current() == previous and "与上次相同" in restored.review.toPlainText()
        finally:
            restored.close()
    finally:
        dialog.close()
        app.processEvents()
