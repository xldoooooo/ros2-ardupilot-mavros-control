"""Original-window SITL settings with a real Qt event loop and no ROS or worker launch."""

from threading import Event

import pytest
from PySide6.QtTest import QSignalSpy
from PySide6.QtWidgets import QDialog

from tests.support.qt import _application, _wait_for
from visual_simulation import station_settings as settings
from visual_simulation.experiment import load_experiment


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
    assert selection == dict(previous, seed=71, business=True, calibration="timed", media_source="off")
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


@pytest.mark.parametrize("cancel", [False, True])
def test_pending_preflight_is_revoked_on_cancel_or_edit_even_after_revert(destination, monkeypatch, cancel):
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
        if cancel:
            dialog.reject()
            assert dialog.result() == QDialog.DialogCode.Rejected
        else:
            dialog.seed.setValue(7)
            dialog.seed.setValue(42)
        release.set()
        _wait_for(completed.count)
        app.processEvents()
        assert dialog.selection is None and not dialog.confirm.isEnabled()
    finally:
        release.set()
        dialog.close()
        app.processEvents()
