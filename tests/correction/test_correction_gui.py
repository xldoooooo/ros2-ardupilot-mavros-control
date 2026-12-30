"""correction 闭环的 Qt 交互回归；使用共享替身，不连接实机。"""

from __future__ import annotations

import pytest

from correction_service import correction_panel
from tests.support.panel_clients import _FakeCorrectionClient
from tests.support.qt import (
    _close_window,
    _FakeEnvironment,
    _operational_snapshot,
    _window,
)


def test_correction_page_keeps_draft_and_reuses_client(monkeypatch) -> None:
    """嵌入页只创建一次修正客户端，切回飞行页保留草稿且不操作设备。"""
    client = _FakeCorrectionClient()
    monkeypatch.setattr(correction_panel, "CorrectionPanelClient", lambda: client)
    environment = _FakeEnvironment()
    window, _ros = _window(_operational_snapshot(armed=False), environment=environment)
    try:
        window.correction_panel_button.click()
        calibration = window._tool_pages["correction"]
        assert calibration.isVisible() and not calibration.isWindow()
        assert not hasattr(calibration, "outer_window_frame")
        editor = calibration.tag_editor
        assert all(control.height() == editor.add_button.height() for control in (
            editor.x_input, editor.up_button, editor.down_button, editor.clear_button, editor.save_button,
        ))
        calibration.tag_editor.table.item(0, 1).setText("2.125")
        window.flight_panel_button.click()
        assert not calibration.isVisible()
        window.correction_panel_button.click()
        assert calibration is window._tool_pages["correction"] and calibration.isVisible()
        assert calibration.tag_editor.table.item(0, 1).text() == "2.125"
        assert calibration.tag_editor._dirty
        assert client.started == 1 and client.closed == 0
        assert environment.cleanup_calls == 0
    finally:
        _close_window(window)
    assert client.closed == 1 and not client.start_requests
    assert not client.stop_requests and not client.clear_requests and not client.apply_saved_requests


def test_map_hides_calibration_and_defers_confirmation(monkeypatch) -> None:
    """map 只关闭本地交互，返回 odom 后匹配本次结果仍需逐值确认。"""
    from dataclasses import replace

    from PySide6.QtWidgets import QApplication, QMessageBox

    client = _FakeCorrectionClient()
    monkeypatch.setattr(correction_panel, "CorrectionPanelClient", lambda: client)
    prompts = []

    def cancel(_parent, _title, text, *_args):
        prompts.append(text)
        return QMessageBox.StandardButton.Cancel

    monkeypatch.setattr(QMessageBox, "warning", cancel)
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        window.correction_panel_button.click()
        page = window._tool_pages["correction"]
        page.apply_checkbox.setChecked(True)
        page.first_button.click()
        ros.current_snapshot = replace(ros.current_snapshot, navigation_frame="map")
        window._refresh_navigation(ros.current_snapshot)
        assert not window.correction_panel_button.isEnabled() and not page.isVisible()
        client.current_status["correction"].update(
            window_revision=2, window_count=1, candidate_window_revision=2,
            candidate_saved=True, candidate_valid=True, x_m=0.412,
        )
        client.current_status["result"] = {
            "fresh": True, "job_id": "job-test", "success": True, "window_saved": True,
            "window_revision": 2, "service_instance_id": "instance-test",
        }
        page._refresh()
        QApplication.processEvents()
        assert not prompts and not client.apply_saved_requests
        ros.current_snapshot = replace(ros.current_snapshot, navigation_frame="odom")
        window._refresh_navigation(ros.current_snapshot)
        window.correction_panel_button.click()
        page._refresh()
        QApplication.processEvents()
        assert len(prompts) == 1 and "+0.4120" in prompts[0]
        assert not client.apply_saved_requests and not client.stop_requests
    finally:
        _close_window(window)
    assert client.closed == 1


@pytest.mark.parametrize("detached", [False, True])
def test_map_dismisses_open_confirmation(monkeypatch, detached) -> None:
    """已打开的清窗确认也随 map 切页取消，不留下可点击的写操作。"""
    from dataclasses import replace

    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication, QMessageBox

    client = _FakeCorrectionClient()
    client.current_status["correction"].update(window_count=1, window_revision=5)
    monkeypatch.setattr(correction_panel, "CorrectionPanelClient", lambda: client)
    window, ros = _window(_operational_snapshot(armed=False))
    observed = []

    def switch_to_map():
        dialog = QApplication.activeModalWidget()
        if isinstance(dialog, QMessageBox):
            observed.append(dialog.isVisible())
            ros.current_snapshot = replace(ros.current_snapshot, navigation_frame="map")
            window._refresh_navigation(ros.current_snapshot)
            observed.append(dialog.isVisible())
            if dialog.isVisible():
                dialog.reject()

    try:
        window.correction_panel_button.actions()[int(detached)].trigger()
        page = window._tool_pages["correction"]
        assert (page.window() is not window) == detached
        QTimer.singleShot(0, page, switch_to_map)
        page.clear_button.click()
        assert observed == [True, False]
        assert not client.clear_requests
        assert not page.tag_editor.save_button.isEnabled()
    finally:
        _close_window(window)
