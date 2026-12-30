"""video 闭环的 Qt 交互回归；使用共享替身，不连接实机。"""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QMessageBox

from tests.support.panel_clients import _FakeOnboardVideoClient
from tests.support.qt import (
    _close_window,
    _FakeEnvironment,
    _operational_snapshot,
    _wait_for,
    _window,
)
from video_service.camera_app.media_status import GroundMediaStatus
from video_service.camera_app.panel import CameraPanelWindow
from video_service.file_manager_app import FileManagerWindow


def test_detached_camera_keeps_flight_and_media_context(monkeypatch) -> None:
    """相机分窗、隐藏、合回均使用原播放器，文件跳转遵守独立窗口偏好。"""
    monkeypatch.setattr(CameraPanelWindow, "_bootstrap_service", lambda self: None)
    monkeypatch.setattr(GroundMediaStatus, "refresh", lambda self: None)
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda self: None)
    window, ros = _window(_operational_snapshot(armed=True))
    client = _FakeOnboardVideoClient()
    try:
        window.camera_panel_button.click()
        camera = window._tool_pages["camera"]
        camera._onboard_client = client
        player = camera.player
        camera.camera_tabs.setCurrentWidget(camera.camera_tabs.test_page)
        camera.rtsp_url_input.setText("offline")
        dock, detach = window.camera_panel_button.actions()
        detach.trigger()
        view = camera.window()
        assert view is not window and view.isVisible() and window.workspace.isVisible()
        _wait_for(camera.hasFocus)
        assert not any(shortcut.isEnabled() for shortcut in window._shortcuts)
        QTest.keyClick(camera, Qt.Key.Key_Space)
        assert "rtsp://" in camera.player_notice.text() and not ros.calls
        window.file_manager_button.actions()[1].trigger()
        camera.ground_media_status.set_context("uav002", "test-session")
        camera.ground_media_status.files_button.click()
        files = window._tool_pages["files"]
        assert files.isVisible() and files.search.text() == "test-session"
        assert camera.isVisible() and window.workspace.isVisible()
        view.close()
        assert not window.camera_panel_button.isChecked() and not camera.isVisible()
        window.camera_panel_button.click()
        assert camera.window() is view and camera.isVisible()
        dock.trigger()
        assert camera.window() is window and not window.workspace.isVisible()
        assert camera.player is player and camera.rtsp_url_input.text() == "offline"
        assert files.isVisible() and not client.closed
        detach.trigger()
    finally:
        _close_window(window)
    assert client.closed == 1


def test_camera_page_keeps_preview_and_opens_embedded_media(monkeypatch) -> None:
    """切页保留播放器、输入和控制端连接，文件快捷入口传递当前任务。"""
    monkeypatch.setattr(CameraPanelWindow, "_bootstrap_service", lambda self: None)
    monkeypatch.setattr(GroundMediaStatus, "refresh", lambda self: None)
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda self: None)
    environment = _FakeEnvironment()
    window, _ros = _window(_operational_snapshot(armed=False), environment=environment)
    client = _FakeOnboardVideoClient()
    try:
        QTest.mouseClick(window.camera_panel_button, Qt.MouseButton.LeftButton)
        camera = window._tool_pages["camera"]
        assert camera.isVisible() and not camera.isWindow()
        assert not hasattr(camera, "outer_window_frame")
        camera._onboard_client = client
        camera.source_combo.setCurrentIndex(camera.source_combo.findData("onboard"))
        camera.camera_tabs.setCurrentWidget(camera.camera_tabs.test_page)
        camera.rtsp_url_input.setText("offline")
        player = camera.player
        assert camera.hasFocus()
        QTest.keyClick(camera, Qt.Key.Key_Space)
        assert "rtsp://" in camera.player_notice.text()
        assert not any(shortcut.isEnabled() for shortcut in window._shortcuts)
        camera.ground_media_status.set_context("uav002", "test-session")
        camera.ground_media_status.files_button.click()
        files = window._tool_pages["files"]
        assert files.isVisible() and not camera.isVisible()
        assert files.aircraft.currentData() == "uav002" and files.search.text() == "test-session"
        dialogs = []
        monkeypatch.setattr(QMessageBox, "exec", lambda dialog: dialogs.append(dialog))
        camera._on_request_completed("onboard-start", {}, "异步失败")
        assert not dialogs and camera.operation_message.text() == "异步失败"
        window.flight_panel_button.click()
        window.camera_panel_button.click()
        assert camera is window._tool_pages["camera"] and player is camera.player
        assert camera.isVisible() and camera.rtsp_url_input.text() == "offline"
        assert client.closed == environment.cleanup_calls == 0
    finally:
        _close_window(window)
    assert client.closed == 1
    assert not client.state_requests and not client.snapshot_requests
