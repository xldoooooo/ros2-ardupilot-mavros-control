"""同一主机、Qt、字体下显式回放新版窗口，逐项比较控件布局和像素摘要。"""

from datetime import datetime
from hashlib import sha256

from PySide6.QtWidgets import QWidget

from correction_service import correction_panel
from ground_station_core import event_log
from tests.support.panel_clients import _FakeCorrectionClient, _FakeOnboardVideoClient
from tests.support.qt import _application, _close_window, _operational_snapshot, _window
from video_service.camera_app import panel
from video_service.file_manager_app import FileManagerWindow, PANEL_STYLE_SHEET


class _FixedTime(datetime):
    @classmethod
    def now(cls, tz=None):
        """只固定出现在日志栏里的文字，不修改事件调度时钟。"""
        return cls(2026, 12, 29, 10, 25, 30, tzinfo=tz)


def _measure(application, name, window):
    """两个常用逻辑尺寸下，等布局和排队的绘制都完成。"""
    for width, height in ((1366, 768), (1920, 1080)):
        window.resize(width, height)
        application.processEvents()
        application.processEvents()
        image = window.grab().toImage()
        geometry = [
            (widget.metaObject().className(), widget.objectName(), widget.geometry().getRect())
            for widget in window.findChildren(QWidget) if widget.isVisible()
        ]
        assert (image.width(), image.height()) == (width, height) and geometry
        print("STATION", name, width, height, len(geometry),
              sha256(str(geometry).encode()).hexdigest(), sha256(image.bits()).hexdigest())


def test_station_appearance(monkeypatch):
    """离屏取样，使用消息与面板替身，不打开摄像头或读取真实媒体。"""
    application = _application()
    monkeypatch.setattr(event_log, "datetime", _FixedTime)
    monkeypatch.setattr(correction_panel, "CorrectionPanelClient", _FakeCorrectionClient)
    monkeypatch.setattr(panel.GroundMediaStatus, "refresh", lambda self: None)
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda self: None)
    station, ros = _window(_operational_snapshot(armed=False))
    try:
        station._timer.stop()
        _measure(application, "flight", station)
        station.correction_panel_button.click()
        assert station._tool_pages["correction"].isVisible()
        _measure(application, "calibration", station)
        assert not ros.calls
    finally:
        _close_window(station)
    camera = panel.CameraPanelWindow(auto_bootstrap=False, onboard_client=_FakeOnboardVideoClient())
    try:
        camera.setStyleSheet(panel.PANEL_STYLE_SHEET)
        camera.show()
        _measure(application, "camera", camera)
    finally:
        camera.close()
    for embedded in (False, True):
        files = FileManagerWindow(embedded=embedded, api_url="http://127.0.0.1:1")
        try:
            files.setStyleSheet(PANEL_STYLE_SHEET)
            files.show()
            _measure(application, "files-embedded" if embedded else "files", files)
        finally:
            files.close()
    application.processEvents()
