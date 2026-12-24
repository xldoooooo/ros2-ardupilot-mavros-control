"""两版下视页离线回归。只连接临时本机文件服务，ROS 状态由测试注入。"""

import json
import threading
from types import SimpleNamespace
from zipfile import ZipFile

import pytest
from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication, QFileDialog

from tests.support.panel_clients import _FakeOnboardVideoClient
from tests.support.qt import _wait_for
from video_service.camera_app import legacy_panel, panel
from video_service.camera_app.downcam_panel import _RecorderClient, _StorageDialog
from video_service.camera_app.ros_client import OnboardVideoClient
from video_service.downcam_api import DowncamServer
from video_service.downcam_store import DowncamStore
from video_service.file_manager_app import MediaClient


@pytest.mark.parametrize("module", [panel, legacy_panel])
def test_downcam_tabs_local_service_and_reconnect(tmp_path, monkeypatch, module):
    """验证开关与真实录像状态分离、整架次和分段下载、记录保护、切机和云台保留。"""
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(module.GroundMediaStatus, "refresh", lambda self: None)
    store = DowncamStore(tmp_path / "records", "uav003")
    folder = store.begin()
    (folder / "down_00000.mkv").write_bytes(b"segment")
    store.finish()
    server = DowncamServer(store, "127.0.0.1")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    data = dict(aircraft_id="uav003", state="disabled", duration_s=0, fps=0, width=1920, height=1200,
                api_url=f"http://127.0.0.1:{server.server_port}{server.prefix}", **store.check())
    ros = _FakeOnboardVideoClient()
    ros.downcam_status = lambda: dict(data, settings=store.settings)
    window = module.CameraPanelWindow(auto_bootstrap=False, onboard_client=ros)
    window.setStyleSheet(module.PANEL_STYLE_SHEET)
    window.resize(900, 560)
    window.show()
    try:
        window.rtsp_url_input.setText("rtsp://test/live")
        player = window.player
        tabs = window.camera_tabs
        page = tabs.downcam
        assert tabs.currentIndex() == 0 and not page.timer.isActive()
        tabs.setCurrentIndex(1)
        _wait_for(lambda: page.tree.topLevelItemCount() == 1)
        assert not window.preview_shortcut.isEnabled()
        dialog = _StorageDialog(page, page.settings)
        assert dialog.days.value() == 30 and dialog.quota.value() == 50
        dialog.days.setValue(40)
        assert dialog.changes() == {"days": 40}
        data.update(camera_held=True)
        page._poll()
        assert "相机已开流" in page.format.text() and "录像关闭" in page.state_label.text()
        page.enabled.click()
        _wait_for(lambda: store.settings["enabled"] and not page.busy)
        page._poll()
        assert page.enabled.isChecked() and "关闭" in page.state_label.text()
        data.update(state="recording", fps=59.9, duration_s=61)
        page._poll()
        _wait_for(lambda: not page.busy)
        assert "录制中" in page.state_label.text() and page.elapsed.text() == "00:01:01"
        assert "59.9" in page.format.text()
        page.tree.setCurrentItem(page.tree.topLevelItem(0))
        page.keep.click()
        _wait_for(lambda: not page.busy)
        page._poll()
        _wait_for(lambda: not page.busy)
        assert not page.delete.isEnabled() and page.keep.text() == "取消保护"
        target = tmp_path / "copy.zip"
        monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(target), ""))
        page.download.click()
        _wait_for(lambda: target.exists() and not page.busy)
        with ZipFile(target) as archive:
            assert archive.read("down_00000.mkv") == b"segment"
        row = page.tree.topLevelItem(0)
        row.setExpanded(True)
        page.tree.setCurrentItem(row.child(0))
        assert page.open.isEnabled() and not page.keep.isEnabled()
        target = tmp_path / "copy.mkv"
        page.download.click()
        _wait_for(lambda: target.exists() and not page.busy)
        assert target.read_bytes() == b"segment"
        old = page.client
        ros.downcam_status = dict
        page._poll()
        page._complete(old, "flights", {"flights": store.records()}, "")
        assert not page.tree.topLevelItemCount() and not page.enabled.isEnabled()
        tabs.setCurrentIndex(0)
        assert window.preview_shortcut.isEnabled() and not page.timer.isActive()
        assert window.player is player and window.rtsp_url_input.text() == "rtsp://test/live"
    finally:
        window.close()
        window.deleteLater()
        app.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        server.shutdown()
        server.server_close()
    assert store.settings["enabled"] and not ros.state_requests


def test_truncated_zip_preserves_previous_file(tmp_path, monkeypatch):
    """无长度下载被截断时，旧目标不能被破损数据覆盖。"""
    client = _RecorderClient("http://127.0.0.1/test")
    target = tmp_path / "archive.zip"
    target.write_bytes(b"existing")
    monkeypatch.setattr(MediaClient, "download", lambda self, record, path: path.write_bytes(b"PK"))
    with pytest.raises(OSError, match="下载不完整"):
        client.download({"files": []}, target)
    assert target.read_bytes() == b"existing"


def test_downcam_discovery_ignores_stale_and_ambiguous():
    """旧 ROS 心跳或多个在线目标不能作为操作地址。"""
    client = OnboardVideoClient()
    for aircraft in ("uav003", "uav002"):
        client._ingest_downcam(SimpleNamespace(data=json.dumps({"aircraft_id": aircraft})))
        if aircraft == "uav003":
            assert client.downcam_status()["aircraft_id"] == aircraft
    assert "多架" in client.downcam_status()["error"]
    client.STATUS_STALE_SECONDS = 0
    assert not client.downcam_status().get("aircraft_id")
