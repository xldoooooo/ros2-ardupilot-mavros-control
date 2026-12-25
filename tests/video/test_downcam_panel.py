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


def test_live_layers_match_capture_and_expire():
    """只附带该帧之前的有效观测，关掉一个图层不改变另一个。"""
    from video_service.downcam_live import LINE, TAG, Observations

    layers = Observations()
    layers.configure(LINE | TAG)
    layers.history[LINE].extend([(100_000_000, []), (160_000_000, ['next'])])
    layers.history[TAG].append((100_000_000, [2]))
    assert layers.for_frame(99_000_000) == {'mask': 3}
    assert layers.for_frame(150_000_000) == {'mask': 3, 'line': [], 'tag': [2]}
    layers.configure(TAG)
    assert layers.for_frame(165_000_000) == {'mask': 2, 'tag': [2]}
    layers.configure(LINE | TAG)
    assert 'line' not in layers.for_frame(170_000_000)
    assert layers.for_frame(300_000_000) == {'mask': 3}


def test_live_video_independent_layers_and_session_cleanup(monkeypatch):
    """经实际 HTTP、解码与画布验证双路开关、宽高比与切机释放；替身只产生测试帧。"""
    import sys
    from video_service import downcam_api
    from video_service.camera_app.live_view import DowncamPreview

    # 仅替换独立工作进程的输入源，绝不触碰设备或飞行任务。
    program = """
import av, os, select, sys
from fractions import Fraction
from video_service.downcam_live import send_frame
enc = av.CodecContext.create('libx264','w')
enc.width, enc.height = 160, 100
enc.pix_fmt = 'yuv420p'
enc.time_base = Fraction(1,30)
enc.options = {'tune':'zerolatency', 'preset':'ultrafast'}
enc.open()
mask = 0
for i in range(300):
    if select.select([0], [], [], .03)[0]:
        value = os.read(0,1)
        if not value: break
        mask = value[0]
    meta = {'mask':mask, 'hardware':True}
    if mask & 1: meta['line'] = [[[.25,.1],[.25,.9]]]
    if mask & 2: meta['tag'] = [[2, [[.5,.3],[.75,.3],[.75,.7],[.5,.7]]]]
    frame = av.VideoFrame(160,100,'yuv420p')
    for plane in frame.planes: plane.update(bytes([128])*plane.buffer_size)
    frame.pts = i
    for packet in enc.encode(frame):
        send_frame(sys.stdout.buffer,meta,bytes(packet))
"""
    popen = downcam_api.subprocess.Popen

    def fake_worker(args, **kwargs):
        assert args[-1] == 'video_service.downcam_live'
        return popen([sys.executable, '-u', '-c', program], **kwargs)

    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(downcam_api, 'subprocess', SimpleNamespace(Popen=fake_worker, PIPE=-1))
    server = DowncamServer(None, '127.0.0.1')
    threading.Thread(target=server.serve_forever, daemon=True).start()
    ros = _FakeOnboardVideoClient()
    state = dict(aircraft_id='uav003', live_version=1,
                 api_url=f'http://127.0.0.1:{server.server_port}{server.prefix}')
    ros.downcam_status = state.copy
    preview = DowncamPreview(lambda: ros)
    preview.resize(500, 500)
    preview.show()
    try:
        assert server.worker is None
        preview.play.click()
        session = preview.stream
        _wait_for(lambda: preview.last > 0)
        assert preview.canvas.meta['mask'] == 0
        preview.line.click()
        _wait_for(lambda: preview.canvas.meta.get('mask') == 1)
        preview.tag.click()
        _wait_for(lambda: preview.canvas.meta.get('mask') == 3)
        assert preview.stream is session
        image = preview.canvas.grab().toImage()
        x, y = image.width() // 4, image.height() // 2
        assert image.pixelColor(x, y).green() > 200
        assert image.pixelColor(x, 0).green() == 0
        assert image.pixelColor(2*x, y).blue() > 200
        preview.line.click()
        assert preview.canvas.grab().toImage().pixelColor(x, y).green() < 180
        _wait_for(lambda: preview.canvas.meta.get('mask') == 2)
        assert 'line' not in preview.canvas.meta and preview.canvas.meta['tag']
        state['aircraft_id'] = 'uav002'
        preview._discover()
        assert preview.stream is None and preview.canvas.image.isNull()
        _wait_for(lambda: server.worker is None)
        assert not ros.state_requests and not ros.snapshot_requests
    finally:
        preview.close()
        app.processEvents()
        server.shutdown()
        server.server_close()


@pytest.mark.parametrize("module", [panel, legacy_panel])
def test_inspection_discovery_does_not_consume_test_address(module, monkeypatch):
    """两版按通告播放，手填地址独立。来源变更、切页不会继续旧会话。"""
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(module.GroundMediaStatus, "refresh", lambda self: None)
    ros = _FakeOnboardVideoClient()
    window = module.CameraPanelWindow(auto_bootstrap=False, onboard_client=ros)
    tabs = window.camera_tabs
    live = tabs.inspection
    calls = []
    monkeypatch.setattr(live, "_start", calls.append)
    window.show()
    app.processEvents()
    try:
        assert tabs.tabText(3) == "RTSP 测试"
        assert not window.rtsp_url_input.isVisible()
        window.rtsp_url_input.setText("rtsp://diagnostic/manual")
        url = "rtsp://ground:8554/uav003/rectified"
        ros.current_status.update(rtsp_url=url, publisher=b"first")
        live.play.click()
        assert calls == [url] and live.aircraft.text() == "uav003"
        ros.current_status.update(publisher=b"second")
        live._discover()
        assert not live.poll.isActive() and "变更" in live.notice.text()
        ros.current_status.update(running=False)
        live.play.click()
        assert calls == [url] and "未开流" in live.notice.text()
        ros.current_status.update(running=True)
        live.play.click()
        tabs.setCurrentWidget(tabs.test_page)
        assert not live.poll.isActive()
        assert window.rtsp_url_input.isVisible()
        assert window.rtsp_url_input.text() == "rtsp://diagnostic/manual"
        assert not ros.state_requests and not ros.snapshot_requests
    finally:
        window.close()
        window.deleteLater()
        app.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_rtsp_report_separates_tcp_from_decode_and_redacts_secrets():
    """本地端口返回 404。复制的是已测目标，地址草稿和凭据不能进入记录。"""
    from PySide6.QtNetwork import QHostAddress, QTcpServer

    app = QApplication.instance() or QApplication([])
    window = panel.CameraPanelWindow(auto_bootstrap=False)
    diagnostics = window.diagnostics
    server = QTcpServer()
    assert server.listen(QHostAddress.SpecialAddress.LocalHost, 0)
    address = f"127.0.0.1:{server.serverPort()}"
    try:
        diagnostics.start(f"rtsp://{address}/missing?token=secret")
        _wait_for(server.hasPendingConnections)
        peer = server.nextPendingConnection()
        _wait_for(peer.canReadLine)
        assert peer.readLine().startsWith(b"DESCRIBE ")
        peer.write(b"RTSP/1.0 404 Not Found\r\nCSeq: 1\r\n\r\n")
        _wait_for(lambda: "404" in diagnostics.summary)
        assert "TCP 可达" in diagnostics.summary and "解码成功" not in diagnostics.summary
        window.rtsp_url_input.setText("rtsp://other/draft")
        assert "原地址" in diagnostics.result.text()
        diagnostics.copy.click()
        report = app.clipboard().text()
        assert "/missing" in report and "secret" not in report and "draft" not in report
        diagnostics.start(f"rtsp://user:password@{address}/stream?key=secret")
        diagnostics.copy.click()
        report = app.clipboard().text()
        assert "/stream" in report and "password" not in report and "secret" not in report
    finally:
        server.close()
        window.close()
        window.deleteLater()
        app.sendPostedEvents(None, QEvent.Type.DeferredDelete)
