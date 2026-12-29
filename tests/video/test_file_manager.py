"""地面文件面板的HTTP边界与异步离线浏览验证，不连接飞机。"""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest
from PySide6.QtCore import QTimer, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from video_service.file_manager_app import FileManagerWindow, MediaClient, record_basis


@pytest.fixture
def media_api():
    """启动仅用于本地验证的媒体HTTP服务。"""
    records = [
        {"id": "raw", "aircraft_id": "uav001", "session_id": "task-a", "kind": "video", "variant": "original", "state": "ready", "cache_state": "cleaned", "created_at": "2026-10-22T10:00:00", "path": "/media/raw.mp4"},
        {"id": "processed", "aircraft_id": "uav002", "session_id": "task-b", "kind": "image", "variant": "experiment", "state": "ready", "created_at": "2026-10-21T10:00:00", "path": "/media/photo.jpg"},
    ]
    actions = []

    class Handler(BaseHTTPRequestHandler):
        """返回固定记录、下载内容和动作确认。"""

        def do_GET(self):  # noqa: N802
            """延迟列表响应以验证Qt事件循环不阻塞。"""
            if self.path == "/api/media":
                time.sleep(0.1)
                body = json.dumps({"records": records, "storage": {"bytes": 1024, "max_bytes": 2048}}).encode()
            else:
                body = b"processed-content"
            self.send_response(200)
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):  # noqa: N802
            """记录动作与请求ID。"""
            actions.append((self.path, json.loads(self.rfile.read(int(self.headers["Content-Length"])))))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"{}")

        def log_message(self, *_args):
            """隐藏测试HTTP访问日志。"""
            return

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    yield f"http://127.0.0.1:{server.server_port}", records, actions
    server.shutdown()
    server.server_close()


def wait_for(app, predicate):
    """处理Qt事件直到异步任务完成或超时。"""
    deadline = time.monotonic() + 3
    while not predicate() and time.monotonic() < deadline:
        app.processEvents()
        time.sleep(0.01)
    assert predicate()


def select_file(window, index=0, task_index=0):
    """从真实任务模型选择会话，再在文件模型中选择文件。"""
    task = window._visible_tasks[task_index]
    position = window.task_model.positions[task.key]
    window.tasks.setCurrentIndex(window.task_model.index(position, 0))
    window.files.setCurrentIndex(window.file_model.index(index, 0))
    assert window.selected_record() is not None
    return window.file_model.rows[index]


@pytest.mark.integration
def test_file_api_download_and_original_boundary(media_api, tmp_path: Path):
    """原片不可下载；处理版通过API保存，重建保留原片ID。"""
    url, records, actions = media_api
    client = MediaClient(url)
    with pytest.raises(ValueError, match="原始缓存"):
        client.download(records[0], tmp_path / "raw.mp4")
    target = tmp_path / "photo.jpg"
    client.download(records[1], target)
    assert target.read_bytes() == b"processed-content"
    assert not target.with_name("photo.jpg.part").exists()
    client.request("/api/rebuild", {"id": records[0]["id"]})
    assert actions == [("/api/rebuild", {"id": "raw"})]
    assert "按策略清理" in record_basis(records[0])
    assert "缺失" not in record_basis(records[0])


@pytest.mark.integration
def test_file_window_async_filter_and_close(media_api):
    """飞机离线无关；筛选保持真实状态，关窗不发送停止请求。"""
    url, _records, actions = media_api
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url=url)
    window.show()
    heartbeat = []
    QTimer.singleShot(15, lambda: heartbeat.append(True))
    wait_for(app, lambda: window._received)
    assert heartbeat
    assert len(window._visible_tasks) == 2
    assert "1.0 KiB" in window.storage.text()
    assert window.task_model.entries[0] == "2026-10-22"
    selected = window.selected_record()["id"]
    date_index = window.task_model.index(0, 0)
    rectangle = window.tasks.visualRect(date_index)
    QTest.mouseClick(window.tasks.viewport(), Qt.MouseButton.LeftButton, pos=rectangle.center())
    assert window.task_model.entries[1] == "2026-10-21"
    assert window.selected_record()["id"] == selected
    QTest.mouseClick(window.tasks.viewport(), Qt.MouseButton.LeftButton, pos=rectangle.center())
    assert window.task_model.entries[1].key == ("uav001", "task-a")
    assert "任务 0" not in window.task_model.index(1, 0).data()
    assert not window.save_button.isEnabled() and window.rebuild_action.isEnabled()
    window.aircraft.setCurrentIndex(window.aircraft.findData("uav002"))
    assert len(window._visible_tasks) == 1
    assert window.save_button.isEnabled() and not window.rebuild_action.isVisible()
    assert window.file_model.rows[0].title == "照片"
    assert window.file_model.rows[0].variant == "实时处理版"
    window.search.setText("找不到的文件")
    wait_for(app, lambda: not window._visible_tasks)
    assert window.task_title.text() == "没有匹配的任务"
    window.close()
    assert not window._timer.isActive()
    assert actions == []


def test_file_manager_page_preserves_filters(monkeypatch):
    """切换工作区不重建文件页，不影响连接或当前筛选。"""
    from tests.support.qt import _FakeEnvironment, _close_window, _operational_snapshot, _window

    monkeypatch.setattr(FileManagerWindow, "refresh", lambda self: None)
    environment = _FakeEnvironment()
    window, _ros = _window(_operational_snapshot(armed=False), environment=environment)
    try:
        window.file_manager_button.click()
        files = window._tool_pages["files"]
        assert files.isVisible() and not files.isWindow()
        assert not hasattr(files, "outer_window_frame")
        files.search.setText("task-a")
        window.flight_panel_button.click()
        assert not files.isVisible()
        window.file_manager_button.click()
        assert window._tool_pages["files"] is files and files.search.text() == "task-a"
        assert environment.cleanup_calls == 0
    finally:
        _close_window(window)


def test_file_manager_fits_scaled_screen(monkeypatch):
    """1366×768 在 150% 缩放下可浏览三栏并实际点击工具栏、文件操作及窗口控制。"""
    from video_service.file_manager_app import PANEL_STYLE_SHEET

    actions = []
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda self: actions.append("refresh"))
    monkeypatch.setattr(FileManagerWindow, "_open_storage_directory", lambda self: actions.append("storage"))
    monkeypatch.setattr(FileManagerWindow, "_open_media", lambda self: actions.append("open"))
    monkeypatch.setattr(FileManagerWindow, "_save_file", lambda self: actions.append("save"))
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    window.setStyleSheet(PANEL_STYLE_SHEET)
    window.resize(911, 512)
    monkeypatch.setattr(window._client, "preview", lambda _record: b"")
    window._finish_refresh({"records": [{
        "id": "offline", "aircraft_id": "uav002", "session_id": "session",
        "kind": "image", "variant": "experiment", "state": "ready",
        "created_at": "2026-10-21T10:00:00", "path": "/media/photo.jpg",
    }]}, "")
    try:
        window.show()
        app.processEvents()
        assert window.width() == 911 and window.height() == 512
        for button in (
            window.refresh_button, window.storage_button, window.close_button,
            window.open_button, window.save_button, window.more_button,
        ):
            assert button.isVisible()
            assert button.isEnabled()
            assert window.rect().contains(button.mapTo(window, button.rect().topLeft()))
            assert window.rect().contains(button.mapTo(window, button.rect().bottomRight()))
            assert window.childAt(button.mapTo(window, button.rect().center())) is button
        assert window.tasks.isVisible() and window.files.isVisible() and window.preview.isVisible()
        assert window.preview.visibleRegion().boundingRect() == window.preview.rect()
        assert window.preview.mapTo(window, window.preview.rect().bottomLeft()).y() < (
            window.filename.mapTo(window, window.filename.rect().topLeft()).y()
        )
        actions.clear()
        for button in (window.refresh_button, window.storage_button, window.open_button, window.save_button):
            QTest.mouseClick(button, Qt.MouseButton.LeftButton)
        assert actions == ["refresh", "storage", "open", "save"]
        cancel, _ = window._begin_download()
        window._download_progress(window._download_id, 1, 10)
        app.processEvents()
        assert window.cancel_button.isVisible()
        assert window.childAt(window.cancel_button.mapTo(
            window, window.cancel_button.rect().center()
        )) is window.cancel_button
        QTest.mouseClick(window.cancel_button, Qt.MouseButton.LeftButton)
        assert cancel.is_set()
        QTest.mouseClick(window.close_button, Qt.MouseButton.LeftButton)
        assert not window.isVisible() and not window._timer.isActive()
    finally:
        window.close()


@pytest.mark.integration
@pytest.mark.real_media_http
def test_camera_media_status_async_context_and_parent_close(media_api):
    """状态组件复用inventory并传递任务筛选，关父面板仅停轮询。"""
    import sys
    from unittest.mock import patch
    from PySide6.QtWidgets import QWidget
    from video_service.camera_app.media_status import GroundMediaStatus

    url, _records, actions = media_api
    app = QApplication.instance() or QApplication([])
    parent = QWidget()
    status = GroundMediaStatus(parent, api_url=url)
    parent.show()
    wait_for(app, lambda: bool(status._inventory))
    assert "原片缓存" in status.video_status.text()
    assert "按策略清理" in status.video_status.text()
    status.set_context("uav001", "task-a")
    assert status.files_button.text() == "查看本次任务文件"
    with patch(
        "video_service.camera_app.media_status.QProcess.startDetached",
        return_value=(True, 4323),
    ) as launch:
        status.files_button.click()
    expected = Path(__file__).resolve().parents[2] / "video_service/file_manager.py"
    launch.assert_called_once_with(
        sys.executable,
        [str(expected), "--aircraft-id", "uav001", "--session-id", "task-a"],
        str(expected.parent),
    )
    status._completed({"streams": [{"aircraft_id": "uav001", "session_id": "task-a", "state": "recording", "url": "rtsp://ground/uav001/rectified", "error": "已知中断"}], "records": [
        {"aircraft_id": "uav001", "session_id": "task-a", "kind": "video",
         "variant": "experiment", "state": "needs_attention", "error": "录像交付终止"},
    ], "error": "磁盘异常"}, "")
    assert "录制中" in status.stream_status.text()
    assert "rtsp://ground" in status.stream_status.text()
    assert "已知中断" in status.error_status.text()
    assert "磁盘异常" in status.error_status.text()
    assert "实时处理版" in status.video_status.text()
    assert "交付终止，需人工处理" in status.video_status.text()
    assert "1 条录像异常" in status.summary.text()
    status._completed({}, "服务离线")
    assert "服务离线" in status.error_status.text()
    assert "录制中" in status.stream_status.text()
    parent.close()
    assert not status._timer.isActive()
    assert actions == []


@pytest.mark.integration
def test_file_window_initial_mission_filter(media_api):
    """摄像头快捷入口在第一次inventory读取时应用任务筛选。"""
    url, _records, _actions = media_api
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url=url, aircraft_id="uav002", session_id="task-b")
    wait_for(app, lambda: window._received)
    assert window.aircraft.currentData() == "uav002"
    assert window.search.text() == "task-b"
    assert len(window._visible_tasks) == 1
    window.close()


def test_file_window_keeps_available_video_with_retained_original(monkeypatch):
    """实时成品优先显示真实大小，机载原片占位保留且不会重复出现。"""
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    processed = {"id": "live", "original_id": "original", "aircraft_id": "uav002",
                 "session_id": "task-a", "kind": "video", "variant": "experiment",
                 "state": "incomplete", "path": "/media/local.mkv", "processed_size": 1024,
                 "size": 0, "download_url": "/api/file?id=live"}
    original = dict(processed, id="original", original_id="", variant="original",
                    state="retained", path="", original_path="", download_url="", processed_size=0)
    photo = dict(processed, id="photo", kind="image", original_id="", state="ready")
    try:
        for records in ([processed, photo, original], [original, processed, photo]):
            window._completed("refresh", {"records": records}, "")
            item = select_file(window)
            assert [row.key[0] for row in window.file_model.rows] == ["live", "original", "photo"]
            assert item.title == "任务录像"
            assert item.status == "可下载 · 不完整"
            assert "1.0 KiB" in window.file_detail.text()
            select_file(window, 1)
            assert "未入库" in window.file_detail.text()
            select_file(window)
            assert window.open_button.isEnabled()
            select_file(window, 1)
            assert not window.open_button.isEnabled()
    finally:
        window.close()
        app.processEvents()


def test_file_window_groups_by_task_time_and_keeps_filters_on_refresh(monkeypatch):
    """较晚重建的旧录像可按两种日期分别查找，轮询维持当前选择。"""
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    live = {"id": "live", "aircraft_id": "uav002", "session_id": "mission-20261130-181740",
            "kind": "video", "variant": "experiment", "state": "ready",
            "created_at": "2026-11-30T18:17:43", "download_url": "/api/file?id=live"}
    old = dict(live, id="rebuilt", session_id="mission-20261116-092120", variant="rebuilt",
               created_at="2026-11-30T19:00:00")
    photo = dict(live, id="photo", kind="image", created_at="2026-11-30T18:19:00")
    other = dict(live, id="other", aircraft_id="uav001", session_id="mission-20261130-170128")
    records = [old, photo, other, live]
    try:
        window._completed("refresh", {"records": records}, "")
        assert len(window._visible_tasks) == 3
        assert [select_file(window, task_index=i).key[0] for i in range(3)] == ["live", "other", "rebuilt"]
        select_file(window)
        assert [row.key[0] for row in window.file_model.rows] == ["live", "photo"]
        new = dict(live, id="new", session_id="mission-20261130-182000")
        window._completed("refresh", {"records": [*records, new]}, "")
        assert window._visible_tasks[0].key[1] == new["session_id"]
        assert window.selected_record()["id"] == "live"
        window.date.setCurrentIndex(window.date.findData("2026-11-16"))
        assert window.selected_record()["id"] == "rebuilt"
        window.date_kind.setCurrentIndex(1)
        window.date.setCurrentIndex(window.date.findData("2026-11-30"))
        assert any(task.key[1] == old["session_id"] for task in window._visible_tasks)
        window.aircraft.setCurrentIndex(window.aircraft.findData("uav001"))
        assert window.selected_record()["id"] == "other"
    finally:
        window.close()
        app.processEvents()


def test_file_window_refresh_reuses_cells_and_preserves_selection(monkeypatch):
    """轮询不重建整表，状态变化只更新单元格并保留选择与列宽。"""
    from PySide6.QtWidgets import QHeaderView

    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    records = [
        {"id": str(index), "aircraft_id": "uav002", "session_id": "task-a",
         "kind": "video", "variant": "experiment", "state": "recording",
         "created_at": 1793150000, "path": f"/media/processed/{index}.mp4"}
        for index in range(300)
    ]
    try:
        window._completed("refresh", {"records": records, "deliveries": [
            {"aircraft_id": "uav002", "session_id": "task-a", "state": "failed", "error": "已超时"},
        ]}, "")
        item = select_file(window, 150)
        assert window.file_model.rowCount() == len(records)
        window.files.setColumnWidth(1, 312)
        resets = []
        window.file_model.modelReset.connect(lambda: resets.append(True))
        window._completed("refresh", {"records": [dict(record) for record in records]}, "")
        assert not resets
        assert window.file_model.rows[150] is item
        updated = [dict(record) for record in records]
        updated[150]["state"] = "ready"
        window._completed("refresh", {"records": updated}, "")
        assert len(resets) == 1
        assert window.selected_record()["id"] == "150"
        assert window.file_model.index(window.files.currentIndex().row(), 3).data() == "可下载"
        assert window.files.columnWidth(1) == 312
        assert window.files.horizontalHeader().sectionResizeMode(1) == QHeaderView.ResizeMode.Interactive
    finally:
        window.close()
        app.processEvents()


def test_file_window_inventory_insert_delete_reorder_preserves_identity(monkeypatch):
    """库存结构变化按 ID 保留文件节点和选中记录。"""
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    records = [{"id": identity, "aircraft_id": "uav001", "kind": "image",
                "variant": "experiment", "state": "ready", "path": f"/{identity}.jpg"}
               for identity in ("a", "b", "c", "d")]
    try:
        window._completed("refresh", {"records": records}, "")
        select_file(window, 2)
        inserted = dict(records[0], id="x", path="/x.jpg")
        window._completed("refresh", {"records": [inserted, records[1], records[2]]}, "")
        assert {row.key[0] for row in window.file_model.rows} == {"x", "b", "c"}
        assert window.selected_record()["id"] == "c"
        records[2]["state"] = "failed"
        window._completed("refresh", {"records": [records[2], inserted, records[1]]}, "")
        assert window.selected_record()["id"] == "c"
        assert window.file_model.rows[window.files.currentIndex().row()].status == "失败"
        assert not window.save_button.isEnabled()
    finally:
        window.close()
        app.processEvents()


def test_file_window_only_displays_selected_task_files(monkeypatch):
    """文件模型只接收当前任务的行，切换飞机后操作指向当前文件。"""
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    records = [{"id": str(index), "aircraft_id": "uav002" if index == 19 else "uav001",
                "kind": "image", "variant": "experiment", "state": "ready",
                "path": f"/{index}.jpg"} for index in range(20)]
    try:
        window._completed("refresh", {"records": records}, "")
        assert len(window._visible_tasks) == 2
        assert window.file_model.rowCount() == 19
        window.aircraft.setCurrentIndex(window.aircraft.findData("uav002"))
        app.processEvents()
        assert len(window._visible_tasks) == 1
        assert window.file_model.rowCount() == 1
        assert window.selected_record()["id"] == "19"
        assert window.save_button.isEnabled()
        window.aircraft.setCurrentIndex(0)
        assert len(window._visible_tasks) == 2
        assert window.selected_record()["id"] == "19"
        window.close()
        app.processEvents()
        assert not window._timer.isActive()
    finally:
        window.close()
        app.processEvents()


def test_file_window_directory_probe_runs_only_on_click_in_worker(monkeypatch, tmp_path):
    """选中行不探测文件系统，慢挂载点目录检查不阻塞Qt事件循环。"""
    from PySide6.QtGui import QDesktopServices

    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    entered, release = threading.Event(), threading.Event()
    opened, probes, heartbeat = [], [], []
    original_is_dir = Path.is_dir

    def slow_is_dir(path):
        """让选定目录模拟等待挂载点，记录调用线程。"""
        if path == tmp_path:
            probes.append(threading.get_ident())
            entered.set()
            release.wait(2)
        return original_is_dir(path)

    monkeypatch.setattr(Path, "is_dir", slow_is_dir)
    monkeypatch.setattr(QDesktopServices, "openUrl", lambda url: opened.append(url.toLocalFile()) or True)
    try:
        window._completed("refresh", {"records": [{
            "id": "video", "variant": "experiment", "kind": "video", "state": "ready",
            "path": str(tmp_path / "video.mp4"),
        }]}, "")
        select_file(window)
        assert not probes
        window.directory_action.trigger()
        QTimer.singleShot(0, lambda: heartbeat.append(True))
        wait_for(app, lambda: entered.is_set() and bool(heartbeat))
        assert len(probes) == 1
        assert probes[0] != threading.get_ident()
        assert not opened
        release.set()
        wait_for(app, lambda: bool(opened))
        assert opened == [str(tmp_path)]
    finally:
        release.set()
        window.close()
        app.processEvents()


def test_file_window_opens_configured_storage_without_selected_file(monkeypatch, tmp_path):
    """总存储目录取本机配置，无需选中文件或等后台响应。"""
    from PySide6.QtGui import QDesktopServices

    directory = tmp_path / "media"
    directory.mkdir()
    config = tmp_path / "media.json"
    config.write_text(json.dumps({"root": str(directory)}), encoding="utf-8")
    monkeypatch.setenv("GROUND_MEDIA_CONFIG", str(config))
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    opened = []
    monkeypatch.setattr(QDesktopServices, "openUrl", lambda url: opened.append(url.toLocalFile()) or True)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    try:
        assert window.selected_record() is None
        assert window.storage_button.isEnabled()
        window.storage_button.click()
        wait_for(app, lambda: bool(opened))
        assert opened == [str(directory)]
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("action", ["directory", "open"])
@pytest.mark.integration
def test_file_window_reports_desktop_failure_across_refresh(media_api, monkeypatch, tmp_path, action):
    """真实按钮完成目录检查/下载后，桌面拒绝打开应可见且不被轮询覆盖。"""
    from PySide6.QtGui import QDesktopServices

    url, records, _actions = media_api
    records[:] = [{
        "id": "video", "variant": "experiment", "kind": "video", "state": "ready",
        "path": str(tmp_path / "video.mp4"),
    }]
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "cache"))
    opened = []
    monkeypatch.setattr(QDesktopServices, "openUrl", lambda target: opened.append(target.toLocalFile()) or False)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url=url)
    try:
        wait_for(app, lambda: window._received)
        select_file(window)
        button = window.directory_action if action == "directory" else window.open_button
        assert button.isEnabled()
        (button.trigger if action == "directory" else button.click)()
        assert action in window._busy
        assert "正在" in window.message.text()
        wait_for(app, lambda: bool(opened) and action not in window._busy)
        assert "失败" in window.message.text()
        assert opened[0] in window.message.text()
        failure = window.message.text()
        window.refresh()
        wait_for(app, lambda: "refresh" not in window._busy)
        assert window.message.text() == failure
        assert button.isEnabled()
        if action == "open":
            assert Path(opened[0]).read_bytes() == b"processed-content"
    finally:
        window.close()
        app.processEvents()


def test_file_window_directory_error_remains_visible(monkeypatch, tmp_path):
    """不存在的后台目录通过按钮报错，自动刷新仍保留该错误。"""
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    inventory = {"records": [{
        "id": "video", "variant": "experiment", "kind": "video", "state": "ready",
        "path": str(tmp_path / "absent" / "video.mp4"),
    }]}
    try:
        window._completed("refresh", inventory, "")
        select_file(window)
        window.directory_action.trigger()
        wait_for(app, lambda: "directory" not in window._busy)
        assert "本机不存在该目录" in window.message.text()
        failure = window.message.text()
        window._completed("refresh", inventory, "")
        assert window.message.text() == failure
        window._completed("refresh", None, "后台离线")
        assert window.message.text() == failure
        assert "后台离线" in window.refresh_status.text()
    finally:
        window.close()
        app.processEvents()


def test_file_window_video_cache_error_is_reported(monkeypatch, tmp_path):
    """缓存目录无法创建时仍回到UI报错，而非槽函数抛错后无反馈。"""
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    blocked_cache = tmp_path / "cache-file"
    blocked_cache.write_text("not a directory", encoding="utf-8")
    monkeypatch.setenv("XDG_CACHE_HOME", str(blocked_cache))
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    try:
        window._completed("refresh", {"records": [{
            "id": "video", "variant": "experiment", "kind": "video", "state": "ready",
            "path": str(tmp_path / "video.mp4"),
        }]}, "")
        select_file(window)
        window.open_button.click()
        wait_for(app, lambda: "open" not in window._busy)
        assert "失败" in window.message.text()
        assert str(blocked_cache) in window.message.text()
        assert window.open_button.isEnabled()
    finally:
        window.close()
        app.processEvents()


@pytest.mark.integration
def test_inventory_unix_date_processed_size_and_cache_cleanup(media_api, monkeypatch):
    """真实合同使用UTC Unix时间及处理版大小，机载缓存删除按策略清理。"""
    from datetime import datetime, timezone
    from video_service.file_manager_app import format_created_at, state_label

    url, records, _actions = media_api
    with monkeypatch.context() as timezone_environment:
        timezone_environment.setenv("TZ", "Asia/Shanghai")
        time.tzset()
        try:
            timestamp = datetime(2026, 10, 21, 16, 30, tzinfo=timezone.utc).timestamp()
            records[0].update(created_at=timestamp, size=1024, processed_size=2048)
            records[1].update(created_at=timestamp, size=0, processed_size=4096, cache_state="deleted", state="incomplete")
            assert format_created_at(timestamp) == "2026-10-22 00:30:00"
            assert format_created_at("2026-10-21T16:30:00Z") == "2026-10-22 00:30:00"
            assert format_created_at("2026-10-22T00:30:00") == "2026-10-22 00:30:00"
            app = QApplication.instance() or QApplication([])
            window = FileManagerWindow(api_url=url)
            wait_for(app, lambda: window._received)
            window.date.setCurrentIndex(window.date.findData("2026-10-22"))
            assert len(window._visible_tasks) == 2
            select_file(window)
            assert "1.0 KiB" in window.file_detail.text()
            item = select_file(window, task_index=1)
            assert "4.0 KiB" in window.file_detail.text()
            assert item.time == "2026-10-22 00:30:00"
            assert "机载缓存：按策略清理" in record_basis(records[1])
            assert "缺失" not in record_basis(records[1])
            assert state_label("incomplete") == "录像已知不完整"
            assert state_label("held") == "原片暂存，按需上传"
            assert state_label("retained") == "无需上传，保留原片"
            assert state_label("needs_attention") == "交付终止，需人工处理"
            assert "机载缓存：机载保留" in record_basis({"cache_state": "retained"})
            stopped = record_basis({"state": "needs_attention", "error": "磁盘已满"})
            assert "交付终止，需人工处理" in stopped
            assert "磁盘已满" in stopped
            window.search.setText("2026-10-21")
            wait_for(app, lambda: not window._visible_tasks)
            window.close()
        finally:
            # monkeypatch退出后恢复系统本地时区转换。
            timezone_environment.undo()
            time.tzset()


def test_file_window_previews_only_latest_selection_and_caches(monkeypatch):
    """慢预览完成后只加载最新选择，返回已浏览文件直接命中缓存。"""
    from PySide6.QtCore import QByteArray, QBuffer, QIODevice
    from PySide6.QtGui import QImage

    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    entered, release = threading.Event(), threading.Event()
    calls = []
    image = QImage(12, 8, QImage.Format.Format_RGB32)
    image.fill(Qt.GlobalColor.blue)
    data = QByteArray()
    output = QBuffer(data)
    output.open(QIODevice.OpenModeFlag.WriteOnly)
    assert image.save(output, "PNG")
    encoded = bytes(data)

    def preview(record):
        """Block the first decode so two newer choices are queued."""
        calls.append(record["id"])
        if len(calls) == 1:
            entered.set()
            release.wait(2)
        return encoded

    monkeypatch.setattr(window._client, "preview", preview)
    records = [{"id": identity, "aircraft_id": "uav002", "session_id": "preview",
                 "kind": "image", "variant": "experiment", "state": "ready"} for identity in ("a", "b", "c")]
    try:
        window._completed("refresh", {"records": records}, "")
        wait_for(app, entered.is_set)
        select_file(window, 1)
        select_file(window, 2)
        release.set()
        wait_for(app, lambda: calls == ["a", "c"] and not window._preview_image.isNull())
        select_file(window, 0)
        assert not window._preview_image.isNull()
        assert calls == ["a", "c"]
    finally:
        release.set()
        window.close()
        app.processEvents()


@pytest.mark.integration
def test_file_download_cancellation_keeps_existing_destination(media_api, tmp_path):
    """Cancel from observed progress and preserve the older destination."""
    from video_service.file_manager_app import _DownloadCancelled

    url, records, _actions = media_api
    client = MediaClient(url)
    target = tmp_path / "photo.jpg"
    target.write_bytes(b"existing")
    cancel = threading.Event()

    def progress(done, _total):
        """Cancel after the first data block was written."""
        if done:
            cancel.set()

    with pytest.raises(_DownloadCancelled):
        client.download(records[1], target, progress=progress, cancel=cancel)
    assert target.read_bytes() == b"existing"
    assert list(tmp_path.iterdir()) == [target]


def test_large_inventory_decoder_preserves_nested_and_unicode_values(monkeypatch):
    """Large payloads keep the standard JSON contract and reject trailing delimiters."""
    from video_service import file_manager_app

    monkeypatch.setattr(file_manager_app, "_LARGE_INVENTORY_BYTES", 1)
    data = {"records": [{"filename": "素材]\n.mp4", "metadata": {"reports": ["a", "b"]}}],
            "storage": {"bytes": 3}, "deliveries": [], "error": ""}
    assert file_manager_app._decode_inventory(json.dumps(data, indent=2, ensure_ascii=False).encode()) == data
    with pytest.raises(json.JSONDecodeError):
        file_manager_app._decode_inventory(b'{"records": [],}')
