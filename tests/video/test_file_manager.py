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
    """展开一场任务并选中其中的文件。"""
    task = window.tree.topLevelItem(task_index)
    task.setExpanded(True)
    item = task.child(index)
    assert item is not None
    window.tree.setCurrentItem(item)
    return item


def child_ids(task):
    """读取展开组中的实际文件标识。"""
    return [task.child(index).data(0, Qt.ItemDataRole.UserRole)[0] for index in range(task.childCount())]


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
    wait_for(app, lambda: bool(window._rows))
    assert heartbeat
    assert window.mission.currentText() == "全部任务"
    assert window.tree.topLevelItemCount() == 2
    assert all(not window.tree.topLevelItem(i).isExpanded() for i in range(2))
    assert "1.0 KiB" in window.storage.text()
    task = window.tree.topLevelItem(0)
    assert task.childCount() == 0
    rectangle = window.tree.visualItemRect(task)
    QTest.mouseClick(window.tree.viewport(), Qt.MouseButton.LeftButton, pos=rectangle.center())
    assert task.isExpanded() and task.childCount() == 1
    assert not window.save_button.isEnabled() and not window.rebuild_button.isEnabled()
    select_file(window)
    assert not window.save_button.isEnabled()
    assert window.rebuild_button.isEnabled()
    window.aircraft.setCurrentIndex(window.aircraft.findData("uav002"))
    assert window.tree.topLevelItemCount() == 1
    item = select_file(window)
    assert window.save_button.isEnabled()
    assert not window.rebuild_button.isEnabled()
    assert item.text(2) == "图片"
    assert item.text(3) == "实时处理版"
    window.date.setText("2026-10-22")
    assert window.tree.topLevelItemCount() == 0
    window.close()
    assert not window._timer.isActive()
    assert actions == []


def test_file_manager_launcher_is_independent():
    """主窗口以项目Python启动独立文件面板，不触发环境清理。"""
    import sys
    from unittest.mock import patch

    from ground_station_core.config import PROJECT_ROOT
    from tests.support.qt import _FakeEnvironment, _close_window, _operational_snapshot, _window

    environment = _FakeEnvironment()
    window, _ros = _window(_operational_snapshot(armed=False), environment=environment)
    try:
        with patch(
            "ground_station_core.qt_ui.main_window.QProcess.startDetached",
            return_value=(True, 4322),
        ) as start_detached:
            window.file_manager_button.click()
        panel_script = PROJECT_ROOT / "video_service/file_manager.py"
        start_detached.assert_called_once_with(
            sys.executable, [str(panel_script)], str(panel_script.parent)
        )
        assert environment.cleanup_calls == 0
    finally:
        _close_window(window)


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
    wait_for(app, lambda: bool(window._rows))
    assert window.aircraft.currentData() == "uav002"
    assert window.mission.currentData() == "task-b"
    assert window.tree.topLevelItemCount() == 1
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
            assert child_ids(item.parent()) == ["live", "original", "photo"]
            assert item.text(2) == "视频"
            assert item.text(5) == "可下载（录像不完整）"
            assert item.text(6) == "1.0 KiB"
            assert item.parent().child(1).text(6) == "未入库"
            assert window.open_button.isEnabled()
            select_file(window, 1)
            assert not window.open_button.isEnabled()
    finally:
        window.close()
        app.processEvents()


def test_file_window_groups_by_task_time_and_keeps_filters_on_refresh(monkeypatch):
    """较晚重建的旧录像仍属于旧任务，最新任务筛选只显示本组。"""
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
        assert window.mission.currentText() == "全部任务"
        assert window.tree.topLevelItemCount() == 3
        assert [select_file(window, task_index=i).data(0, Qt.ItemDataRole.UserRole)[0]
                for i in range(3)] == ["live", "other", "rebuilt"]
        live_item = select_file(window)
        assert child_ids(live_item.parent()) == ["live", "photo"]
        new = dict(live, id="new", session_id="mission-20261130-182000")
        window._completed("refresh", {"records": [*records, new]}, "")
        assert window.mission.currentText() == "全部任务"
        assert window.tree.topLevelItem(0).toolTip(1) == new["session_id"]
        assert not window.tree.topLevelItem(0).isExpanded()
        assert window.selected_record()["id"] == "live"
        assert live_item.parent().isExpanded()
        window.mission.setCurrentIndex(window.mission.findText("最新任务"))
        assert window.tree.topLevelItemCount() == 1
        window.date.setText("2026-11-16")
        select_file(window)
        assert window.selected_record()["id"] == "rebuilt"
        window.date.clear()
        window.aircraft.setCurrentIndex(window.aircraft.findData("uav001"))
        select_file(window)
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
        task = window.tree.topLevelItem(0)
        assert task.childCount() == 0
        item = select_file(window, 150)
        assert task.childCount() == len(records)
        window.tree.setColumnWidth(1, 312)
        window._completed("refresh", {"records": [dict(record) for record in records]}, "")
        assert task.child(150) is item
        updated = [dict(record) for record in records]
        updated[150]["state"] = "ready"
        window._completed("refresh", {"records": updated}, "")
        assert task.child(150) is item
        assert item.text(5) == "保存完成"
        assert window.selected_record()["id"] == "150"
        assert window.tree.columnWidth(1) == 312
        assert window.tree.header().sectionResizeMode(1) == QHeaderView.ResizeMode.Interactive
        assert window.tree.updatesEnabled()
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
        preserved = select_file(window, 2)
        task = preserved.parent()
        inserted = dict(records[0], id="x", path="/x.jpg")
        window._completed("refresh", {"records": [inserted, records[1], records[2]]}, "")
        assert child_ids(task) == ["x", "b", "c"]
        assert task.child(2) is preserved
        assert window.selected_record()["id"] == "c"
        window._completed("refresh", {"records": [records[2], inserted, records[1]]}, "")
        assert window.selected_record()["id"] == "c"
        assert child_ids(task) == ["c", "x", "b"]
        records[2]["state"] = "failed"
        window._completed("refresh", {"records": [records[2], inserted, records[1]]}, "")
        assert task.child(0).text(5) == "失败"
        assert not window.save_button.isEnabled()
    finally:
        window.close()
        app.processEvents()


def test_file_window_only_materializes_expanded_task_files(monkeypatch):
    """大量文件折叠时仅创建任务节点，切换筛选后操作指向当前文件。"""
    monkeypatch.setattr(FileManagerWindow, "refresh", lambda _self: None)
    app = QApplication.instance() or QApplication([])
    window = FileManagerWindow(api_url="http://127.0.0.1:1")
    records = [{"id": str(index), "aircraft_id": "uav002" if index == 19 else "uav001",
                "kind": "image", "variant": "experiment", "state": "ready",
                "path": f"/{index}.jpg"} for index in range(20)]
    try:
        window._completed("refresh", {"records": records}, "")
        assert window.tree.topLevelItemCount() == 2
        assert all(window.tree.topLevelItem(i).childCount() == 0 for i in range(2))
        window.aircraft.setCurrentIndex(window.aircraft.findData("uav002"))
        app.processEvents()
        assert window.tree.topLevelItemCount() == 1
        select_file(window)
        assert window.selected_record()["id"] == "19"
        assert window.save_button.isEnabled()
        window.aircraft.setCurrentIndex(0)
        assert window.tree.topLevelItemCount() == 2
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
        window.directory_button.click()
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
        wait_for(app, lambda: bool(window._rows))
        select_file(window)
        button = window.directory_button if action == "directory" else window.open_button
        assert button.isEnabled()
        button.click()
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
        window.directory_button.click()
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
            wait_for(app, lambda: bool(window._rows))
            window.mission.setCurrentIndex(window.mission.findText("全部任务"))
            window.date.setText("2026-10-22")
            assert window.tree.topLevelItemCount() == 2
            assert select_file(window).text(6) == "1.0 KiB"
            item = select_file(window, task_index=1)
            assert item.text(6) == "4.0 KiB"
            assert item.text(0) == "2026-10-22 00:30:00"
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
            window.date.setText("2026-10-21")
            assert window.tree.topLevelItemCount() == 0
            window.close()
        finally:
            # monkeypatch退出后恢复系统本地时区转换。
            timezone_environment.undo()
            time.tzset()
