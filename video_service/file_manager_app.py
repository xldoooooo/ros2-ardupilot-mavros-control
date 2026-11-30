"""地面媒体库薄客户端：HTTP后台访问、飞机/任务筛选和处理版下载。"""

from __future__ import annotations

import json
import os
import threading
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable
from urllib.parse import urlencode, urljoin, urlsplit
from urllib.request import Request, urlopen

from PySide6.QtCore import QObject, Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QCloseEvent, QDesktopServices
from PySide6.QtWidgets import (
    QAbstractItemView, QComboBox, QFileDialog, QHBoxLayout, QHeaderView,
    QLabel, QLineEdit, QMainWindow, QMessageBox, QPushButton,
    QTreeWidget, QTreeWidgetItem, QVBoxLayout, QWidget,
)

from ground_station_core.qt_ui.window_chrome import ShadowWindowChromeMixin
from video_service.relay_config import project_path

# 后台默认端口；GROUND_MEDIA_CONFIG 可替换部署配置。
_DEFAULT_API_URL = "http://127.0.0.1:8090"
# 轮询与网络超时仅影响媒体功能，不阻塞 Qt 或飞控。
_REFRESH_INTERVAL_MS = 4000
_HTTP_TIMEOUT_SECONDS = 10
# 时间列在最左，任务标题与文件明细共用表头。
_COLUMNS = ("时间", "飞机 / 任务", "类型", "版本", "航点", "状态", "大小")
_COLUMN_WIDTHS = (210, 180, 75, 130, 75, 175, 105)
# 状态列悬停显示后台提供的错误或录像覆盖提示。
_STATUS_COLUMN = _COLUMNS.index("状态")
# 使用整数选项区分自动跟随最新任务、全部任务与具体会话字符串。
_LATEST_TASK = 0
# 未知时间排在已知时间之后，不显示为实际会话日期。
_UNKNOWN_TIME = datetime.min.replace(tzinfo=timezone.utc)
# 按钮动作提示独立于后台轮询，避免操作中和失败信息被定时刷新覆盖。
_ACTION_LABELS = {
    "refresh": "刷新列表", "directory": "打开文件所在目录", "storage_directory": "打开存储目录",
    "open": "下载处理版录像，完成后打开", "save": "下载处理版",
    "delete": "删除媒体", "rebuild": "提交原片重建",
}
# 显示实际记录状态，不把缓存清理等同于地面缺失。
_STATE_LABELS = {
    "pending": "待上传", "queued": "待上传", "uploading": "上传中",
    "uploaded": "已上传", "awaiting_ack": "等待入库确认", "confirmed": "已确认入库",
    "held": "原片暂存，按需上传", "needs_attention": "交付终止，需人工处理",
    "processing": "处理中", "rebuilding": "原片重建中", "recording": "录制中",
    "starting": "启动中", "saving": "封装保存中",
    "ready": "保存完成", "completed": "保存完成", "failed": "失败",
    "error": "异常", "interrupted": "录像已知中断", "missing": "文件缺失",
    "deleted": "已删除", "cleaned": "按策略清理", "expired": "按策略清理",
    "retained": "无需上传，保留原片", "present": "存在", "unknown": "未知",
    "incomplete": "录像已知不完整", "original_ready": "原片已入库",
    "processing_error": "处理失败", "retry": "上传失败待重试",
    "acknowledged": "已确认入库", "cache_deleted": "按策略清理",
}
# 复用窗口外框，保持文件窗口自身依赖轻量。
PANEL_STYLE_SHEET = """
QWidget { color: #182433; font-family: "Noto Sans CJK SC", sans-serif; font-size: 10pt; }
QMainWindow { background: transparent; }
QFrame#subpanelWindowFrame { background: #f7f8fa; border: 1px solid #8595a5; border-radius: 8px; }
QFrame#subpanelTitleBar { background: white; border-bottom: 1px solid #cfd6de; }
QPushButton, QComboBox, QLineEdit { min-height: 29px; padding: 3px 8px; }
QPushButton:disabled { color: #86909c; background: #edf0f3; }
QTreeWidget { background: white; border: 1px solid #cfd6de; }
"""


def _media_config() -> dict[str, Any]:
    """与地面媒体后台共用本机配置入口。"""
    config = project_path(os.environ.get(
        "GROUND_MEDIA_CONFIG",
        str(Path(__file__).resolve().parent.parent / "config/ground/media.json"),
    ))
    return json.loads(config.read_text(encoding="utf-8")) if config.exists() else {}


def configured_api_url() -> str:
    """读取地面媒体配置中的 API 地址，未配置时访问本机后台。"""
    return str(_media_config().get("api_url", _DEFAULT_API_URL)).rstrip("/")


def _local_storage_directory(api_url: str) -> str:
    """打开本机媒体配置的根目录，远端后台的目录需在对应主机打开。"""
    if urlsplit(api_url).hostname not in ("localhost", "127.0.0.1", "::1"):
        raise RuntimeError("媒体后台在其他主机，请在该主机打开存储目录")
    root = _media_config().get("root")
    if not root:
        raise RuntimeError("本机媒体配置未设置存储目录")
    directory = project_path(root)
    if not directory.is_dir():
        raise RuntimeError(f"本机不存在存储目录：{directory}")
    return str(directory)


def human_size(value: Any) -> str:
    """把记录字节数转换为便于比较的容量文字。"""
    try:
        size = float(value)
    except (TypeError, ValueError):
        return "未知"
    for unit in ("B", "KiB", "MiB", "GiB", "TiB"):
        if abs(size) < 1024 or unit == "TiB":
            return f"{size:.1f} {unit}"
        size /= 1024
    return "未知"


def state_label(value: Any) -> str:
    """保留未知后台状态，避免把新状态误报成成功。"""
    text = str(value or "unknown")
    return _STATE_LABELS.get(text, text)


def _media_time(value: Any) -> datetime | None:
    """解析 Unix 时间或带时区和不带时区的 ISO 时间。"""
    if value is None or value == "":
        return None
    try:
        return datetime.fromtimestamp(float(value), tz=timezone.utc)
    except (TypeError, ValueError, OverflowError, OSError):
        try:
            return datetime.fromisoformat(str(value).replace("Z", "+00:00")).astimezone()
        except (ValueError, OverflowError, OSError):
            return None


def format_created_at(value: Any) -> str:
    """将记录时间显示为系统本地时间，保留旧记录的非标准日期。"""
    moment = _media_time(value)
    if moment is None:
        return "未知" if value is None or value == "" else str(value)
    return moment.astimezone().strftime("%Y-%m-%d %H:%M:%S")


def record_basis(record: dict[str, Any]) -> str:
    """仅依据后台提供的信息显示缺失、错误或缓存关系。"""
    details = [str(record[key]) for key in ("error", "missing_reason", "interruption") if record.get(key)]
    state = str(record.get("state", "unknown"))
    if state in (
        "pending", "queued", "uploading", "failed", "error", "interrupted", "missing",
        "deleted", "incomplete", "processing_error", "retry", "needs_attention",
    ):
        details.append(state_label(state))
    cache = str(record.get("cache_state", "unknown"))
    # 缓存是否保留与上传是否需要是两种状态，兼容旧库存记录。
    cache_label = {"deleted": "按策略清理", "retained": "机载保留"}.get(cache, state_label(cache))
    details.append(f"机载缓存：{cache_label}")
    return "；".join(dict.fromkeys(details))


def record_size(record: dict[str, Any]) -> str:
    """区分未入库的原片占位与已保存文件的实际大小。"""
    if record.get("variant") == "original":
        size = record.get("size")
        if record.get("state") in ("held", "retained") and not record.get("original_path") and not size:
            return "未入库"
        return human_size(size)
    return human_size(record.get("processed_size", record.get("size")))


def _videos_with_originals(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """把机载保留的原片放在关联的可下载录像下方。"""
    downloadable = {record.get("original_id") for record in records
                    if record.get("kind") == "video" and record.get("download_url")}
    retained = {record["id"]: record for record in records
                if record.get("id") and record["id"] in downloadable
                and record.get("variant") == "original" and record.get("state") == "retained"
                and not record.get("original_path")}
    if not retained:
        return records
    moved_ids = set(retained)
    ordered = []
    for record in records:
        if record.get("id") in moved_ids:
            continue
        ordered.append(record)
        if record.get("kind") == "video" and record.get("download_url"):
            original = retained.pop(record.get("original_id"), None)
            if original is not None:
                ordered.append(original)
    return ordered


def _task_start(session: str, records: list[dict[str, Any]]) -> datetime | None:
    """以任务开始时间排序，避免上传或重建时间把旧任务挪到前面。"""
    starts = [_media_time((record.get("metadata") or {}).get("started_at")) for record in records]
    known_start = min((value for value in starts if value is not None), default=None)
    if known_start is not None:
        return known_start
    if session.startswith("mission-"):
        try:
            return datetime.strptime(session, "mission-%Y%m%d-%H%M%S").astimezone()
        except ValueError:
            pass
    times = [_media_time(record.get("created_at")) for record in records]
    return min((value for value in times if value is not None), default=None)


def _task_records(records: list[dict[str, Any]]) -> list[tuple[dict[str, Any], str]]:
    """按飞机和会话分组，将最新任务和可下载录像排在前面。"""
    groups: dict[tuple[str, str], list[dict[str, Any]]] = {}
    for record in records:
        key = (str(record.get("aircraft_id") or "未知"), str(record.get("session_id") or "未知"))
        groups.setdefault(key, []).append(record)

    def media_order(record: dict[str, Any]) -> tuple[bool, bool, datetime]:
        """同一任务先列录像成品，再按文件时间倒序。"""
        video = record.get("kind") == "video"
        created_at = _media_time(record.get("created_at")) or _UNKNOWN_TIME
        return video and bool(record.get("download_url")), video, created_at

    tasks = [(_task_start(session, group), group) for (_, session), group in groups.items()]
    tasks.sort(key=lambda task: task[0] or _UNKNOWN_TIME, reverse=True)
    ordered = []
    for start, group in tasks:
        task_time = start.astimezone().strftime("%Y-%m-%d %H:%M:%S") if start else ""
        group.sort(key=media_order, reverse=True)
        ordered.extend((record, task_time) for record in _videos_with_originals(group))
    return ordered


@dataclass(frozen=True)
class _MediaRow:
    """缓存纯数据格式，后台准备时不访问 Qt 对象。"""

    key: tuple[str, int]
    record: dict[str, Any]
    values: tuple[str, ...]
    aircraft: str
    mission: str
    task_time: str


def _prepare_rows(records: list[dict[str, Any]], previous: list[_MediaRow]) -> list[_MediaRow]:
    """按记录标识复用未变化的数据，避免在 GUI 反复格式化整份库存。"""
    cached = {row.key: row for row in previous}
    occurrences: dict[str, int] = {}
    rows = []
    for record, task_time in _task_records(records):
        identity = str(record.get("id", ""))
        occurrence = occurrences.get(identity, 0)
        occurrences[identity] = occurrence + 1
        key = (identity, occurrence)
        old = cached.get(key)
        if old is not None and old.record == record and old.task_time == task_time:
            rows.append(old)
            continue
        variant = {"original": "原片", "experiment": "实时处理版", "rebuilt": "原片重建版"}.get(record.get("variant"), "—")
        kind = {"video": "视频", "image": "图片", "photo": "图片"}.get(record.get("kind"), "—")
        state = record.get("state")
        if record.get("download_url") and state in ("ready", "completed", "incomplete"):
            status = "可下载（录像不完整）" if state == "incomplete" else "可下载"
        elif state in ("held", "retained"):
            status = "原片在机载端" if not record.get("original_path") else "原片已入库"
        else:
            status = _STATE_LABELS.get(state, "未知")
        values = (
            format_created_at(record.get("created_at")), "", kind, variant,
            record.get("waypoint_index") or "—", status, record_size(record),
        )
        rows.append(_MediaRow(key, dict(record), tuple(str(value) for value in values),
                              str(record.get("aircraft_id") or "未知"),
                              str(record.get("session_id") or "未知"), task_time))
    return rows


class MediaClient:
    """访问地面后台；不连接飞机或推断本地媒体目录。"""

    def __init__(self, api_url: str) -> None:
        """保存服务根地址。"""
        self.api_url = api_url.rstrip("/")

    def request(self, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        """读取列表或提交单文件管理动作。"""
        body = None if payload is None else json.dumps(payload).encode("utf-8")
        request = Request(self.api_url + path, data=body, headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=_HTTP_TIMEOUT_SECONDS) as response:
            result = json.load(response)
        if result.get("error") and path != "/api/media":
            raise RuntimeError(str(result["error"]))
        return result

    def file_url(self, record: dict[str, Any]) -> str:
        """仅给处理版生成后台下载地址，禁止对外下载原始缓存。"""
        if record.get("variant") == "original":
            raise ValueError("原始缓存仅供后台处理，不提供公开下载")
        path = str(record.get("download_url") or "/api/file?" + urlencode({"id": record["id"]}))
        return urljoin(self.api_url + "/", path)

    def download(self, record: dict[str, Any], destination: Path | None = None) -> Any:
        """后台读取图片或以暂存文件下载处理版，完成后原子发布。"""
        with urlopen(self.file_url(record), timeout=_HTTP_TIMEOUT_SECONDS) as response:
            if destination is None:
                return response.read()
            partial = destination.with_name(destination.name + ".part")
            try:
                with partial.open("wb") as output:
                    while chunk := response.read(1024 * 1024):
                        output.write(chunk)
                partial.replace(destination)
            except Exception:
                partial.unlink(missing_ok=True)
                raise
        return str(destination)


class _WorkerBridge(QObject):
    """把后台 HTTP 结果送回 Qt 主线程。"""

    done = Signal(str, object, str)


class FileManagerWindow(ShadowWindowChromeMixin, QMainWindow):
    """独立文件窗口；后台服务与窗口具有不同生命周期。"""

    def __init__(
        self, *, api_url: str | None = None, aircraft_id: str = "", session_id: str = ""
    ) -> None:
        """构建界面并在后台轮询地面媒体服务。"""
        super().__init__()
        self._rows: list[_MediaRow] = []
        self._visible_tasks: dict[tuple[str, str], list[_MediaRow]] = {}
        self._visible_files: dict[tuple[str, int], dict[str, Any]] = {}
        self._busy: set[str] = set()
        self._closed = False
        self._initial_filters = {"aircraft_id": aircraft_id, "session_id": session_id}
        self._bridge = _WorkerBridge(self)
        self._bridge.done.connect(self._completed)
        config_error = ""
        try:
            self._client = MediaClient(api_url or configured_api_url())
        except Exception as exc:
            self._client = MediaClient(_DEFAULT_API_URL)
            config_error = f"配置读取失败，暂用本机默认地址：{exc}"
        self.setWindowTitle("地面媒体文件管理")
        self.resize(1080, 740)
        self._configure_window_chrome()
        self._build_ui()
        if config_error:
            self.refresh_status.setText(config_error)
        self._timer = QTimer(self)
        self._timer.setInterval(_REFRESH_INTERVAL_MS)
        self._timer.timeout.connect(self.refresh)
        self._timer.start()
        QTimer.singleShot(0, self.refresh)

    def _build_ui(self) -> None:
        """集中展示任务树、筛选和文件操作。"""
        root = QWidget()
        layout = QVBoxLayout(root)
        layout.addWidget(self._build_window_title_bar("文件管理"))
        filters = QHBoxLayout()
        self.aircraft = QComboBox()
        self.mission = QComboBox()
        self.date = QLineEdit()
        self.date.setPlaceholderText("任务日期，例如 2026-10-22")
        self.refresh_button = QPushButton("刷新")
        for label, widget in (("飞机", self.aircraft), ("任务", self.mission), ("任务日期", self.date)):
            filters.addWidget(QLabel(label))
            filters.addWidget(widget, 1)
        filters.addWidget(self.refresh_button)
        layout.addLayout(filters)
        storage_bar = QHBoxLayout()
        self.storage = QLabel("地面存储：未知")
        self.storage_button = QPushButton("打开存储目录")
        storage_bar.addWidget(self.storage, 1)
        storage_bar.addWidget(self.storage_button)
        layout.addLayout(storage_bar)
        self.tree = QTreeWidget()
        self.tree.setHeaderLabels(_COLUMNS)
        self.tree.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.tree.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.tree.setUniformRowHeights(True)
        self.tree.setExpandsOnDoubleClick(False)
        self.tree.header().setSectionResizeMode(QHeaderView.ResizeMode.Interactive)
        for column, width in enumerate(_COLUMN_WIDTHS):
            self.tree.setColumnWidth(column, width)
        layout.addWidget(self.tree, 1)
        actions = QHBoxLayout()
        self.open_button = QPushButton("打开录像")
        self.directory_button = QPushButton("打开所在目录")
        self.save_button = QPushButton("另存下载")
        self.delete_button = QPushButton("删除")
        self.rebuild_button = QPushButton("从原片整段重建")
        for button in (self.open_button, self.directory_button, self.save_button, self.delete_button, self.rebuild_button):
            actions.addWidget(button)
        layout.addLayout(actions)
        self.refresh_status = QLabel("正在读取任务…")
        self.refresh_status.setWordWrap(True)
        layout.addWidget(self.refresh_status)
        self.message = QLabel("点击任务行展开文件")
        self.message.setWordWrap(True)
        layout.addWidget(self.message)
        self.setCentralWidget(root)
        self.refresh_button.clicked.connect(self.refresh)
        self.aircraft.currentIndexChanged.connect(self._filter_records)
        self.mission.currentIndexChanged.connect(self._filter_records)
        self.date.textChanged.connect(self._filter_records)
        self.tree.itemSelectionChanged.connect(self._selection_changed)
        self.tree.itemClicked.connect(self._toggle_task)
        self.tree.itemExpanded.connect(self._fill_task)
        self.tree.itemCollapsed.connect(self._selection_changed)
        self.storage_button.clicked.connect(self._open_storage_directory)
        self.open_button.clicked.connect(self._open_video)
        self.directory_button.clicked.connect(self._open_directory)
        self.save_button.clicked.connect(self._save_file)
        self.delete_button.clicked.connect(self._delete_file)
        self.rebuild_button.clicked.connect(self._rebuild_file)
        self._selection_changed()

    def _run(self, name: str, action: Callable[[], Any]) -> None:
        """后台执行所有网络操作，关闭窗口也不停止服务。"""
        if name in self._busy or self._closed:
            return
        self._busy.add(name)
        if name != "refresh":
            self.message.setText(f"正在{_ACTION_LABELS.get(name, name)}…")
        self._selection_changed()
        bridge = self._bridge

        def worker() -> None:
            """把线程结果或错误交回 UI，容忍窗口已经销毁。"""
            result, error = None, ""
            try:
                result = action()
            except Exception as exc:
                error = str(exc)
            try:
                bridge.done.emit(name, result, error)
            except RuntimeError:
                pass

        threading.Thread(target=worker, name=f"media-files-{name}", daemon=True).start()

    def refresh(self) -> None:
        """异步刷新列表，失败时保留最近一次可见数据。"""
        previous = self._rows

        def read_inventory() -> dict[str, Any]:
            """网络线程顺带准备显示数据，下一次轮询复用本次缓存。"""
            result = self._client.request("/api/media")
            result["_prepared_rows"] = _prepare_rows(result.get("records", []), previous)
            return result

        self._run("refresh", read_inventory)

    def _completed(self, name: str, result: Any, error: str) -> None:
        """在 Qt 线程更新任务列表或操作结果。"""
        self._busy.discard(name)
        if self._closed:
            return
        if error:
            label = self.refresh_status if name == "refresh" else self.message
            suffix = "；列表保留上次读取结果" if name == "refresh" else ""
            label.setText(f"{_ACTION_LABELS.get(name, name)}失败：{error}{suffix}")
        elif name == "refresh":
            prepared = result.get("_prepared_rows")
            self._rows = prepared if prepared is not None else _prepare_rows(result.get("records", []), self._rows)
            storage = result.get("storage", {})
            maximum = storage.get("max_bytes", 0)
            limit = human_size(maximum) if maximum else "未设上限"
            self.storage.setText(f"地面存储：{human_size(storage.get('bytes'))} / {limit}")
            self.storage.setToolTip(str(storage.get("scope", "")))
            self._update_filters()
            self.refresh_status.setText(str(result.get("error") or ""))
            self.refresh_status.setToolTip(self._client.api_url)
        elif name in ("open", "directory", "storage_directory"):
            target = {"open": "录像", "directory": "文件所在目录", "storage_directory": "存储目录"}[name]
            if QDesktopServices.openUrl(QUrl.fromLocalFile(result)):
                self.message.setText(f"已请求系统打开{target}：{result}")
            else:
                application = "播放器" if name == "open" else "文件管理器"
                self.message.setText(f"打开{target}失败：系统未能启动默认{application}；路径：{result}")
        elif name == "save":
            self.message.setText(f"已下载：{result}")
        else:
            self.message.setText("操作已提交，后续阶段由后台更新")
            self.refresh()
        self._selection_changed()

    def _update_filters(self) -> None:
        """保留筛选，首次打开显示所有任务标题。"""
        for combo, key in ((self.aircraft, "aircraft_id"), (self.mission, "session_id")):
            if key == "aircraft_id":
                options = [("全部飞机", None)]
                values = sorted({row.aircraft for row in self._rows})
            else:
                options = [("全部任务", None), ("最新任务", _LATEST_TASK)]
                values = list(dict.fromkeys(row.mission for row in self._rows))
            if combo.count():
                previous = combo.currentData()
            else:
                previous = self._initial_filters.pop(key, "") or options[0][1]
            if isinstance(previous, str) and previous not in values:
                values.append(previous)
            options.extend((value, value) for value in values)
            if [combo.itemData(index) for index in range(combo.count())] == [value for _, value in options]:
                continue
            combo.blockSignals(True)
            combo.clear()
            for label, value in options:
                combo.addItem(label, value)
            index = combo.findData(previous)
            combo.setCurrentIndex(max(index, 0))
            combo.blockSignals(False)
        self._filter_records()

    def _filter_records(self) -> None:
        """在地面任务范围内保留文件顺序，只更新变化的任务节点。"""
        aircraft, mission, date = self.aircraft.currentData(), self.mission.currentData(), self.date.text().strip()
        tasks: dict[tuple[str, str], list[_MediaRow]] = {}
        for row in self._rows:
            if aircraft is not None and row.aircraft != aircraft:
                continue
            if isinstance(mission, str) and row.mission != mission:
                continue
            if date not in row.task_time[:10]:
                continue
            key = (row.aircraft, row.mission)
            if mission == _LATEST_TASK and tasks and key not in tasks:
                break
            tasks.setdefault(key, []).append(row)
        if list(tasks) == list(self._visible_tasks) and tasks == self._visible_tasks:
            return
        self._visible_tasks = tasks
        self._visible_files = {row.key: row.record for rows in tasks.values() for row in rows}
        self._update_tree()

    def _update_tree(self) -> None:
        """保留任务的展开状态和仍存在的选中项，折叠任务不创建文件行。"""
        role = Qt.ItemDataRole.UserRole
        current = self.tree.currentItem()
        scroll = self.tree.verticalScrollBar().value()
        self.tree.setUpdatesEnabled(False)
        self.tree.blockSignals(True)
        try:
            items = {}
            for index in reversed(range(self.tree.topLevelItemCount())):
                item = self.tree.topLevelItem(index)
                key = item.data(0, role)
                if key in self._visible_tasks:
                    items[key] = item
                else:
                    if current is not None and (item is current or item is current.parent()):
                        current = None
                    self.tree.takeTopLevelItem(index)
            for index, (key, rows) in enumerate(self._visible_tasks.items()):
                item = items.get(key)
                if item is None:
                    item = QTreeWidgetItem()
                    item.setData(0, role, key)
                    item.setChildIndicatorPolicy(QTreeWidgetItem.ChildIndicatorPolicy.ShowIndicator)
                    self.tree.insertTopLevelItem(index, item)
                    for column in (0, 1):
                        font = item.font(column)
                        font.setBold(True)
                        item.setFont(column, font)
                    item.setToolTip(1, key[1])
                else:
                    previous = self.tree.indexOfTopLevelItem(item)
                    if previous != index:
                        expanded = item.isExpanded()
                        self.tree.takeTopLevelItem(previous)
                        self.tree.insertTopLevelItem(index, item)
                        item.setExpanded(expanded)
                self._update_task_heading(item, rows)
                if item.isExpanded():
                    if current is not None and current.parent() is item and current.data(0, role) not in self._visible_files:
                        current = None
                    self._fill_task(item)
            if current is not None and current.treeWidget() is self.tree:
                self.tree.setCurrentItem(current)
            self.tree.verticalScrollBar().setValue(scroll)
        finally:
            self.tree.blockSignals(False)
            self.tree.setUpdatesEnabled(True)
        self._selection_changed()

    def _update_task_heading(self, item: QTreeWidgetItem, rows: list[_MediaRow]) -> None:
        """任务折叠时显示开始时间、所属飞机和文件数量。"""
        videos = sum(row.values[2] == "视频" for row in rows)
        pictures = sum(row.values[2] == "图片" for row in rows)
        count = "、".join(text for amount, text in ((videos, f"{videos} 段视频"), (pictures, f"{pictures} 张图片")) if amount)
        mission = next((str(row.record["mission_sequence"]) for row in rows
                        if str(row.record.get("mission_sequence") or "") not in ("", "0")), "")
        title = f"{rows[0].aircraft} · 任务 {mission}" if mission else rows[0].aircraft
        for column, text in ((0, rows[0].task_time or "时间未知"), (1, title), (5, count or f"{len(rows)} 个文件")):
            if item.text(column) != text:
                item.setText(column, text)

    def _toggle_task(self, item: QTreeWidgetItem, _column: int) -> None:
        """单击任务标题即可展开或收起。"""
        if item.parent() is None:
            item.setExpanded(not item.isExpanded())

    def _fill_task(self, task: QTreeWidgetItem) -> None:
        """展开时才填充文件，刷新复用文件节点以保留选择。"""
        role = Qt.ItemDataRole.UserRole
        rows = self._visible_tasks[task.data(0, role)]
        expected = {row.key for row in rows}
        items = {}
        for index in reversed(range(task.childCount())):
            item = task.child(index)
            key = item.data(0, role)
            if key in expected:
                items[key] = item
            else:
                task.takeChild(index)
        for index, row in enumerate(rows):
            item = items.get(row.key)
            if item is None:
                item = QTreeWidgetItem()
                item.setData(0, role, row.key)
                task.insertChild(index, item)
            else:
                previous = task.indexOfChild(item)
                if previous != index:
                    task.takeChild(previous)
                    task.insertChild(index, item)
            for column, value in enumerate(row.values):
                if item.text(column) != value:
                    item.setText(column, value)
            tooltip = "\n".join(str(row.record[key]) for key in ("error", "interruption") if row.record.get(key))
            if item.toolTip(_STATUS_COLUMN) != tooltip:
                item.setToolTip(_STATUS_COLUMN, tooltip)

    def selected_record(self) -> dict[str, Any] | None:
        """任务标题仅供展开，文件操作要求选中可见子行。"""
        item = self.tree.currentItem()
        if item is None or item.parent() is None or not item.parent().isExpanded():
            return None
        return self._visible_files.get(item.data(0, Qt.ItemDataRole.UserRole))

    def _selection_changed(self) -> None:
        """依据选中媒体启用操作，存储目录按钮独立于选择。"""
        record = self.selected_record() or {}
        processed = bool(record.get("id")) and record.get("variant") in ("experiment", "rebuilt")
        available = processed and (bool(record.get("download_url")) or record.get("state") in ("ready", "completed"))
        action_busy = bool(self._busy - {"refresh"})
        self.refresh_button.setEnabled("refresh" not in self._busy)
        self.storage_button.setEnabled(not action_busy)
        self.open_button.setEnabled(available and record.get("kind") == "video" and not action_busy)
        self.save_button.setEnabled(available and not action_busy)
        self.directory_button.setEnabled(bool(record.get("path")) and not action_busy)
        self.delete_button.setEnabled(bool(record.get("id")) and not action_busy)
        original = record.get("kind") == "video" and record.get("variant") == "original"
        self.rebuild_button.setEnabled(bool(record.get("id")) and original and not action_busy)

    def _open_storage_directory(self) -> None:
        """在后台核验配置中的总存储目录，系统目录窗口由 Qt 打开。"""
        self._run("storage_directory", lambda: _local_storage_directory(self._client.api_url))

    def _open_video(self) -> None:
        """下载处理版到用户缓存后交给系统播放器。"""
        record = self.selected_record()
        if not record:
            return
        cache = Path(os.environ.get("XDG_CACHE_HOME", str(Path.home() / ".cache"))) / "ardupilot-media-preview"
        name = Path(str(record.get("path") or "video.mp4")).name
        # ID只作为本地缓存前缀，防止后台路径逃逸缓存目录。
        prefix = str(record["id"]).replace("/", "_").replace("\\", "_")

        def download_video() -> str:
            """缓存目录检查和下载均在线程执行，磁盘错误也回显到窗口。"""
            cache.mkdir(parents=True, exist_ok=True)
            return self._client.download(record, cache / f"{prefix}-{name}")

        self._run("open", download_video)

    def _open_directory(self) -> None:
        """后台核验本机目录后打开，选中行不访问可能阻塞的挂载点。"""
        record = self.selected_record()
        if record and record.get("path"):
            directory = Path(record["path"]).parent

            def check_directory() -> str:
                """只检查当前 GUI 机器的路径，远端后台路径不作本地猜测。"""
                if not directory.is_dir():
                    raise RuntimeError(f"本机不存在该目录：{directory}；后台在其他机器时请使用另存下载")
                return str(directory)

            self._run("directory", check_directory)

    def _save_file(self) -> None:
        """选择保存路径后在后台下载处理版。"""
        record = self.selected_record()
        if not record:
            return
        name = Path(str(record.get("path") or "media")).name
        destination, _ = QFileDialog.getSaveFileName(self, "另存处理版", name)
        if destination:
            self._run("save", lambda: self._client.download(record, Path(destination)))

    def _delete_file(self) -> None:
        """确认后删除后台媒体记录及文件。"""
        record = self.selected_record()
        if record and QMessageBox.question(self, "删除媒体", "删除选中文件？此操作由地面后台执行，可能影响原片重建。") == QMessageBox.StandardButton.Yes:
            self._run("delete", lambda: self._client.request("/api/delete", {"id": record["id"]}))

    def _rebuild_file(self) -> None:
        """只从原始录像请求整段重建，避免二次去畸变。"""
        record = self.selected_record()
        if record and record.get("variant") == "original":
            self._run("rebuild", lambda: self._client.request("/api/rebuild", {"id": record["id"]}))

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802
        """只停止本窗口轮询，不向媒体后台发送停止命令。"""
        self._closed = True
        self._timer.stop()
        super().closeEvent(event)
