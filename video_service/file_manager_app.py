"""地面媒体库薄客户端：HTTP后台访问、飞机/任务筛选和处理版下载。"""

from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
import tempfile
import threading
from collections import OrderedDict
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from queue import Empty, SimpleQueue
from time import monotonic
from typing import Any, Callable
from urllib.parse import urlencode, urljoin, urlsplit
from urllib.request import Request, urlopen

from PySide6.QtCore import (
    QAbstractTableModel,
    QModelIndex,
    QObject,
    QRect,
    QSize,
    Qt,
    QTimer,
    QUrl,
    Signal,
)
from PySide6.QtGui import (
    QBrush,
    QCloseEvent,
    QColor,
    QDesktopServices,
    QFont,
    QIcon,
    QImage,
    QPainter,
    QPen,
    QPixmap,
    QTransform,
)
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMenu,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QStyle,
    QStyledItemDelegate,
    QStyleOptionViewItem,
    QTabBar,
    QTableView,
    QVBoxLayout,
    QWidget,
)

from ground_station_core.qt_ui import active_theme
from ground_station_core.qt_ui.window_chrome import ShadowWindowChromeMixin
from ground_station_core.startup import using_legacy_ui
from video_service.relay_config import project_path

COLORS = active_theme.COLORS

# 后台默认端口；GROUND_MEDIA_CONFIG 可替换部署配置。
_DEFAULT_API_URL = "http://127.0.0.1:8090"
# 轮询与网络超时仅影响媒体功能，不阻塞 Qt 或飞控。
_REFRESH_INTERVAL_MS = 4000
_HTTP_TIMEOUT_SECONDS = 10
# 列表模型按需提供行内容；库存达到阈值后逐条解析，避免一次长时间持有 GIL。
_FILE_COLUMNS = ("文件", "文件时间", "版本", "状态")
_LARGE_INVENTORY_BYTES = 512 * 1024
_JSON_SPACE = re.compile(r"[ \t\n\r]*")
_PREVIEW_SIZE = (480, 360)
_PREVIEW_CACHE_SIZE = 32
_PREVIEW_DELAY_MS = 80
_PREVIEW_RESULT_INTERVAL_MS = 12
_SEARCH_DELAY_MS = 120
_PREVIEW_TIMEOUT_SECONDS = 4
_REMOTE_IMAGE_LIMIT = 12 * 1024 * 1024
_REMOTE_VIDEO_PREFIX = 2 * 1024 * 1024
_DOWNLOAD_CHUNK_SIZE = 256 * 1024
_LOCAL_HOSTS = {"localhost", "127.0.0.1", "::1"}
# 任务和文件表显示同一套状态标签，颜色只用于表达状态。
_ROLE = Qt.ItemDataRole
_BADGE_ROLE = int(_ROLE.UserRole) + 1
_ALIGN = Qt.AlignmentFlag
_TONES = {
    "good": (COLORS["success"], COLORS["success_soft"], "#a8cbbb"),
    "warn": (COLORS["warning"], COLORS["warning_soft"], "#dec789"),
    "bad": (COLORS["danger"], COLORS["danger_soft"], "#dda69f"),
    "neutral": (COLORS["muted"], COLORS["surface_alt"], COLORS["border"]),
}
_CHEVRON = (Path(__file__).resolve().parent.parent / "ground_station_core/qt_ui/assets/chevron-down.svg").as_posix()
# 未知时间排在已知时间之后，不显示为实际会话日期。
_UNKNOWN_TIME = datetime.min.replace(tzinfo=timezone.utc)
# 按钮动作提示独立于后台轮询，避免操作中和失败信息被定时刷新覆盖。
_ACTION_LABELS = {
    "refresh": "刷新列表", "directory": "打开文件所在目录", "storage_directory": "打开存储目录",
    "open": "打开媒体", "save": "下载处理版",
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
# 复用地面站控件与状态色，仅在独立文件进程补充面板专用样式。
_FILE_STYLES = f"""
QFrame#mediaToolbar, QFrame#mediaFooter {{
    background: {COLORS['surface']};
    border: 1px solid {COLORS['border']};
    border-radius: 4px;
}}
QFrame#mediaToolbar QComboBox {{ padding-right: 22px; }}
QFrame#mediaToolbar QComboBox::drop-down {{
    subcontrol-origin: padding;
    subcontrol-position: top right;
    width: 20px;
    border: 0;
}}
QFrame#mediaToolbar QComboBox::down-arrow {{ image: url("{_CHEVRON}"); width: 10px; height: 7px; }}
QLabel#mediaTaskTitle {{ font-size: 13pt; font-weight: 700; }}
QLabel#mediaDetail {{ color: {COLORS['muted']}; font-size: 9pt; }}
QLabel#mediaPreview {{
    background: {COLORS['surface_alt']};
    color: {COLORS['muted']};
    border: 1px solid {COLORS['border']};
    border-radius: 4px;
}}
QLabel#mediaNote {{
    background: {COLORS['warning_soft']};
    color: {COLORS['warning']};
    padding: 7px;
    border: 1px solid #dec789;
    border-radius: 3px;
    font-size: 9pt;
}}
QPushButton#mediaMore {{ font-size: 13pt; padding: 2px 6px; }}
QPushButton#mediaMore::menu-indicator {{ image: none; width: 0; }}
QPushButton#mediaAvailable:checked {{
    background: #e8f1f7;
    color: {COLORS['accent']};
    border-color: #9dbbd0;
}}
QTableView#mediaTasks, QTableView#mediaFiles {{
    background: {COLORS['surface']};
    alternate-background-color: {COLORS['surface_alt']};
    selection-background-color: #dcebf5;
    selection-color: {COLORS['text']};
    border: 1px solid {COLORS['border']};
    border-radius: 2px;
}}
QTableView#mediaTasks {{ border: 0; }}
QLabel#mediaStatus {{
    padding: 2px 6px;
    border: 1px solid {COLORS['border']};
    border-radius: 3px;
    background: {COLORS['surface_alt']};
    color: {COLORS['muted']};
    font-size: 8.5pt;
    font-weight: 700;
}}
QLabel#mediaStatus[tone="good"] {{
    color: {COLORS['success']};
    background: {COLORS['success_soft']};
    border-color: #a8cbbb;
}}
QLabel#mediaStatus[tone="warn"] {{
    color: {COLORS['warning']};
    background: {COLORS['warning_soft']};
    border-color: #dec789;
}}
QLabel#mediaStatus[tone="bad"] {{
    color: {COLORS['danger']};
    background: {COLORS['danger_soft']};
    border-color: #dda69f;
}}
QProgressBar#mediaStorage {{ min-height: 6px; }}
"""
if not using_legacy_ui():
    _FILE_STYLES += f"""
    QFrame#mediaToolbar, QFrame#mediaFooter, QLabel#mediaPreview, QLabel#mediaNote {{
        border-radius: {active_theme.CONTROL_RADIUS}px;
    }}
    QLabel#mediaTaskTitle {{ font-size: {active_theme.TITLE_FONT}px; }}
    QLabel#mediaDetail, QLabel#mediaNote {{ font-size: {active_theme.BODY_FONT}px; }}
    QPushButton#mediaMore {{ font-size: {active_theme.TITLE_FONT}px; padding: 0 6px; }}
    QProgressBar#mediaStorage {{ min-height: 5px; max-height: 5px; border-radius: 3px; }}
    """
PANEL_STYLE_SHEET = active_theme.STYLE_SHEET + _FILE_STYLES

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
    if urlsplit(api_url).hostname not in _LOCAL_HOSTS:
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
    starts = [_media_time(value) for value in {str((record.get("metadata") or {}).get("started_at", ""))
                                            for record in records}]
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


@dataclass(frozen=True)
class _MediaRow:
    """缓存文件的显示和搜索数据，模型按需提供可见行。"""

    key: tuple[str, int]
    record: dict[str, Any]
    title: str
    filename: str
    time: str
    created: datetime | None
    variant: str
    status: str
    tone: str
    search: str
    downloadable: bool


@dataclass(frozen=True)
class _Task:
    """以飞机和媒体会话标识任务，缓存任务级筛选信息。"""

    key: tuple[str, str]
    start: str
    start_instant: datetime | None
    rows: tuple[_MediaRow, ...]
    available: int
    sequence: Any

    @property
    def day(self) -> str:
        """返回此媒体会话的开始日期。"""
        return self.start[:10]

    @property
    def title(self) -> str:
        """同一天使用开始时间与飞机号区分会话。"""
        return f"{self.start[11:] or '时间未知'} · {self.key[0]}"


@dataclass(frozen=True)
class _Inventory:
    """后台准备的只读库存及筛选项。"""

    tasks: tuple[_Task, ...]
    aircraft: tuple[str, ...]
    task_days: tuple[str, ...]
    file_days: tuple[str, ...]


def _is_available(record: dict[str, Any]) -> bool:
    """旧记录没有下载地址时保留就绪处理版的 HTTP 入口。"""
    return bool(record.get("id") and record.get("variant") in ("experiment", "rebuilt") and
                (record.get("download_url") or record.get("state") in ("ready", "completed")))


def _media_filename(record: dict[str, Any]) -> str:
    """提取处理版或已知原片的名称，不把后端路径堆到表格。"""
    return Path(str(record.get("path") or record.get("original_path") or "")).name


def _prepare_row(record: dict[str, Any], key: tuple[str, int], created: datetime | None, display_time: str) -> _MediaRow:
    """预先计算列表单元格、状态和检索文本。"""
    variant = {"original": "原片", "experiment": "实时处理版", "rebuilt": "重建版"}.get(record.get("variant"), "—")
    kind, state = record.get("kind"), record.get("state")
    point = record.get("waypoint_index")
    if kind == "video":
        title = {"original": "原始录像", "rebuilt": "重建录像"}.get(record.get("variant"), "任务录像")
    elif kind in ("image", "photo"):
        title = f"航点 {point} · 照片" if point not in (None, "") else "照片"
    else:
        title = "媒体文件"
    available = _is_available(record)
    if available:
        status, tone = ("可下载 · 不完整", "warn") if state == "incomplete" else ("可下载", "good")
    elif state in ("held", "retained"):
        status, tone = ("原片已入库" if record.get("original_path") else "原片在机载端"), "neutral"
    else:
        status = state_label(state)
        tone = "bad" if state in ("failed", "error", "missing", "processing_error", "needs_attention") else "neutral"
    filename = _media_filename(record)
    search = f"{filename} {title} {variant} {record.get('photo_no', '')}".casefold()
    return _MediaRow(key, dict(record), title, filename, display_time, created, variant, status, tone, search, available)


def _prepare_inventory(records: list[dict[str, Any]], previous: _Inventory | None = None) -> _Inventory:
    """复用未变记录，在后台完成按任务排序和日期索引。"""
    previous_rows = {row.key: row for task in previous.tasks for row in task.rows} if previous else {}
    occurrences: dict[str, int] = {}
    groups: dict[tuple[str, str], list[_MediaRow]] = {}
    file_days = set()
    timestamps: dict[Any, tuple[datetime | None, str]] = {}
    for record in records:
        identity = str(record.get("id", ""))
        occurrence = occurrences.get(identity, 0)
        occurrences[identity] = occurrence + 1
        key = (identity, occurrence)
        row = previous_rows.get(key)
        if row is None or row.record != record:
            raw_time = record.get("created_at")
            if not isinstance(raw_time, (str, int, float)):
                raw_time = None
            parsed = timestamps.get(raw_time)
            if parsed is None:
                created = _media_time(raw_time)
                display = created.astimezone().strftime("%Y-%m-%d %H:%M:%S") if created else str(raw_time or "未知")
                parsed = timestamps[raw_time] = (created, display)
            row = _prepare_row(record, key, *parsed)
        task_key = (str(record.get("aircraft_id") or "未知"), str(record.get("session_id") or "未知"))
        groups.setdefault(task_key, []).append(row)
        if row.time[:10].count("-") == 2:
            file_days.add(row.time[:10])
    tasks = []
    old_tasks = {task.key: task for task in previous.tasks} if previous else {}
    for key, rows in groups.items():
        old = old_tasks.get(key)
        if old is not None and len(old.rows) == len(rows):
            remaining = {row.key: row for row in old.rows}
            if all(remaining.get(row.key) is row for row in rows):
                tasks.append(old)
                continue
        task_start = _task_start(key[1], [row.record for row in rows])
        start = task_start.astimezone().strftime("%Y-%m-%d %H:%M:%S") if task_start else ""
        rows.sort(key=lambda row: (row.record.get("kind") == "video" and row.downloadable,
                                   row.record.get("kind") == "video", row.created or _UNKNOWN_TIME),
                  reverse=True)
        by_record = {id(row.record): row for row in rows}
        rows = [by_record[id(record)] for record in _videos_with_originals([row.record for row in rows])]
        sequence = next((row.record.get("mission_sequence") for row in rows
                         if str(row.record.get("mission_sequence") or "") not in ("", "0")), None)
        tasks.append(_Task(key, start, task_start, tuple(rows), sum(row.downloadable for row in rows), sequence))
    tasks.sort(key=lambda task: task.start_instant or _UNKNOWN_TIME, reverse=True)
    inventory = _Inventory(tuple(tasks), tuple(sorted({task.key[0] for task in tasks})),
                           tuple(sorted({task.day for task in tasks if task.day}, reverse=True)),
                           tuple(sorted(file_days, reverse=True)))
    return previous if inventory == previous else inventory


def _decode_inventory(data: bytes) -> dict[str, Any]:
    """大库存按顶层数组逐条调用标准 JSON 解码器，让界面定时器仍有机会运行。"""
    if len(data) < _LARGE_INVENTORY_BYTES:
        return json.loads(data)
    text = data.decode("utf-8-sig")
    decode = json.JSONDecoder().raw_decode
    whitespace = _JSON_SPACE.match

    def skip(position: int) -> int:
        """跳过 JSON 允许的空白，保留原始位置用于错误提示。"""
        return whitespace(text, position).end()

    def read_token(position: int, token: str) -> int:
        """读入结构分隔符。"""
        if text[position:position + 1] != token:
            raise json.JSONDecodeError(f"应为 {token}", text, position)
        return skip(position + 1)

    result: dict[str, Any] = {}
    position = read_token(skip(0), "{")
    if text[position:position + 1] == "}" and read_token(position, "}") == len(text):
        return result
    while True:
        if text[position:position + 1] != '"':
            raise json.JSONDecodeError("应为 JSON 对象字段", text, position)
        key, position = decode(text, position)
        position = read_token(skip(position), ":")
        if text[position:position + 1] == "[":
            value: Any = []
            position = skip(position + 1)
            if text[position:position + 1] != "]":
                while True:
                    item, position = decode(text, position)
                    value.append(item)
                    position = skip(position)
                    if text[position:position + 1] == "]":
                        break
                    position = read_token(position, ",")
            position = skip(position + 1)
        else:
            value, position = decode(text, position)
            position = skip(position)
        result[key] = value
        if text[position:position + 1] == "}":
            break
        position = read_token(position, ",")
    if read_token(position, "}") != len(text):
        raise json.JSONDecodeError("多余的 JSON 数据", text, position)
    return result


class _DownloadCancelled(Exception):
    """标记用户取消，保留下载错误的独立反馈。"""


class MediaClient:
    """访问地面后台；媒体预览只读取处理版。"""

    def __init__(self, api_url: str) -> None:
        """保存服务根地址与是否可直接使用本机文件。"""
        self.api_url = api_url.rstrip("/")
        self.local = urlsplit(self.api_url).hostname in _LOCAL_HOSTS
        self._inventory_digest: bytes | None = None
        self._inventory_result: dict[str, Any] | None = None

    def request(self, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        """读取列表或提交单文件管理动作。"""
        body = None if payload is None else json.dumps(payload).encode("utf-8")
        request = Request(self.api_url + path, data=body, headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=_HTTP_TIMEOUT_SECONDS) as response:
            result = json.load(response)
        if result.get("error") and path != "/api/media":
            raise RuntimeError(str(result["error"]))
        return result

    def inventory(self, previous: _Inventory) -> dict[str, Any]:
        """对相同响应复用上次模型，互动期间不重复解析大库存。"""
        with urlopen(self.api_url + "/api/media", timeout=_HTTP_TIMEOUT_SECONDS) as response:
            payload = response.read()
        digest = hashlib.sha256(payload).digest()
        if digest == self._inventory_digest and self._inventory_result is not None:
            return self._inventory_result
        result = _decode_inventory(payload)
        prepared = {"_inventory": _prepare_inventory(result.get("records", []), previous),
                    "storage": result.get("storage", {}), "error": result.get("error", "")}
        self._inventory_digest = digest
        self._inventory_result = prepared
        return prepared

    def file_url(self, record: dict[str, Any]) -> str:
        """仅给处理版生成后台下载地址，禁止公开下载原始缓存。"""
        if record.get("variant") == "original":
            raise ValueError("原始缓存仅供后台处理，不提供公开下载")
        path = str(record.get("download_url") or "/api/file?" + urlencode({"id": record["id"]}))
        if self.local and urlsplit(path).netloc:
            # 本机面板走配置的回环地址，不绕到后台公告的局域网地址。
            location = urlsplit(path)
            path = location.path + (f"?{location.query}" if location.query else "")
        return urljoin(self.api_url + "/", path)

    def download(self, record: dict[str, Any], destination: Path | None = None, *,
                 progress: Callable[[int, int], None] | None = None,
                 cancel: threading.Event | None = None) -> Any:
        """分块写入临时文件；完成后原子发布，取消只移除临时文件。"""
        with urlopen(self.file_url(record), timeout=_HTTP_TIMEOUT_SECONDS) as response:
            if destination is None:
                return response.read()
            total = int(response.headers.get("Content-Length") or 0)
            done = 0
            partial = None
            try:
                with tempfile.NamedTemporaryFile(dir=destination.parent, prefix=".media-download-",
                                                 suffix=".part", delete=False) as output:
                    partial = Path(output.name)
                    if progress:
                        progress(done, total)
                    while True:
                        if cancel and cancel.is_set():
                            raise _DownloadCancelled()
                        chunk = response.read1(_DOWNLOAD_CHUNK_SIZE)
                        if not chunk:
                            break
                        output.write(chunk)
                        done += len(chunk)
                        if progress:
                            progress(done, total)
                    if cancel and cancel.is_set():
                        raise _DownloadCancelled()
                    if total and done != total:
                        raise OSError("下载未接收完整")
                partial.replace(destination)
            finally:
                if partial is not None:
                    partial.unlink(missing_ok=True)
        return str(destination)

    def preview(self, record: dict[str, Any]) -> bytes:
        """本机直接解码，远端只取有上限的图片或视频前缀。"""
        if not _is_available(record):
            raise ValueError("当前媒体暂不可预览")
        video = record.get("kind") == "video"
        path = str(record.get("path") or "")
        if self.local and path and Path(path).is_file():
            return _preview_frame(path)
        limit = _REMOTE_VIDEO_PREFIX if video else _REMOTE_IMAGE_LIMIT + 1
        with urlopen(self.file_url(record), timeout=_PREVIEW_TIMEOUT_SECONDS) as response:
            content = response.read(limit)
        if not video and len(content) > _REMOTE_IMAGE_LIMIT:
            raise OSError("远端图片较大，可打开图片查看。")
        try:
            return _preview_frame("pipe:0", content)
        except OSError as exc:
            if video:
                raise OSError("这段录像暂时无法远程抽帧，可打开录像查看。") from exc
            raise


def _preview_frame(source: str, data: bytes | None = None) -> bytes:
    """单线程读取一帧；工作线程只处理字节，避免窗口销毁时调用 Qt。"""
    width, height = _PREVIEW_SIZE
    completed = subprocess.run(
        ["ffmpeg", "-nostdin", "-v", "error", "-threads", "1", "-filter_threads", "1",
         "-protocol_whitelist", "file,pipe", "-i", source, "-an", "-sn", "-dn", "-frames:v", "1",
         "-vf", f"scale={width}:{height}:force_original_aspect_ratio=decrease",
         "-threads", "1", "-c:v", "mjpeg", "-f", "image2pipe", "pipe:1"],
        input=data, stdin=None if data is not None else subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=_PREVIEW_TIMEOUT_SECONDS,
        check=False,
    )
    if not completed.stdout:
        raise OSError("无法解码预览")
    return completed.stdout


class _TaskModel(QAbstractTableModel):
    """左栏按日期和任务展示轻量行，不为每条记录创建控件。"""

    def __init__(self, parent: QObject) -> None:
        """初始化记录显示顺序与行号索引。"""
        super().__init__(parent)
        self.entries: list[_Task | str] = []
        self.positions: dict[tuple[str, str], int] = {}
        arrow = QPixmap(_CHEVRON).scaled(12, 8, Qt.AspectRatioMode.KeepAspectRatio,
                                        Qt.TransformationMode.SmoothTransformation)
        self.expanded = QIcon(arrow)
        self.collapsed = QIcon(arrow.transformed(QTransform().rotate(-90)))
        self.closed_days: set[str] = set()

    def show_tasks(self, tasks: tuple[_Task, ...], closed_days: set[str]) -> None:
        """重建日期分组索引，只保留展开日期的任务行。"""
        self.beginResetModel()
        self.closed_days = set(closed_days)
        self.entries = []
        self.positions = {}
        last_day = None
        for task in tasks:
            day = task.day
            if day != last_day:
                self.entries.append(day)
                last_day = day
            if day not in self.closed_days:
                self.positions[task.key] = len(self.entries)
                self.entries.append(task)
        self.endResetModel()

    def rowCount(self, parent=QModelIndex()) -> int:
        """返回当前可见的日期和任务数。"""
        return 0 if parent.isValid() else len(self.entries)

    def columnCount(self, parent=QModelIndex()) -> int:
        """分别提供任务标题和可用数量。"""
        return 0 if parent.isValid() else 2

    def flags(self, index: QModelIndex) -> Qt.ItemFlag:
        """日期可点击展开，任务可以被选择。"""
        if index.isValid() and isinstance(self.entries[index.row()], str):
            return Qt.ItemFlag.ItemIsEnabled
        return super().flags(index)

    def data(self, index: QModelIndex, role: int = _ROLE.DisplayRole) -> Any:
        """按需绘制任务、可下载数量和日期折叠状态。"""
        if not index.isValid():
            return None
        entry = self.entries[index.row()]
        first = index.column() == 0
        if isinstance(entry, str):
            if role == _ROLE.DisplayRole and first:
                return entry or "日期未知"
            if role == _ROLE.DecorationRole and first:
                return self.collapsed if entry in self.closed_days else self.expanded
            if role == _ROLE.BackgroundRole:
                return QBrush(QColor("#e7ebef"))
            if role == _ROLE.ToolTipRole:
                return "展开当天任务" if entry in self.closed_days else "收起当天任务"
        elif role == _ROLE.DisplayRole:
            return entry.title if first else (f"{entry.available} 可下载" if entry.available else "无可下载")
        elif role == _BADGE_ROLE and not first:
            return "good" if entry.available else "neutral"
        elif role == _ROLE.ToolTipRole:
            return f"{entry.start} · {entry.key[0]}\n{entry.key[1]}"
        return None


class _FileModel(QAbstractTableModel):
    """当前任务的文件表；Qt 只渲染视口区域。"""

    def __init__(self, parent: QWidget) -> None:
        """准备通用文件类型图标及空表。"""
        super().__init__(parent)
        self.rows: tuple[_MediaRow, ...] = ()
        self.icons = {
            "video": parent.style().standardIcon(QStyle.StandardPixmap.SP_MediaPlay),
            "image": parent.style().standardIcon(QStyle.StandardPixmap.SP_FileIcon),
        }

    def set_rows(self, rows: tuple[_MediaRow, ...]) -> None:
        """仅在文件列表确实变化时刷新模型。"""
        if self.rows != rows:
            self.beginResetModel()
            self.rows = rows
            self.endResetModel()

    def rowCount(self, parent=QModelIndex()) -> int:
        """返回当前任务筛选中的文件数。"""
        return 0 if parent.isValid() else len(self.rows)

    def columnCount(self, parent=QModelIndex()) -> int:
        """返回主列表的精简列数。"""
        return 0 if parent.isValid() else len(_FILE_COLUMNS)

    def headerData(self, section: int, orientation: Qt.Orientation, role: int = _ROLE.DisplayRole) -> Any:
        """提供航点表风格的列头。"""
        if orientation == Qt.Orientation.Horizontal and role == _ROLE.DisplayRole:
            return _FILE_COLUMNS[section]
        return None

    def data(self, index: QModelIndex, role: int = _ROLE.DisplayRole) -> Any:
        """按需提供文件名称、时间、版本、状态和完整文件名提示。"""
        if not index.isValid():
            return None
        row, column = self.rows[index.row()], index.column()
        if role == _ROLE.DisplayRole:
            return (row.title, row.time[11:] or row.time, row.variant, row.status)[column]
        if role == _ROLE.DecorationRole and column == 0:
            return self.icons["video" if row.record.get("kind") == "video" else "image"]
        if role == _BADGE_ROLE and column == 3:
            return row.tone
        if role == _ROLE.ToolTipRole:
            if column == 0:
                return row.filename or None
            if column == 3:
                return record_basis(row.record)
        return None


class _BadgeDelegate(QStyledItemDelegate):
    """在模型视图中绘制状态色块，保留交替行底和选中状态。"""

    def paint(self, painter: QPainter, option: QStyleOptionViewItem, index: QModelIndex) -> None:
        """绘制可见状态单元格，普通行仍由 Qt 绘制。"""
        tone = index.data(_BADGE_ROLE)
        if not tone:
            super().paint(painter, option, index)
            return
        cell = QStyleOptionViewItem(option)
        self.initStyleOption(cell, index)
        text = cell.text
        cell.text = ""
        style = cell.widget.style() if cell.widget else QApplication.style()
        style.drawControl(QStyle.ControlElement.CE_ItemViewItem, cell, painter, cell.widget)
        font = QFont(option.font)
        font.setPointSizeF(8.5)
        font.setBold(True)
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setFont(font)
        width = min(option.rect.width() - 6, painter.fontMetrics().horizontalAdvance(text) + 14)
        rect = QRect(option.rect.x() + 3, option.rect.center().y() - 10, width, 21)
        ink, fill, border = _TONES[tone]
        painter.setPen(QPen(QColor(border)))
        painter.setBrush(QColor(fill))
        painter.drawRoundedRect(rect, 3, 3)
        painter.setPen(QColor(ink))
        painter.drawText(rect, _ALIGN.AlignCenter, text)
        painter.restore()


class _WorkerBridge(QObject):
    """把后台的结果、进度和预览交回 Qt 主线程。"""

    done = Signal(str, object, str)
    progress = Signal(int, object, object)


class FileManagerWindow(ShadowWindowChromeMixin, QMainWindow):
    """独立文件管理窗口；后台服务与窗口具有不同生命周期。"""

    def __init__(
        self, *, api_url: str | None = None, aircraft_id: str = "", session_id: str = "",
        parent: QWidget | None = None, embedded: bool = False,
    ) -> None:
        """构建窗口，启动按需读取和后台轮询。"""
        super().__init__(parent)
        self._embedded = embedded
        self._legacy = using_legacy_ui()
        self._inventory = _Inventory((), (), (), ())
        self._received = False
        self._visible_tasks: tuple[_Task, ...] = ()
        self._task_lookup: dict[tuple[str, str], _Task] = {}
        self._task_key: tuple[str, str] | None = None
        self._file_key: tuple[str, int] | None = None
        self._closed_days: set[str] = set()
        self._busy: set[str] = set()
        self._closed = False
        self._syncing = False
        self._aircraft_filter = aircraft_id
        self._session_filter = session_id
        self._preview_target: tuple[tuple[Any, ...], dict[str, Any]] | None = None
        self._preview_cache: OrderedDict[tuple[Any, ...], QImage] = OrderedDict()
        self._preview_active = False
        self._preview_results = SimpleQueue()
        self._preview_image = QImage()
        self._download_id = 0
        self._download_cancel: threading.Event | None = None
        self._bridge = _WorkerBridge(self)
        self._bridge.done.connect(self._completed)
        self._bridge.progress.connect(self._download_progress)
        config_error = ""
        try:
            self._client = MediaClient(api_url or configured_api_url())
        except Exception as exc:
            self._client = MediaClient(_DEFAULT_API_URL)
            config_error = f"配置读取失败，暂用本机默认地址：{exc}"
        self.setWindowTitle("地面媒体文件管理")
        if embedded:
            self.setWindowFlags(Qt.WindowType.Widget)
            self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
            self.setStyleSheet(_FILE_STYLES)
        else:
            screen = self.screen().availableGeometry()
            self.resize(min(1376, screen.width()), min(844, screen.height()))
            self.setMinimumSize(780, 420)
            self._configure_window_chrome()
        self._build_ui()
        if config_error:
            self.refresh_status.setText(config_error)

        self._search_timer = QTimer(self, singleShot=True, interval=_SEARCH_DELAY_MS)
        self._search_timer.timeout.connect(self._filter_records)
        self._preview_timer = QTimer(self, singleShot=True, interval=_PREVIEW_DELAY_MS)
        self._preview_timer.timeout.connect(self._start_preview)
        self._preview_poll = QTimer(self, interval=_PREVIEW_RESULT_INTERVAL_MS)
        self._preview_poll.timeout.connect(self._preview_completed)
        self._timer = QTimer(self, interval=_REFRESH_INTERVAL_MS)
        self._timer.timeout.connect(self.refresh)
        self._timer.start()
        QTimer.singleShot(0, self.refresh)

    def _build_ui(self) -> None:
        """组装实际面板，沿用原型的任务、文件表及预览三栏。"""
        root = QWidget()
        page = QVBoxLayout(root)
        margin = 0 if self._embedded else 9
        page.setContentsMargins(margin, margin, margin, margin)
        page.setSpacing(8)
        if not self._embedded:
            page.addWidget(self._build_window_title_bar("文件管理"))
        page.addWidget(self._build_filters())
        body = QHBoxLayout()
        body.setSpacing(8)
        self._task_card = self._build_tasks()
        body.addWidget(self._task_card)
        body.addWidget(self._build_files(), 1)
        detail = self._build_detail()
        if self._legacy:
            body.addWidget(detail)
        else:
            # 保留三栏和底栏，仅让长文件名和较高的预览在右栏内部滚动。
            self._detail_scroll = QScrollArea()
            self._detail_scroll.setFrameShape(QFrame.Shape.NoFrame)
            self._detail_scroll.setWidgetResizable(True)
            self._detail_scroll.setWidget(detail)
            body.addWidget(self._detail_scroll)
        if self._legacy:
            page.addLayout(body, 1)
        else:
            # 低矮的嵌入页可纵向滚动内容区，地址栏与底栏不参与滚动。
            surface = QWidget()
            surface.setLayout(body)
            body.setContentsMargins(0, 0, 0, 0)
            surface.setMinimumHeight(225)
            scroll = QScrollArea()
            scroll.setFrameShape(QFrame.Shape.NoFrame)
            scroll.setWidgetResizable(True)
            scroll.setWidget(surface)
            page.addWidget(scroll, 1)
        page.addWidget(self._build_footer())
        self.setCentralWidget(root)
        self._update_actions()

    def resizeEvent(self, event) -> None:
        """高缩放时按逻辑宽度分配三栏，完整保留底栏按钮。"""
        super().resizeEvent(event)
        detail = getattr(self, "_detail_scroll", None) or getattr(self, "_legacy_detail", None)
        if detail is None:
            return
        width = self.contentsRect().width()
        self._task_card.setFixedWidth(min(278, max(226, width // 4)))
        self.tasks.setColumnWidth(1, 68 if width < 1010 else 82)
        right = min(330, max(226, width * 27 // 100))
        detail.setFixedWidth(right)
        # 左右内边距与右栏滚动条预留。
        image_width = right - 40
        image_height = min(175, image_width * 9 // 16, max(80, self.height() // 4))
        self.preview.setFixedSize(image_width, image_height)
        if not self._preview_image.isNull():
            self._show_preview(self._preview_image)

    def set_context(self, aircraft_id: str = "", session_id: str = "") -> None:
        """从摄像头页按任务定位，复用当前库存、预览缓存和下载进度。"""
        self._aircraft_filter = aircraft_id
        self._session_filter = session_id
        self._closed_days.clear()
        self._task_key = (aircraft_id, session_id) if aircraft_id and session_id else None
        self._file_key = None
        controls = (self.search, self.aircraft, self.date_kind, self.date, self.available, self.media_tabs)
        for control in controls:
            control.blockSignals(True)
        self.search.setText(session_id)
        self.aircraft.clear()
        self.date_kind.setCurrentIndex(0)
        self.date.setCurrentIndex(0)
        self.available.setChecked(False)
        self.media_tabs.setCurrentIndex(0)
        for control in controls:
            control.blockSignals(False)
        self._update_filter_choices()
        self._filter_records()
        self.refresh()

    def _build_filters(self) -> QFrame:
        """组合搜索、飞机、日期和可下载筛选。"""
        toolbar = QFrame()
        toolbar.setObjectName("mediaToolbar")
        row = QHBoxLayout(toolbar)
        row.setContentsMargins(8, 7, 8, 7)
        row.setSpacing(7)
        self.search = QLineEdit(self._session_filter)
        self.search.setClearButtonEnabled(True)
        self.search.setPlaceholderText("搜索任务、文件名或航点")
        self.search.textChanged.connect(self._schedule_search)
        row.addWidget(self.search, 1)
        self.aircraft = QComboBox()
        self.aircraft.currentIndexChanged.connect(self._filter_records)
        self.date_kind = QComboBox()
        self.date_kind.addItems(["任务日期", "文件日期"])
        self.date_kind.currentIndexChanged.connect(self._change_date_kind)
        self.date = QComboBox()
        self.date.currentIndexChanged.connect(self._filter_records)
        # 为完整中文选项和日期预留边距，覆盖 Qt 对自绘箭头的最小尺寸估算。
        for combo, width in ((self.aircraft, 108), (self.date_kind, 110), (self.date, 130)):
            combo.setMinimumWidth(width if self._legacy else width - 16)
            row.addWidget(combo)
        self.available = QPushButton("仅可下载")
        row.addWidget(self.available)
        self.available.setObjectName("mediaAvailable")
        self.available.setCheckable(True)
        self.available.toggled.connect(self._filter_records)
        self._button(row, "清除筛选", self._reset_filters)
        self.refresh_button = self._button(row, "刷新", self.refresh)
        return toolbar

    def _build_tasks(self) -> QFrame:
        """用模型视图呈现日期分组，任务行按开始时间倒序。"""
        card, pane = self._card()
        card.setFixedWidth(278)
        title = QHBoxLayout()
        title.addWidget(self._label("任务", "cardTitle"))
        title.addStretch()
        self.task_count = self._label("0 个", "mediaDetail")
        title.addWidget(self.task_count)
        pane.addLayout(title)
        self.task_model = _TaskModel(self)
        self.tasks = self._table(self.task_model, "mediaTasks", 34)
        self.tasks.horizontalHeader().hide()
        self.tasks.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        self.tasks.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.Fixed)
        self.tasks.setColumnWidth(1, 82)
        self.tasks.setItemDelegateForColumn(1, _BadgeDelegate(self.tasks))
        self.tasks.clicked.connect(self._task_clicked)
        self.tasks.selectionModel().currentChanged.connect(self._task_selected)
        pane.addWidget(self.tasks)
        return card

    def _build_files(self) -> QFrame:
        """展示选中任务和轻量文件表。"""
        card, pane = self._card()
        self.task_title = self._label("正在读取媒体库…", "mediaTaskTitle")
        self.task_summary = self._label("", "mediaDetail")
        pane.addWidget(self.task_title)
        pane.addWidget(self.task_summary)
        self.media_tabs = QTabBar()
        self.media_tabs.setDrawBase(False)
        for title in ("全部", "视频", "图片"):
            self.media_tabs.addTab(title)
        self.media_tabs.currentChanged.connect(self._render_files)
        pane.addWidget(self.media_tabs, alignment=_ALIGN.AlignLeft)
        self.file_model = _FileModel(self)
        self.files = self._table(self.file_model, "mediaFiles", 40)
        self.files.horizontalHeader().setDefaultAlignment(_ALIGN.AlignLeft | _ALIGN.AlignVCenter)
        # 最窄窗口保留图标和文件类型的阅读空间，超出部分沿用表格横向滚动。
        if not self._legacy or not self._embedded:
            self.files.horizontalHeader().setMinimumSectionSize(88)
            self.task_title.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            self.task_summary.setWordWrap(True)
            self.files.setHorizontalScrollMode(QAbstractItemView.ScrollMode.ScrollPerPixel)
        self.files.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        for column, width in ((1, 78), (2, 100), (3, 140)):
            self.files.horizontalHeader().setSectionResizeMode(column, QHeaderView.ResizeMode.Interactive)
            self.files.setColumnWidth(column, width)
        self.files.setItemDelegateForColumn(3, _BadgeDelegate(self.files))
        self.files.selectionModel().currentChanged.connect(self._file_selected)
        self.files.doubleClicked.connect(self._open_media)
        pane.addWidget(self.files, 1)
        self.empty = self._label("正在读取媒体库…", "mediaDetail")
        self.empty.setAlignment(_ALIGN.AlignCenter)
        pane.addWidget(self.empty, 1)
        self.files.hide()
        self.media_tabs.hide()
        return card

    def _build_detail(self) -> QFrame:
        """显示选中媒体的缩略图、标识、状态和文件操作。"""
        card, pane = self._card()
        actions_pane = pane
        if self._legacy:
            card.setFixedWidth(330)
            if not self._embedded:
                # 旧窗独立运行时，长文件名和告警只滚动详情，底部操作始终可用。
                self._legacy_detail = card
                scroll = QScrollArea()
                scroll.setFrameShape(QFrame.Shape.NoFrame)
                scroll.setWidgetResizable(True)
                content = QWidget()
                pane = QVBoxLayout(content)
                pane.setContentsMargins(0, 0, 0, 0)
                pane.setSpacing(4)
                scroll.setWidget(content)
                scroll.viewport().setAutoFillBackground(False)
                content.setAutoFillBackground(False)
                actions_pane.addWidget(scroll, 1)
        pane.addWidget(self._label("文件预览", "cardTitle"))
        self.preview = self._label("请选择文件", "mediaPreview")
        if self._legacy:
            self.preview.setFixedSize(300, 175)
        self.preview.setAlignment(_ALIGN.AlignCenter)
        self.preview.setWordWrap(True)
        pane.addWidget(self.preview)
        self.file_title = self._label("", "mediaTaskTitle")
        self.filename = self._label("", "mediaDetail")
        self.filename.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.filename.setWordWrap(True)
        self.file_status = self._label("", "mediaStatus")
        self.file_detail = self._label("", "mediaDetail")
        self.file_detail.setWordWrap(True)
        self.command_detail = self._label("", "mediaDetail")
        self.file_note = self._label("", "mediaNote")
        self.file_note.setWordWrap(True)
        pane.addWidget(self.file_title)
        pane.addWidget(self.filename)
        metadata = QHBoxLayout()
        metadata.addWidget(self.file_status)
        metadata.addWidget(self.file_detail, 1)
        pane.addLayout(metadata)
        for label in (self.command_detail, self.file_note):
            pane.addWidget(label)
        for label in (self.file_title, self.filename, self.file_status, self.file_detail, self.command_detail, self.file_note):
            label.hide()
        actions = QHBoxLayout()
        self.open_button = self._button(actions, "播放", self._open_media, role="primary")
        self.save_button = self._button(actions, "下载", self._save_file)
        self.more_button = QPushButton("⋯")
        self.more_button.setObjectName("mediaMore")
        self.more_button.setProperty("compact", True)
        actions.addWidget(self.more_button)
        self.more_button.setFixedWidth(40)
        self.more_button.setAccessibleName("更多文件操作")
        menu = QMenu(self.more_button)
        self.directory_action = menu.addAction("打开所在目录", self._open_directory)
        self.rebuild_action = menu.addAction("从原片整段重建", self._rebuild_file)
        menu.addSeparator()
        self.delete_action = menu.addAction("删除…", self._delete_file)
        self.more_button.setMenu(menu)
        if self._legacy and not self._embedded:
            pane.addStretch()
        actions_pane.addLayout(actions)
        actions_pane.addStretch()
        return card

    def _build_footer(self) -> QFrame:
        """保留存储入口和独立的刷新、下载反馈。"""
        footer = QFrame()
        footer.setObjectName("mediaFooter")
        pane = QVBoxLayout(footer)
        pane.setContentsMargins(8, 5, 8, 5)
        pane.setSpacing(4)
        row = QHBoxLayout()
        self.storage = self._label("地面存储：未知", "mediaDetail")
        row.addWidget(self.storage)
        self.storage_usage = QProgressBar()
        self.storage_usage.setObjectName("mediaStorage")
        self.storage_usage.setTextVisible(False)
        self.storage_usage.setFixedSize(104, 7)
        self.storage_usage.hide()
        row.addWidget(self.storage_usage)
        row.addStretch()
        self.refresh_status = self._label("正在连接媒体后台…", "mediaDetail")
        self.refresh_status.setWordWrap(True)
        if not self._legacy:
            self.refresh_status.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            self.refresh_status.setAlignment(_ALIGN.AlignRight | _ALIGN.AlignVCenter)
        row.addWidget(self.refresh_status, 0 if self._legacy else 1)
        self.storage_button = self._button(row, "打开存储目录", self._open_storage_directory)
        pane.addLayout(row)
        operations = QHBoxLayout()
        self.message = self._label("", "mediaDetail")
        self.message.setWordWrap(True)
        operations.addWidget(self.message, 1)
        self.download_usage = QProgressBar()
        self.download_usage.setFixedWidth(150)
        self.download_usage.hide()
        operations.addWidget(self.download_usage)
        self.cancel_button = self._button(operations, "取消下载", self._cancel_download)
        self.cancel_button.hide()
        pane.addLayout(operations)
        self.message.hide()
        return footer

    @staticmethod
    def _label(text: str, name: str) -> QLabel:
        """创建纯文本标签，避免把媒体文件名解析成富文本。"""
        label = QLabel(text)
        label.setTextFormat(Qt.TextFormat.PlainText)
        label.setObjectName(name)
        return label

    @staticmethod
    def _card() -> tuple[QFrame, QVBoxLayout]:
        """复用主 GUI 卡片样式。"""
        frame = QFrame()
        frame.setObjectName("card")
        pane = QVBoxLayout(frame)
        pane.setContentsMargins(12, 12, 12, 12)
        pane.setSpacing(8)
        return frame, pane

    @staticmethod
    def _button(row: QHBoxLayout, text: str, action: Callable, role: str = "") -> QPushButton:
        """创建地面站统一风格的按钮。"""
        button = QPushButton(text)
        button.setProperty("compact", True)
        if role:
            button.setProperty("role", role)
        button.clicked.connect(action)
        row.addWidget(button)
        return button

    @staticmethod
    def _table(model: QAbstractTableModel, name: str, height: int) -> QTableView:
        """使用固定行高的模型视图和航点表交替行色。"""
        table = QTableView()
        table.setObjectName(name)
        table.setModel(model)
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        table.setAlternatingRowColors(True)
        table.setShowGrid(False)
        table.verticalHeader().hide()
        table.verticalHeader().setDefaultSectionSize(height)
        table.verticalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Fixed)
        return table

    def _schedule_search(self) -> None:
        """合并连续键入，避免每次按键都扫描库存。"""
        self._search_timer.start()

    def _change_date_kind(self) -> None:
        """切换任务日期与文件日期，保留仍可用的日期。"""
        self._update_filter_choices()
        self._filter_records()

    def _reset_filters(self) -> None:
        """一次清空所有筛选，不触发中间结果刷新。"""
        controls = (self.search, self.aircraft, self.date_kind, self.date, self.available)
        for control in controls:
            control.blockSignals(True)
        self.search.clear()
        self.aircraft.setCurrentIndex(0)
        self.date_kind.setCurrentIndex(0)
        self.date.setCurrentIndex(0)
        self.available.setChecked(False)
        for control in controls:
            control.blockSignals(False)
        self._update_filter_choices()
        self._filter_records()

    @staticmethod
    def _set_combo(combo: QComboBox, title: str, values: tuple[str, ...], preferred: str = "") -> None:
        """更新实际变化的选项，保留当前值。"""
        previous = combo.currentData() if combo.count() else preferred
        if combo.count() == len(values) + 1 and all(combo.itemData(i) == value for i, value in enumerate(values, 1)):
            return
        combo.blockSignals(True)
        combo.clear()
        combo.addItem(title, "")
        for value in values:
            combo.addItem(value, value)
        combo.setCurrentIndex(max(combo.findData(previous), 0))
        combo.blockSignals(False)

    def _update_filter_choices(self) -> None:
        """根据后台已准备好的索引更新筛选项。"""
        inventory = self._inventory
        aircraft = inventory.aircraft
        if self._aircraft_filter and self._aircraft_filter not in aircraft and not self.aircraft.count():
            aircraft = (*aircraft, self._aircraft_filter)
        self._set_combo(self.aircraft, "全部飞机", aircraft, self._aircraft_filter)
        days = inventory.file_days if self.date_kind.currentIndex() else inventory.task_days
        self._set_combo(self.date, "不限日期", days)

    def _filter_records(self) -> None:
        """保留最新任务优先，仅在需要时逐文件匹配。"""
        self._search_timer.stop()
        aircraft = self.aircraft.currentData()
        date = self.date.currentData()
        file_date = bool(self.date_kind.currentIndex())
        query = self.search.text().strip().casefold()
        available = self.available.isChecked()
        if not (aircraft or date or query or available):
            self._visible_tasks = self._inventory.tasks
        else:
            tasks = []
            for task in self._inventory.tasks:
                if (aircraft and task.key[0] != aircraft) or (date and not file_date and task.day != date):
                    continue
                task_found = not query or query in f"{task.start} {task.key[0]} {task.key[1]}".casefold()
                if task_found and not (available or date and file_date):
                    tasks.append(task)
                    continue
                rows = tuple(row for row in task.rows if (task_found or query in row.search)
                             and (not available or row.downloadable)
                             and (not date or not file_date or row.time.startswith(date)))
                if rows:
                    tasks.append(_Task(task.key, task.start, task.start_instant, rows,
                                   sum(row.downloadable for row in rows), task.sequence))
            self._visible_tasks = tuple(tasks)
        self._task_lookup = {task.key: task for task in self._visible_tasks}
        self.task_count.setText(f"{len(self._visible_tasks)} 个")
        self._render_tasks()
        self._render_files()

    def _render_tasks(self) -> None:
        """更新日期折叠和当前行，不因折叠清空已经打开的文件。"""
        scroll = self.tasks.verticalScrollBar().value()
        self._syncing = True
        try:
            self.task_model.show_tasks(self._visible_tasks, self._closed_days)
            if self._task_key not in self._task_lookup:
                self._task_key = next(iter(self.task_model.positions), None)
                self._file_key = None
            index = self.task_model.positions.get(self._task_key)
            if index is not None:
                self.tasks.setCurrentIndex(self.task_model.index(index, 0))
            self.tasks.verticalScrollBar().setValue(scroll)
        finally:
            self._syncing = False

    def _task_clicked(self, index: QModelIndex) -> None:
        """日期整行可点击收起或展开。"""
        entry = self.task_model.entries[index.row()]
        if isinstance(entry, str):
            if entry in self._closed_days:
                self._closed_days.remove(entry)
            else:
                self._closed_days.add(entry)
            previous = self._task_key
            self._render_tasks()
            if not previous:
                self._render_files()

    def _task_selected(self, index: QModelIndex, _previous: QModelIndex) -> None:
        """切换任务时沿用媒体类型筛选，并优先显示第一条文件。"""
        if self._syncing or not index.isValid():
            return
        entry = self.task_model.entries[index.row()]
        if isinstance(entry, _Task) and entry.key != self._task_key:
            self._task_key = entry.key
            self._file_key = None
            self._render_files()

    def _render_files(self) -> None:
        """只将当前任务的记录交给文件模型并保留选中文件。"""
        task = self._task_lookup.get(self._task_key)
        rows: tuple[_MediaRow, ...] = ()
        if task:
            self.task_title.setText(task.title)
            self.task_summary.setText(f"{task.day or '日期未知'}  ·  {len(task.rows)} 条记录  ·  {task.available} 条可下载")
            video = tuple(row for row in task.rows if row.record.get("kind") == "video")
            images = tuple(row for row in task.rows if row.record.get("kind") in ("image", "photo"))
            for index, (label, items) in enumerate(zip(("全部", "视频", "图片"), (task.rows, video, images))):
                self.media_tabs.setTabText(index, f"{label}  {len(items)}")
            rows = (task.rows, video, images)[self.media_tabs.currentIndex()]
            self.empty.setText("这个任务没有该类型的文件")
        else:
            if self._visible_tasks:
                title, reason = "任务组已收起", "点击左栏日期展开。"
            elif self._received and not self._inventory.tasks:
                title, reason = "媒体库暂无文件", "新入库的媒体会自动显示。"
            elif self._received:
                title, reason = "没有匹配的任务", "试试更改关键词或清除筛选。"
            else:
                title, reason = "正在读取媒体库…", "正在连接媒体后台。"
            self.task_title.setText(title)
            self.task_summary.clear()
            self.empty.setText(reason)
        self.files.setVisible(bool(rows))
        self.media_tabs.setVisible(task is not None)
        self.empty.setVisible(not rows)
        self._syncing = True
        try:
            self.file_model.set_rows(rows)
            index = next((i for i, row in enumerate(rows) if row.key == self._file_key), 0)
            if rows:
                current = self.files.currentIndex()
                if not current.isValid() or current.row() != index:
                    self.files.setCurrentIndex(self.file_model.index(index, 0))
                self._file_key = rows[index].key
            else:
                self._file_key = None
        finally:
            self._syncing = False
        self._show_selection()

    def _file_selected(self, index: QModelIndex, _previous: QModelIndex) -> None:
        """按稳定记录键追踪选中项。"""
        if not self._syncing:
            self._file_key = self.file_model.rows[index.row()].key if index.isValid() else None
            self._show_selection()

    def selected_record(self) -> dict[str, Any] | None:
        """返回文件表当前记录，供预览和操作共用。"""
        index = self.files.currentIndex()
        return self.file_model.rows[index.row()].record if index.isValid() else None

    def _show_selection(self) -> None:
        """把完整名称、命令序号和异常理由放进详情。"""
        index = self.files.currentIndex()
        row = self.file_model.rows[index.row()] if index.isValid() else None
        self.file_title.setVisible(row is not None)
        self.filename.setVisible(row is not None)
        self.file_status.setVisible(row is not None)
        self.file_detail.setVisible(row is not None)
        self.command_detail.hide()
        self.file_note.hide()
        if row:
            self.file_title.setText(row.title)
            self.filename.setText(row.filename or "文件名未入库")
            task = self._task_lookup.get(self._task_key)
            sequence = row.record.get("mission_sequence") or (task.sequence if task else None)
            self.file_status.setText(row.status)
            if self.file_status.property("tone") != row.tone:
                self.file_status.setProperty("tone", row.tone)
                self.file_status.style().unpolish(self.file_status)
                self.file_status.style().polish(self.file_status)
            self.file_detail.setText(f"{record_size(row.record)}  ·  {row.time[5:16]}")
            if str(sequence or "") not in ("", "0"):
                self.command_detail.setText(f"命令序号  {sequence}")
                self.command_detail.show()
            if row.record.get("state") == "incomplete":
                self.file_note.setText("录像不完整，可以查看已保存的片段。")
                self.file_note.setToolTip(record_basis(row.record))
                self.file_note.show()
            elif row.tone == "bad":
                self.file_note.setText(str(row.record.get("error") or row.record.get("missing_reason") or row.status))
                self.file_note.setToolTip(record_basis(row.record))
                self.file_note.show()
        self._update_actions()
        self._schedule_preview(row)

    def _schedule_preview(self, row: _MediaRow | None) -> None:
        """只解码当前所选文件；选中项未变时不重复加载。"""
        if row is None or not row.downloadable:
            self._preview_timer.stop()
            self.preview.setToolTip("")
            self._preview_target = None
            self._preview_image = QImage()
            self.preview.setText("暂无可预览的处理版" if row else "请选择文件")
            return
        record = row.record
        key = (row.key, row.time, row.filename, record.get("path"), record.get("download_url"),
               record.get("state"), record.get("processed_size", record.get("size")))
        if self._preview_target and self._preview_target[0] == key:
            return
        self._preview_target = (key, record)
        cached = self._preview_cache.get(key)
        if cached is not None:
            self._preview_cache.move_to_end(key)
            self._show_preview(cached)
        else:
            self._preview_image = QImage()
            self.preview.setToolTip("")
            self.preview.setText("正在加载预览…")
            self._preview_timer.start()

    def _start_preview(self) -> None:
        """单任务后台解码，新选择覆盖等待中的旧请求。"""
        if self._closed or self._preview_active or self._preview_target is None:
            return
        key, record = self._preview_target
        if key in self._preview_cache:
            return
        self._preview_active = True
        results = self._preview_results
        read_preview = self._client.preview

        def decode() -> None:
            """将处理后的少量图片字节放入结果队列，避免后台持有 Qt 窗口。"""
            try:
                results.put((key, read_preview(record), ""))
            except Exception as exc:
                results.put((key, b"", str(exc)))

        threading.Thread(target=decode, name="media-preview", daemon=True).start()
        self._preview_poll.start()

    def _preview_completed(self) -> None:
        """缓存结果，旧请求的结果不会覆盖新选择。"""
        try:
            key, data, error = self._preview_results.get_nowait()
        except Empty:
            return
        self._preview_poll.stop()
        self._preview_active = False
        image = QImage.fromData(data) if data else QImage()
        if image.isNull() and not error:
            error = "无法解码预览"
        if not image.isNull():
            self._preview_cache[key] = image
            self._preview_cache.move_to_end(key)
            if len(self._preview_cache) > _PREVIEW_CACHE_SIZE:
                self._preview_cache.popitem(last=False)
        if self._preview_target is None:
            return
        target = self._preview_target[0]
        if target == key:
            if error:
                self.preview.setText("预览不可用")
                self.preview.setToolTip(error)
            else:
                self._show_preview(image)
        elif target not in self._preview_cache and not self._preview_timer.isActive():
            self._preview_timer.start(0)

    def _show_preview(self, image: QImage) -> None:
        """保持画面比例，不裁剪原始画面。"""
        self._preview_image = image
        self.preview.setToolTip("")
        self.preview.setPixmap(QPixmap.fromImage(image).scaled(
            self.preview.size() - QSize(2, 2), Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation))

    def refresh(self) -> None:
        """异步读取和格式化媒体库存。"""
        previous = self._inventory
        self._run("refresh", lambda: self._client.inventory(previous))

    def _run(self, name: str, action: Callable[[], Any]) -> None:
        """后台执行操作，窗口销毁后丢弃结果。"""
        if name in self._busy or self._closed:
            return
        self._busy.add(name)
        if name != "refresh":
            self._message(f"正在{_ACTION_LABELS[name]}…")
        self._update_actions()
        bridge = self._bridge

        def worker() -> None:
            """把结果和失败原因投递到 Qt 线程。"""
            result, error = None, ""
            try:
                result = action()
            except _DownloadCancelled:
                result = None
            except Exception as exc:
                error = str(exc)
            try:
                bridge.done.emit(name, result, error)
            except RuntimeError:
                pass

        threading.Thread(target=worker, name=f"media-files-{name}", daemon=True).start()

    def _message(self, text: str) -> None:
        """显示操作反馈，库存刷新不会覆盖它。"""
        self.message.setText(text)
        self.message.setVisible(bool(text))

    def _completed(self, name: str, result: Any, error: str) -> None:
        """刷新状态或反馈用户显式操作的结果。"""
        self._busy.discard(name)
        if self._closed:
            return
        if name in ("save", "open"):
            self._download_cancel = None
            self.download_usage.hide()
            self.cancel_button.hide()
        if name == "refresh":
            self._finish_refresh(result, error)
        elif error:
            self._message(f"{_ACTION_LABELS[name]}失败：{error}")
        elif name in ("open", "directory", "storage_directory"):
            if result is None:
                self._message("下载已取消")
            elif QDesktopServices.openUrl(QUrl.fromLocalFile(result)):
                self._message(f"已请求系统打开：{result}")
            else:
                self._message(f"{_ACTION_LABELS[name]}失败：系统无法打开 {result}")
        elif name == "save":
            self._message(f"已下载：{result}" if result else "下载已取消")
        else:
            self._message("重建请求已提交，状态会随列表更新" if name == "rebuild" else "已删除所选记录")
            self.refresh()
        self._update_actions()

    def _finish_refresh(self, result: dict[str, Any] | None, error: str) -> None:
        """区分连接失败、空库存、筛选无结果和正常刷新。"""
        self.refresh_status.setToolTip(self._client.api_url)
        if error or result is None:
            if self._received:
                self.refresh_status.setText(f"刷新失败，正在显示上次结果：{error}")
            else:
                self.refresh_status.setText(f"连接失败：{error}")
                self.task_title.setText("无法连接媒体后台")
                self.empty.setText("检查服务连接后，点击刷新重试。")
            return
        inventory = result.get("_inventory")
        if inventory is None:
            inventory = _prepare_inventory(result.get("records", []), self._inventory)
        if not self._received or inventory is not self._inventory:
            self._inventory = inventory
            self._received = True
            self._update_filter_choices()
            self._filter_records()
        storage = result.get("storage", {})
        used, maximum = storage.get("bytes"), storage.get("max_bytes")
        self.storage.setText(f"地面存储：{human_size(used)} / {human_size(maximum) if maximum else '未设上限'}")
        self.storage.setToolTip(str(storage.get("scope", "")))
        self.storage_usage.setVisible(bool(maximum and used is not None))
        if maximum and used is not None:
            self.storage_usage.setValue(min(100, round(100 * used / maximum)))
        self.refresh_status.setText(str(result.get("error") or f"更新于 {datetime.now():%H:%M:%S}"))

    def _update_actions(self) -> None:
        """依据选中记录和后台位置启用适用操作。"""
        record = self.selected_record() or {}
        available = _is_available(record)
        active = bool(self._busy - {"refresh"})
        local = self._client.local
        video = record.get("kind") == "video"
        self.refresh_button.setEnabled("refresh" not in self._busy)
        self.storage_button.setEnabled(local and not active)
        self.storage_button.setToolTip("" if local else "存储目录位于媒体后台所在主机")
        self.open_button.setText("播放" if video or not record else "查看图片")
        self.open_button.setEnabled(available and not active)
        self.save_button.setEnabled(available and not active)
        self.directory_action.setEnabled(local and bool(record.get("path") or record.get("original_path")) and not active)
        self.delete_action.setEnabled(local and bool(record.get("id")) and not active)
        self.rebuild_action.setVisible(video and record.get("variant") == "original")
        self.rebuild_action.setEnabled(local and bool(record.get("id")) and not active)
        self.more_button.setEnabled(bool(record) and local and not active)

    def _open_storage_directory(self) -> None:
        """在后台核验本机存储目录。"""
        self._run("storage_directory", lambda: _local_storage_directory(self._client.api_url))

    def _open_directory(self) -> None:
        """仅在本机打开后端确认的文件路径所在目录。"""
        record = self.selected_record() or {}
        path = record.get("path") or record.get("original_path")
        if not path or not self._client.local:
            return
        directory = Path(path).parent

        def check_directory() -> str:
            """路径访问在后台执行。"""
            if not directory.is_dir():
                raise OSError(f"本机不存在该目录：{directory}")
            return str(directory)

        self._run("directory", check_directory)

    def _open_media(self, *_: Any) -> None:
        """优先打开已存在的本机文件，远端使用带进度的下载。"""
        record = self.selected_record()
        if not record or not _is_available(record) or self._busy - {"refresh"}:
            return
        name = _media_filename(record) or ("video.mp4" if record.get("kind") == "video" else "image.jpg")
        prefix = hashlib.sha256(str(record["id"]).encode()).hexdigest()[:16]
        cache = Path(os.environ.get("XDG_CACHE_HOME", str(Path.home() / ".cache"))) / "ardupilot-media-preview"
        cancel, progress = self._begin_download()

        def open_file() -> str:
            """本机处理版直接交给系统播放器或图片查看器。"""
            path = record.get("path")
            if self._client.local and path and Path(path).is_file():
                return str(path)
            cache.mkdir(parents=True, exist_ok=True)
            return self._client.download(record, cache / f"{prefix}-{name}", progress=progress, cancel=cancel)

        self._run("open", open_file)

    def _save_file(self) -> None:
        """选择目标并使用现有处理版接口下载。"""
        record = self.selected_record()
        if not record or not _is_available(record) or self._busy - {"refresh"}:
            return
        destination, _ = QFileDialog.getSaveFileName(self, "另存处理版", _media_filename(record) or "media")
        if destination:
            cancel, progress = self._begin_download()
            self._run("save", lambda: self._client.download(record, Path(destination), progress=progress, cancel=cancel))

    def _begin_download(self) -> tuple[threading.Event, Callable[[int, int], None]]:
        """限制进度消息频率，只在真实下载开始时显示取消按钮。"""
        self._download_id += 1
        identifier = self._download_id
        cancel = threading.Event()
        self._download_cancel = cancel
        last = 0.0
        bridge = self._bridge

        def progress(done: int, total: int) -> None:
            """压低进度更新频率，避免快盘和本机 HTTP 淹没 GUI 队列。"""
            nonlocal last
            now = monotonic()
            if done == 0 or done == total or now - last >= 0.1:
                last = now
                try:
                    bridge.progress.emit(identifier, done, total)
                except RuntimeError:
                    pass

        return cancel, progress

    def _download_progress(self, identifier: int, done: int, total: int) -> None:
        """报告字节进度，忽略已经结束的旧下载。"""
        if self._closed or identifier != self._download_id or self._download_cancel is None:
            return
        self.download_usage.setRange(0, 100 if total else 0)
        if total:
            self.download_usage.setValue(min(100, round(100 * done / total)))
        self.download_usage.show()
        self.cancel_button.setEnabled(not self._download_cancel.is_set())
        self.cancel_button.show()

    def _cancel_download(self) -> None:
        """在下一个数据块边界取消，不修改目标文件。"""
        if self._download_cancel is not None:
            self._download_cancel.set()
            self.cancel_button.setEnabled(False)
            self._message("正在取消下载…")

    def _delete_file(self) -> None:
        """用实际文件标识确认后交由现有后台接口删除。"""
        record = self.selected_record()
        if not record or not record.get("id") or not self._client.local:
            return
        task = self._task_lookup.get(self._task_key)
        description = _media_filename(record) or f"媒体记录 {record['id']}"
        dialog = QMessageBox(QMessageBox.Icon.Warning, "删除媒体", "", parent=self)
        dialog.setTextFormat(Qt.TextFormat.PlainText)
        dialog.setText(f"删除 {description}？")
        variant = self.file_model.rows[self.files.currentIndex().row()].variant
        identity = f"{task.start} · {task.key[0]} · {variant}" if task else variant
        dialog.setInformativeText(f"{identity}\n此操作可能影响原片重建。")
        delete = dialog.addButton("删除", QMessageBox.ButtonRole.DestructiveRole)
        cancel = dialog.addButton("取消", QMessageBox.ButtonRole.RejectRole)
        dialog.setDefaultButton(cancel)
        dialog.exec()
        if dialog.clickedButton() is delete:
            self._run("delete", lambda: self._client.request("/api/delete", {"id": record["id"]}))

    def _rebuild_file(self) -> None:
        """仅为本机后端的原始录像提交重建。"""
        record = self.selected_record()
        if record and record.get("id") and record.get("kind") == "video" and record.get("variant") == "original" and self._client.local:
            self._run("rebuild", lambda: self._client.request("/api/rebuild", {"id": record["id"]}))

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802
        """关闭时停止本窗口轮询和下载，服务继续运行。"""
        self._closed = True
        self._timer.stop()
        self._search_timer.stop()
        self._preview_timer.stop()
        if self._download_cancel is not None:
            self._download_cancel.set()
        self._preview_poll.stop()
        self._preview_cache.clear()
        super().closeEvent(event)
