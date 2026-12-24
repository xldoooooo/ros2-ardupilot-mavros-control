"""上位机只读帧浏览器。两个窗口共用原有 journal，各自保留筛选、选区和阅读位置。"""

from __future__ import annotations

import json
import time
import weakref
from collections import deque

from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QTextCursor
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFrame,
    QLabel,
    QLineEdit,
    QMenu,
    QSizePolicy,
    QVBoxLayout,
)

from ..upstream.journal import RawFrameJournal
from ..upstream.models import RawFrame
from ..upstream.protocol import STATUS_LABELS
from ..upstream.service import UpstreamCommunicationService
from .journal_view import JournalBar, JournalView, compact_button, text_style
from .theme import COLORS, CONTROL_HEIGHT
from .widgets import set_text_if_changed, set_tooltip_if_changed

# 保留原文档容量。每帧占一个块，多行原文也只计一次。
_DISPLAY_LIMIT = 4000
# 过滤、解析及绘制积压帧时分片，让飞行界面继续刷新。
_RENDER_BUDGET_SECONDS = 0.004
# 独立窗口和主窗沿用原有刷新间隔。
_POLL_MS = 200


class _JournalSignals(QObject):
    """只同步用户明确要求的共享清空，不改变通讯服务及线程模型。"""

    cleared = Signal(int)
    cleared_at = 0


_signals: weakref.WeakKeyDictionary[RawFrameJournal, _JournalSignals] = weakref.WeakKeyDictionary()


def _signals_for(journal: RawFrameJournal) -> _JournalSignals:
    if journal not in _signals:
        _signals[journal] = _JournalSignals()
    return _signals[journal]


class UpstreamActivity(QObject):
    """独立面板与导航入口共用最近收发时间和清空语义。"""

    def __init__(self, service: UpstreamCommunicationService, parent: QObject):
        super().__init__(parent)
        self._service = service
        self._last_sequence = 0
        self._times: dict[str, str] = {}
        _signals_for(service.journal).cleared.connect(self._clear_times)

    def _clear_times(self, sequence: int) -> None:
        self._last_sequence = sequence
        self._times.clear()

    def tooltip(self, state) -> str:
        for frame in self._service.journal.frames_after(self._last_sequence):
            self._times[frame.direction] = frame.timestamp.strftime("%H:%M:%S")
            self._last_sequence = frame.sequence
        return (
            f"{state.client_no} · {state.url}\n{state.detail}\n"
            f"RX {self._times.get('RX', '—')}    TX {self._times.get('TX', '—')}\n"
            "时间为本次地面站会话最近收发，含此前连接。发送不等于业务确认。"
        )


class UpstreamStatusLabel(QLabel):
    """底栏显示 WS 连接状态，悬停可查最近收发时间与端点。"""

    def __init__(self, service: UpstreamCommunicationService) -> None:
        super().__init__()
        self._service = service
        self._activity = UpstreamActivity(service, self)
        self.setTextFormat(Qt.TextFormat.PlainText)
        self.setObjectName("upstreamStatusLabel")
        self.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Preferred)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.poll)

    def poll(self) -> None:
        """时间来自共享缓冲，不根据时间邻近推断业务确认。"""
        try:
            state = self._service.snapshot()
        except Exception as exc:  # noqa: BLE001 - 独立服务故障不阻塞飞行界面。
            set_text_if_changed(self, "WS 状态不可用")
            set_tooltip_if_changed(self, str(exc))
            return
        dot = "●" if state.connected else "○"
        client_no = self.fontMetrics().elidedText(
            state.client_no, Qt.TextElideMode.ElideMiddle, 160,
        )
        text = f"{dot}  WS {state.state}" + (f"  ·  {client_no}" if state.connected else "")
        set_text_if_changed(self, text)
        set_tooltip_if_changed(self, self._activity.tooltip(state))

    def showEvent(self, event) -> None:
        super().showEvent(event)
        self.poll()
        self._timer.start(_POLL_MS)

    def hideEvent(self, event) -> None:
        self._timer.stop()
        super().hideEvent(event)


def _metadata(frame: RawFrame) -> tuple[str, dict]:
    """只提取原报文字段供筛选，非 JSON 文本和未知信封仍原样保留。"""
    try:
        envelope = json.loads(frame.payload)
    except (ValueError, RecursionError):
        return "原始文本", {}
    if not isinstance(envelope, dict):
        return "JSON", {}
    data = envelope
    if not ("commandNo" in data or "uavStatus" in data) and isinstance(data.get("data"), dict):
        data = envelope["data"]
    fields = {key: str(data[key]) for key in ("commandNo", "id", "clientNo", "uavStatus")
              if isinstance(data.get(key), (str, int))}
    if isinstance(envelope.get("topic"), str):
        fields["topic"] = envelope["topic"]
    command, status = fields.get("commandNo"), fields.get("uavStatus")
    if command:
        ack = frame.direction == "TX" and envelope.get("type") == "PUBLISH"
        title = f"{'接收确认 ACK' if ack else '命令'} {command}"
    elif status:
        title = f"状态 {status} {STATUS_LABELS.get(status, '')}".strip()
    else:
        return "原始帧", fields
    if not fields.get("id"):
        title += " · ID 未知"
    return title, fields


class RawFramePanel(QFrame):
    """独立维护帧显示水位和暂停快照，不创建客户端或启动任何通讯。"""

    def __init__(self, journal: RawFrameJournal, *, auto_poll: bool = True) -> None:
        super().__init__()
        self.setObjectName("card")
        self.setMinimumHeight(100)
        self._journal = journal
        self._auto_poll = auto_poll
        self._last_sequence = _signals_for(journal).cleared_at
        self._hidden_before = self._last_sequence
        self._missing = 0
        self._paused: tuple[RawFrame, ...] | None = None
        self._pending: deque[RawFrame] = deque(maxlen=_DISPLAY_LIMIT)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.poll)
        self._render = QTimer(self)
        self._render.setSingleShot(True)
        self._render.timeout.connect(self._drain)
        _signals_for(journal).cleared.connect(self._reset)
        self._timestamp = text_style(COLORS["muted"])
        self._directions = {
            "RX": text_style(COLORS["success"], bold=True, background=COLORS["success_soft"]),
            "TX": text_style(COLORS["accent"], bold=True, background=COLORS["accent_soft"]),
        }
        self._title = text_style(COLORS["text"], bold=True)
        self._message = text_style(COLORS["text"])
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 4, 8, 4)
        root.setSpacing(3)
        self.bar = JournalBar()
        tools = self.bar.filters
        self.direction = QComboBox()
        self.direction.setAccessibleName("报文方向")
        self.direction.addItem("全部方向", "")
        self.direction.addItem("RX 接收", "RX")
        self.direction.addItem("TX 发送", "TX")
        self.field = QComboBox()
        self.field.setAccessibleName("报文筛选字段")
        for label, key in (("原文", ""), ("命令号", "commandNo"), ("ID", "id"),
                           ("主题", "topic"), ("编号", "clientNo"), ("状态码", "uavStatus")):
            self.field.addItem(label, key)
        self.filter_input = QLineEdit()
        self.filter_input.setPlaceholderText("筛选报文")
        self.filter_input.setClearButtonEnabled(True)
        self.direction.currentIndexChanged.connect(self._rebuild)
        self.field.currentIndexChanged.connect(self._rebuild)
        self.filter_input.textChanged.connect(self._rebuild)
        self.raw_search_input = QLineEdit()
        self.raw_search_input.setObjectName("upstreamRawFrameSearch")
        self.raw_search_input.setPlaceholderText("查找原文")
        self.raw_search_input.setClearButtonEnabled(True)
        self.raw_search_button = compact_button("查找下一个")
        self.raw_search_button.setObjectName("searchUpstreamRawFramesButton")
        self.raw_search_button.clicked.connect(self._find_next)
        self.raw_search_input.returnPressed.connect(self._find_next)
        self.pause_button = compact_button("暂停显示")
        self.pause_button.setCheckable(True)
        self.pause_button.toggled.connect(self._pause)
        for widget in (self.direction, self.field, self.filter_input, self.raw_search_input,
                       self.raw_search_button, self.pause_button):
            tools.addWidget(widget)
        root.addWidget(self.bar)
        self.records = JournalView("upstreamRawFrameLog", _DISPLAY_LIMIT)
        self.raw_log = self.records.viewer
        self.raw_log.setPlaceholderText("当前视图暂无 WebSocket 报文")
        root.addWidget(self.records, 1)
        footer = self.bar.actions
        self.counter = QLabel()
        self.counter.setToolTip("ACK 只表示确认收到。实际执行、拒绝与可靠终态请查看事件日志。")
        footer.addWidget(self.counter)
        self.compact_count = QLabel()
        footer.addWidget(self.compact_count)
        footer.addStretch(1)
        self.auto_scroll = QCheckBox("跟随")
        self.auto_scroll.setFixedHeight(CONTROL_HEIGHT)
        self.auto_scroll.setAccessibleName("自动滚动")
        self.auto_scroll.setChecked(True)
        self.auto_scroll.setToolTip("选中或展开原文时暂缓跟随，按 Esc 取消选择")
        footer.addWidget(self.auto_scroll)
        self.clear_display = compact_button("清空显示")
        self.clear_display.setToolTip("仅清空本视图，保留另一个窗口和共享缓冲")
        self.clear_display.clicked.connect(self._hide_old)
        self.clear_raw_button = compact_button("清空共享报文")
        self.clear_raw_button.setObjectName("clearUpstreamRawFramesButton")
        self.clear_raw_button.setToolTip("清空两个窗口及共享内存帧缓冲，不影响事件日志或连接")
        self.clear_raw_button.clicked.connect(self._clear_raw_frames)
        footer.addWidget(self.clear_display)
        footer.addWidget(self.clear_raw_button)
        self.clear_menu_button = compact_button("清空")
        menu = QMenu(self.clear_menu_button)
        menu.addAction("清空本页显示", self.clear_display.click)
        menu.addAction("清空共享报文", self.clear_raw_button.click)
        self.clear_menu_button.setMenu(menu)
        footer.addWidget(self.clear_menu_button)
        footer.addWidget(self.records.original_button)
        self.bar.set_alternates(
            (self.counter, self.clear_display, self.clear_raw_button),
            (self.compact_count, self.clear_menu_button),
        )
        self._update_count()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self.bar.set_panel_height(self.height())

    def _find_next(self) -> None:
        """查找选择中的视图，末尾回绕。"""
        query = self.raw_search_input.text()
        if query and not self.raw_log.find(query):
            cursor = self.raw_log.textCursor()
            cursor.movePosition(QTextCursor.MoveOperation.Start)
            self.raw_log.setTextCursor(cursor)
            self.raw_log.find(query)

    def _pause(self, checked: bool) -> None:
        """保留暂停瞬间的帧供筛选，新报文仅更新未读数。"""
        self.pause_button.setText("继续显示" if checked else "暂停显示")
        if checked:
            self._paused = self._journal.snapshot()
            self._accept(tuple(frame for frame in self._paused if frame.sequence > self._last_sequence))
        else:
            self._paused = None
        self.poll()

    def _hide_old(self) -> None:
        frames = self._journal.snapshot()
        self._reset(frames[-1].sequence if frames else self._last_sequence)

    def _clear_raw_frames(self) -> None:
        """清空共享帧缓冲并通知同一 journal 的所有视图，含已隐藏的独立窗。"""
        frames = self._journal.snapshot()
        self._journal.clear()
        signals = _signals_for(self._journal)
        signals.cleared_at = frames[-1].sequence if frames else self._last_sequence
        signals.cleared.emit(signals.cleared_at)

    def _reset(self, sequence: int) -> None:
        self._last_sequence = self._hidden_before = sequence
        self._missing = 0
        if self._paused is not None:
            self._paused = ()
        self._pending.clear()
        self._render.stop()
        self.records.clear()
        self._update_count()

    def _rebuild(self) -> None:
        """切换筛选时只重读现有内存帧，不把清空前或暂停后的帧带回。"""
        frames = self._journal.snapshot() if self._paused is None else self._paused
        self._render.stop()
        self._pending.clear()
        self.records.clear()
        if frames:
            self._last_sequence = frames[-1].sequence
            self._pending.extend(frame for frame in frames if frame.sequence > self._hidden_before)
        self._drain()

    def poll(self) -> None:
        """按单调序号增量补齐，缓冲淘汰造成的缺口直接标明。"""
        if self._paused is not None:
            self._update_count()
            return
        self._accept(self._journal.frames_after(self._last_sequence))

    def _accept(self, incoming: tuple[RawFrame, ...]) -> None:
        if incoming:
            self._missing += max(0, incoming[0].sequence - self._last_sequence - 1)
            self._last_sequence = incoming[-1].sequence
            self._missing += max(0, len(self._pending) + len(incoming) - _DISPLAY_LIMIT)
            self._pending.extend(incoming)
            self._drain()
        else:
            self._update_count()

    def _drain(self) -> None:
        """仅渲染符合条件的帧，元数据和原始 payload 分开处理。"""
        started = time.perf_counter()
        direction = self.direction.currentData()
        field = self.field.currentData()
        needle = self.filter_input.text().strip().casefold()
        with self.records.batch(self.auto_scroll.isChecked()) as cursor:
            while self._pending:
                frame = self._pending.popleft()
                if not direction or direction == frame.direction:
                    title, fields = _metadata(frame)
                    content = fields.get(field, "") if field else frame.payload
                    if not needle or needle in content.casefold():
                        self.records.start_record(cursor, frame.payload)
                        timestamp = frame.timestamp.strftime("%H:%M:%S.%f")[:-3]
                        cursor.insertText(timestamp + "\t", self._timestamp)
                        cursor.insertText(f"  {frame.direction}  ", self._directions.get(frame.direction, self._title))
                        cursor.insertText(f"\t{self.records.display_text(title)}\t", self._title)
                        cursor.insertText(self.records.display_text(frame.payload), self._message)
                if time.perf_counter() - started >= _RENDER_BUDGET_SECONDS:
                    break
        self._update_count()
        if self._pending:
            self._render.start(0)

    def _update_count(self) -> None:
        count = 0 if self.raw_log.document().isEmpty() else self.raw_log.document().blockCount()
        text = f"显示 {count} 帧"
        if self._paused is not None:
            frames = self._journal.snapshot()
            unread = frames[-1].sequence - self._last_sequence if frames else 0
            text += f" · 未读 {unread}"
        if self._missing:
            text += f" · 缺失 {self._missing} 帧"
        else:
            text += " · ACK 仅确认收到"
        set_text_if_changed(self.counter, text)
        if self._missing:
            brief = f"缺失 {self._missing} 帧"
        elif self._paused is not None:
            brief = f"未读 {unread}"
        else:
            brief = f"{count} 帧"
        set_text_if_changed(self.compact_count, brief)
        set_tooltip_if_changed(self.compact_count, f"{text}\n{self.counter.toolTip()}")

    def showEvent(self, event) -> None:
        super().showEvent(event)
        self.poll()
        if self._auto_poll:
            self._timer.start(_POLL_MS)

    def hideEvent(self, event) -> None:
        self._timer.stop()
        super().hideEvent(event)
