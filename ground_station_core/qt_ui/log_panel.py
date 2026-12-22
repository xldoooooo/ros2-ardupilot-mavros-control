"""实时结构化日志查看器，支持分级、精确来源、全文筛选和暂停阅读。"""

from __future__ import annotations

import time
from collections import deque
from typing import ClassVar

from PySide6.QtCore import QObject, QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtGui import QTextCharFormat
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFrame,
    QLabel,
    QLineEdit,
    QMenu,
    QVBoxLayout,
    QWidget,
)

from ..event_log import EventLog, LogEvent, LogLevel
from .journal_view import JournalBar, JournalView, compact_button, text_style
from .log_history import SOURCE_GROUPS, SessionLogHistory, source_group
from .theme import COLORS, CONTROL_HEIGHT

# 与原文本框容量一致；完整会话由后台归档保存供筛选。
_HISTORY_CACHE_SIZE = 8000
# 每次排版只占用少量事件循环时间，突发日志继续排队。
_RENDER_BUDGET_SECONDS = 0.004
_RENDER_BATCH_SIZE = 64
# 合并连续键入的搜索，不延迟日志接收或业务状态刷新。
_SEARCH_DELAY_MS = 100


class _HistoryBridge(QObject):
    """只把后台历史查询的纯数据送回 Qt 线程。"""

    completed = Signal(int, int, object, str, int)


class _SourceCombo(QComboBox):
    """收起时保留长节点名的首尾，展开列表和精确筛选使用完整名称。"""

    def initStyleOption(self, option) -> None:
        super().initStyleOption(option)
        # 为下拉箭头和两侧留白预留宽度。
        option.currentText = self.fontMetrics().elidedText(
            option.currentText, Qt.TextElideMode.ElideMiddle, self.width() - 38,
        )


class LogPanel(QFrame):
    """增量读取共享日志缓冲；筛选只影响显示，不更改原始事件。"""

    _LEVEL_COLORS: ClassVar = {
        LogLevel.DEBUG: (COLORS["muted"], COLORS["background"]),
        LogLevel.INFO: (COLORS["accent"], COLORS["accent_soft"]),
        LogLevel.WARN: (COLORS["warning"], COLORS["warning_soft"]),
        LogLevel.ERROR: (COLORS["danger"], COLORS["danger_soft"]),
    }

    def __init__(self, event_log: EventLog, parent: QWidget | None = None) -> None:
        """创建工具栏、计数器和只读富文本日志框。"""
        super().__init__(parent)
        self.setObjectName("card")
        self.setMinimumHeight(100)
        self._event_log = event_log
        self._events: deque[LogEvent] = deque(maxlen=_HISTORY_CACHE_SIZE)
        self._counts = {level: 0 for level in LogLevel}
        self._history = SessionLogHistory()
        self.destroyed.connect(self._history.close)
        self._history_bridge = _HistoryBridge(self)
        self._history_bridge.completed.connect(self._history_completed)
        self._filter_generation = 0
        self._loading_history = False
        self._history_error = ""
        self._display_dirty = False
        self._pending: deque[LogEvent] = deque(maxlen=_HISTORY_CACHE_SIZE)
        self._query_tail: deque[LogEvent] = deque(maxlen=_HISTORY_CACHE_SIZE)
        self._render_timer = QTimer(self)
        self._render_timer.setSingleShot(True)
        self._render_timer.timeout.connect(self._drain_pending)
        self._search_timer = QTimer(self)
        self._search_timer.setSingleShot(True)
        self._search_timer.setInterval(_SEARCH_DELAY_MS)
        self._search_timer.timeout.connect(self._rebuild)
        self._timestamp_format = text_style(COLORS["muted"])
        self._message_format = text_style(COLORS["text"])
        self._source_formats: dict[str, QTextCharFormat] = {}
        self._sources: list[str] = []
        self._level_formats = {
            level: text_style(color, bold=True, background=bg)
            for level, (color, bg) in self._LEVEL_COLORS.items()
        }
        self._last_sequence = 0
        self._missing = 0
        self._hidden_before_sequence = 0
        # 暂停和隐藏只冻结阅读水位，归档和累计计数始终推进。
        self._read_until = 0
        self._paused_sequence: int | None = None
        self._hits = 0

        root = QVBoxLayout(self)
        root.setContentsMargins(8, 4, 8, 4)
        root.setSpacing(3)
        self.bar = JournalBar()
        toolbar = self.bar.filters
        self.level_button = compact_button("级别")
        self.level_menu = QMenu(self.level_button)
        self.level_button.setMenu(self.level_menu)
        self.level_menu.aboutToShow.connect(self._level_menu)
        toolbar.addWidget(self.level_button)
        self.level_checks: dict[LogLevel, QCheckBox] = {}
        for level in LogLevel:
            checkbox = QCheckBox(level.label)
            checkbox.setObjectName(f"logLevel{level.label.title()}")
            checkbox.setFixedHeight(CONTROL_HEIGHT)
            checkbox.setChecked(level is not LogLevel.DEBUG)
            checkbox.setToolTip(f"独立显示或隐藏 {level.label} 日志")
            checkbox.setStyleSheet(f"color: {self._LEVEL_COLORS[level][0]}; font-weight: 600;")
            checkbox.toggled.connect(self._rebuild)
            self.level_checks[level] = checkbox
            toolbar.addWidget(checkbox)

        self.group_filter = self._source_combo("日志来源分类", 118)
        self.group_filter.setToolTip("先选来源分类，再选择具体来源，也可直接点击日志内的来源标签")
        self.group_filter.setMaxVisibleItems(len(SOURCE_GROUPS) + 1)
        self.group_filter.setObjectName("logSourceGroup")
        self.group_filter.addItem("全部来源", "")
        for group in SOURCE_GROUPS:
            self.group_filter.addItem(group, group)
        self.group_filter.currentIndexChanged.connect(self._change_group)
        toolbar.addWidget(self.group_filter)
        self.source_filter = self._source_combo("组内精确来源", 154)
        self.source_filter.view().setMinimumWidth(280)
        self.source_filter.setObjectName("logSourceFilter")
        self.source_filter.addItem("组内全部", "")
        self.source_filter.hide()
        self.source_filter.currentIndexChanged.connect(self._rebuild)
        toolbar.addWidget(self.source_filter)
        self.search_input = QLineEdit()
        self.search_input.setObjectName("logSearchInput")
        self.search_input.setProperty("compact", True)
        self.search_input.setPlaceholderText("来源或消息")
        self.search_input.setClearButtonEnabled(True)
        self.search_input.textChanged.connect(self._schedule_search)
        toolbar.addWidget(self.search_input, 1)
        root.addWidget(self.bar)

        self.records = JournalView("logViewer", _HISTORY_CACHE_SIZE)
        self.viewer = self.records.viewer
        self.viewer.setPlaceholderText("当前视图暂无匹配日志")
        self.viewer.anchorClicked.connect(self._choose_source)
        root.addWidget(self.records, 1)

        footer = self.bar.actions
        self.hit_label = QLabel()
        self.compact_count = QLabel()
        self.hit_label.setObjectName("mutedLabel")
        footer.addWidget(self.hit_label)
        footer.addWidget(self.compact_count)
        self.auto_scroll = QCheckBox("跟随")
        self.auto_scroll.setFixedHeight(CONTROL_HEIGHT)
        self.auto_scroll.setAccessibleName("自动滚动")
        self.auto_scroll.setObjectName("logAutoScroll")
        self.auto_scroll.setChecked(True)
        self.auto_scroll.setToolTip("选中或展开原文时暂缓跟随，按 Esc 取消选择")
        footer.addWidget(self.auto_scroll)
        # 常态只留跟随和更多。暂停、原文开启时就地提供恢复入口。
        self.resume_button = compact_button("继续显示")
        self.resume_button.hide()
        footer.addWidget(self.resume_button)
        self.more_button = compact_button("更多 ▾")
        self.more_button.setAccessibleName("更多事件日志操作")
        self.more_menu = QMenu(self.more_button)
        self.more_menu.setToolTipsVisible(True)
        self.pause_action = self.more_menu.addAction("暂停显示")
        self.pause_action.setCheckable(True)
        self.pause_action.toggled.connect(self._pause)
        self.resume_button.clicked.connect(self.pause_action.trigger)
        self.original_action = self.more_menu.addAction("查看原文")
        self.original_action.setToolTip(self.records.original_button.toolTip())
        self.original_action.setCheckable(True)
        self.original_action.toggled.connect(self.records.original_button.setChecked)
        self.records.original_button.toggled.connect(self.original_action.setChecked)
        self.records.detail.layout().addWidget(
            self.records.original_button, 0, Qt.AlignmentFlag.AlignTop
        )
        self.more_menu.addSeparator()
        self.alerts_action = self.more_menu.addAction("仅异常", self._show_alerts)
        self.alerts_action.setToolTip("只看 WARN 和 ERROR")
        self.reset_action = self.more_menu.addAction("重置筛选", self._reset_filters)
        self.reset_action.setToolTip("重置来源、等级和关键字筛选")
        self.more_menu.addSeparator()
        self.clear_action = self.more_menu.addAction("清空显示", self.clear_display)
        self.clear_action.setToolTip("只隐藏当前记录，保留累计计数、归档和日志文件")
        self.more_button.clicked.connect(self._show_menu)
        footer.addWidget(self.more_button)
        self.bar.set_alternates(
            (*self.level_checks.values(), self.hit_label),
            (self.level_button, self.compact_count),
        )
        self._update_counts()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self.bar.set_panel_height(self.height())

    def _show_menu(self) -> None:
        """与按钮右侧对齐，留给 Qt 根据屏幕边缘调整弹出方向。"""
        pos = self.more_button.rect().bottomRight()
        pos.setX(pos.x() - self.more_menu.sizeHint().width() + 1)
        self.more_menu.popup(self.more_button.mapToGlobal(pos))

    def _level_menu(self) -> None:
        """小屏按需提供分级开关，沿用真实复选框作为唯一筛选状态。"""
        menu = self.level_menu
        menu.clear()
        for level, check in self.level_checks.items():
            action = menu.addAction(f"{level.label}    {self._counts[level]}")
            action.setCheckable(True)
            action.setChecked(check.isChecked())
            action.triggered.connect(check.setChecked)
        menu.addSeparator()
        menu.addAction(self.alerts_action)
        menu.addAction(self.reset_action)

    @staticmethod
    def _source_combo(title: str, width: int) -> QComboBox:
        """限制弹层行数和宽度，远端节点名过长时保留可读后缀。"""
        combo = _SourceCombo()
        combo.setAccessibleName(title)
        combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        combo.setFixedWidth(width)
        combo.setMaxVisibleItems(7)
        combo.setStyleSheet("QComboBox { combobox-popup: 0; }")
        combo.view().setMaximumWidth(300)
        combo.view().setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        combo.view().setTextElideMode(Qt.TextElideMode.ElideMiddle)
        return combo

    def _add_source(self, source: str) -> None:
        self.source_filter.addItem(source.removeprefix("remote-rosout:"), source)
        self.source_filter.setItemData(
            self.source_filter.count() - 1, source, Qt.ItemDataRole.ToolTipRole,
        )
        self.source_filter.setItemText(0, f"组内全部 ({self.source_filter.count() - 1})")
        self.source_filter.setEnabled(True)

    def _change_group(self, _index: int = 0, *, exact: str = "") -> None:
        """先按模块过滤，只有选中的模块才展示具体来源。"""
        group = self.group_filter.currentData()
        with QSignalBlocker(self.source_filter):
            self.source_filter.clear()
            self.source_filter.addItem("暂无来源", "")
            self.source_filter.setEnabled(False)
            if group:
                for source in sorted(self._sources):
                    if source_group(source) == group:
                        self._add_source(source)
            self.source_filter.setVisible(bool(group))
            self.source_filter.setCurrentIndex(self.source_filter.findData(exact))
        self._rebuild()

    def _choose_source(self, url) -> None:
        """行内链接用稳定的来源序号，不依赖下拉列表排序和分类。"""
        source = self._sources[int(url.path())]
        with QSignalBlocker(self.group_filter):
            self.group_filter.setCurrentIndex(self.group_filter.findData(source_group(source)))
        self._change_group(exact=source)

    @property
    def displayed_text(self) -> str:
        """返回当前筛选后的纯文本，供复制与自动化回归使用。"""
        return self.viewer.toPlainText()

    def poll(self) -> int:
        """增量收集与归档日志；隐藏或暂停时只更新数据，不构造富文本。"""
        if self._history.error:
            self._warn_history(self._history.error)
        incoming = self._event_log.events_after(self._last_sequence)
        if not incoming:
            return 0
        self._events.extend(incoming)
        self._history.append(incoming)
        self._missing += max(0, incoming[0].sequence - self._last_sequence - 1)
        self._last_sequence = incoming[-1].sequence
        for event in incoming:
            self._counts[event.level] += 1
            if event.source not in self._source_formats:
                style = text_style(COLORS["success"], background=COLORS["success_soft"])
                style.setAnchor(True)
                style.setAnchorHref(f"source:{len(self._sources)}")
                style.setToolTip(f"{source_group(event.source)} · 只看 {event.source}")
                self._sources.append(event.source)
                self._source_formats[event.source] = style
                if source_group(event.source) == self.group_filter.currentData():
                    self._add_source(event.source)
        if (self._paused_sequence is None and self.isVisible()
                and not self.window().isMinimized() and not self._search_timer.isActive()):
            self._accept(incoming)
        self._update_counts()
        return len(incoming)

    def _accept(self, events: tuple[LogEvent, ...]) -> None:
        """合并增量结果；历史查询尚在运行时单独保存实时尾部。"""
        self._read_until = events[-1].sequence
        key = self._filter_key()
        target = self._query_tail if self._loading_history else self._pending
        for event in events:
            if self._matches(event, key):
                self._hits += 1
                target.append(event)
        if not self._loading_history:
            self._drain_pending()

    def _pause(self, checked: bool) -> None:
        """按当前序号冻结显示，暂停后仍能对同一份快照筛选。"""
        self._paused_sequence = self._last_sequence if checked else None
        self.resume_button.setVisible(checked)
        if not checked:
            self._catch_up()
        self._update_counts()

    def _catch_up(self) -> None:
        """优先在原文档后补齐，保留手动滚动位置和选区。越过热缓存再查历史。"""
        until = self._last_sequence if self._paused_sequence is None else self._paused_sequence
        gap = until > self._read_until and self._events and self._read_until < self._events[0].sequence - 1
        if self._display_dirty or gap:
            self._rebuild()
            return
        missed = tuple(event for event in self._events if self._read_until < event.sequence <= until)
        if missed:
            self._accept(missed)
            self._update_counts()
        elif self._pending:
            self._drain_pending()

    def clear_display(self) -> None:
        """隐藏已有记录，保留累计计数与可用归档，不影响源日志。"""
        self.poll()
        self._hidden_before_sequence = self._last_sequence
        self._read_until = self._last_sequence
        if self._paused_sequence is not None:
            self._paused_sequence = self._last_sequence
        self._cancel_render()
        self._search_timer.stop()
        self.records.clear()
        self._display_dirty = False
        self._hits = 0
        self._update_counts()

    def selected_levels(self) -> frozenset[LogLevel]:
        """返回当前独立勾选的日志等级集合。"""
        return frozenset(
            level for level, checkbox in self.level_checks.items() if checkbox.isChecked()
        )

    def _set_levels(self, lowest: LogLevel) -> None:
        for level, checkbox in self.level_checks.items():
            with QSignalBlocker(checkbox):
                checkbox.setChecked(level >= lowest)
        self._rebuild()

    def _show_alerts(self) -> None:
        self._set_levels(LogLevel.WARN)

    def _reset_filters(self) -> None:
        with QSignalBlocker(self.group_filter), QSignalBlocker(self.source_filter), QSignalBlocker(self.search_input):
            self.group_filter.setCurrentIndex(0)
            self.source_filter.setCurrentIndex(0)
            self.source_filter.hide()
            self.search_input.clear()
        self._set_levels(LogLevel.INFO)

    def _filter_key(self) -> tuple:
        """每个批次只读取一次筛选控件，循环中只处理纯数据。"""
        return (self._hidden_before_sequence, self.selected_levels(),
                self.search_input.text().strip().casefold(),
                self.group_filter.currentData(), self.source_filter.currentData())

    @staticmethod
    def _matches(event: LogEvent, key: tuple) -> bool:
        """与归档查询使用相同的精确来源和 Unicode 子串匹配。"""
        hidden, levels, needle, group, source = key
        return (event.sequence > hidden and event.level in levels
                and (not group or group == source_group(event.source))
                and (not source or source == event.source)
                and (not needle or needle in f"{event.source} {event.message}".casefold()))

    def _drain_pending(self) -> None:
        """分批插入带格式的文本，每批仅排版和跟随滚动一次。"""
        self._render_timer.stop()
        if not self._pending or not self.isVisible() or self.window().isMinimized():
            return
        started = time.perf_counter()
        with self.records.batch(self.auto_scroll.isChecked()) as cursor:
            for _ in range(_RENDER_BATCH_SIZE):
                if not self._pending:
                    break
                event = self._pending.popleft()
                self.records.start_record(cursor, (
                    f"[{event.timestamp.isoformat(timespec='milliseconds')}] "
                    f"[{event.level.label}] [{event.source}] {event.message}"
                ))
                timestamp = event.timestamp.strftime("%H:%M:%S.%f")[:-3]
                cursor.insertText(timestamp + "\t", self._timestamp_format)
                cursor.insertText(f"  {event.level.label:<5}  ", self._level_formats[event.level])
                cursor.insertText("\t", self._message_format)
                cursor.insertText(f"  {self.records.display_text(event.source)}  ", self._source_formats[event.source])
                cursor.insertText("\t" + self.records.display_text(event.message), self._message_format)
                if time.perf_counter() - started >= _RENDER_BUDGET_SECONDS:
                    break
        if self._pending:
            self._render_timer.start(0)

    def _cancel_render(self) -> None:
        self._filter_generation += 1
        self._loading_history = False
        self._pending.clear()
        self._query_tail.clear()
        self._render_timer.stop()

    def _schedule_search(self, _text: str) -> None:
        """合并连续输入并立即废弃旧查询及尚未绘制的旧结果。"""
        self._cancel_render()
        self._search_timer.start()

    def _rebuild(self, _unused: object = None) -> None:
        """筛选当前会话；热缓存内直接匹配，更早历史交给后台归档。"""
        self.source_filter.setToolTip(self.source_filter.currentData() or "当前组的全部来源")
        self._search_timer.stop()
        self._cancel_render()
        if not self.isVisible() or self.window().isMinimized():
            self._display_dirty = True
            return
        self._display_dirty = False
        self._read_until = self._last_sequence if self._paused_sequence is None else self._paused_sequence
        self._hits = 0
        key = self._filter_key()
        if sum(self._counts.values()) <= len(self._events):
            self._replace_display(tuple(
                event for event in self._events
                if event.sequence <= self._read_until and self._matches(event, key)
            ))
            return
        self._loading_history = True
        self._update_counts()
        self._history.query(
            self._filter_generation, self._read_until, *key, _HISTORY_CACHE_SIZE,
            self._history_bridge.completed.emit,
        )

    def _warn_history(self, error: str) -> None:
        if error and error != self._history_error:
            self._history_error = error
            self._event_log.warn("ui", error)
            self._update_counts()

    def _history_completed(
        self, generation: int, sequence: int, events: object, error: str, total: int | None = None,
    ) -> None:
        """只接纳当前筛选结果，并补齐查询期间新到达的匹配日志。"""
        if generation != self._filter_generation:
            return
        self._loading_history = False
        self._warn_history(error)
        if events is None:
            key = self._filter_key()
            events = tuple(event for event in self._events
                           if event.sequence <= sequence and self._matches(event, key))
            total = len(events)
        tail = tuple(event for event in self._query_tail if event.sequence > sequence)
        self._query_tail.clear()
        self._replace_display((*events, *tail), total)

    def _replace_display(self, events: tuple[LogEvent, ...], total: int | None = None) -> None:
        """完整计数包含热缓存以外的命中和检索期间的实时尾部。"""
        self._hits = len(events) if total is None else self._hits + total
        self.records.clear()
        self._pending.extend(events)
        self._update_counts()
        self._drain_pending()

    def showEvent(self, event) -> None:
        """恢复显示时补齐隐藏期间的日志，不重建已保持同步的文本。"""
        super().showEvent(event)
        self._catch_up()

    def _update_counts(self) -> None:
        """命中、未读和归档异常直接显示，悬停可查各级累计。"""
        summary = "检索中…" if self._loading_history else f"命中 {self._hits}"
        if self._hits > _HISTORY_CACHE_SIZE:
            summary += f" · 显示最近 {_HISTORY_CACHE_SIZE}"
        if self._paused_sequence is not None:
            summary += f" · 未读 {self._last_sequence - self._paused_sequence}"
        if self._history_error:
            summary += " · 归档异常"
        if self._missing:
            summary += f" · 漏收 {self._missing}"
        self.hit_label.setText(summary)
        counters = (
            f"累计  D {self._counts[LogLevel.DEBUG]} · I {self._counts[LogLevel.INFO]} · "
            f"W {self._counts[LogLevel.WARN]} · E {self._counts[LogLevel.ERROR]}"
        )
        instructions = [counters, self._history_error]
        if self._missing:
            instructions.append("源日志缓冲已淘汰部分记录，计数仅包含界面收到的事件。")
        self.hit_label.setToolTip("\n".join(filter(None, instructions)))
        self.level_button.setText(f"级别 {len(self.selected_levels())}/{len(self.level_checks)}")
        if self._missing or self._history_error:
            brief = "归档异常" if self._history_error else f"漏收 {self._missing}"
        elif self._paused_sequence is not None:
            brief = f"未读 {self._last_sequence - self._paused_sequence}"
        else:
            brief = summary.split(" · ")[0]
        self.compact_count.setText(brief)
        self.compact_count.setToolTip(f"{summary}\n{self.hit_label.toolTip()}")
