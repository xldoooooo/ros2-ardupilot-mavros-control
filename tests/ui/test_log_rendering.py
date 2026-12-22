"""日志分批绘制、异步会话检索及隐藏恢复的交互边界回归。"""

from __future__ import annotations

import time

from PySide6.QtCore import QEvent, QTimer
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.qt_ui.log_panel import LogPanel
from tests.support.qt import _application


def _wait_for(predicate) -> None:
    """等待后台查询和 Qt 排版完成，不依赖固定的磁盘或桌面速度。"""
    deadline = time.monotonic() + 5.0
    while not predicate() and time.monotonic() < deadline:
        QTest.qWait(5)
    assert predicate()


def _dispose(panel: LogPanel) -> None:
    """销毁组件并确认会话归档线程自然收尾。"""
    history = panel._history
    panel.close()
    panel.deleteLater()
    QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    history._thread.join(timeout=3.0)
    assert not history._thread.is_alive()


def test_evicted_hidden_logs_remain_searchable_with_unicode_and_counts(monkeypatch) -> None:
    """热缓存淘汰、隐藏与清空均不丢会话检索或累计计数。"""
    monkeypatch.setattr("ground_station_core.qt_ui.log_panel._HISTORY_CACHE_SIZE", 20)
    _application()
    events = EventLog(max_events=8)
    panel = LogPanel(events)
    panel.show()
    first = events.info("Straße", "old <value> & line\ncontinued")
    panel.poll()
    panel.hide()
    for index in range(40):
        events.debug("worker", f"detail {index}")
        panel.poll()
    assert len(panel._events) == 20
    assert "I 1" in panel.hit_label.toolTip()
    assert "D 40" in panel.hit_label.toolTip()
    panel.search_input.setText("STRASSE")
    panel.show()
    try:
        _wait_for(lambda: "continued" in panel.displayed_text)
        assert "old <value> & line\ncontinued" in panel.displayed_text
        assert panel.viewer.document().blockCount() == 1
        panel.clear_display()
        panel._history_completed(panel._filter_generation - 1, first.sequence, (first,), "")
        assert panel.displayed_text == ""
        events.info("Straße", "new visible record")
        panel.poll()
        assert "new visible record" in panel.displayed_text
        assert "old <value>" not in panel.displayed_text
    finally:
        _dispose(panel)


def test_old_query_cannot_replace_current_filter_or_drop_live_tail(monkeypatch) -> None:
    """新筛选废弃旧结果，查询期间到达的记录按序且只显示一次。"""
    monkeypatch.setattr("ground_station_core.qt_ui.log_panel._HISTORY_CACHE_SIZE", 4)
    _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.show()
    for index in range(6):
        events.info("source", f"seed {index}")
    panel.poll()
    pending = []
    monkeypatch.setattr(panel._history, "query", lambda *args: pending.append(args))
    try:
        panel.search_input.setText("seed")
        panel._rebuild()
        old_generation = panel._filter_generation
        panel.search_input.setText("new")
        panel._rebuild()
        generation = panel._filter_generation
        boundary = panel._last_sequence
        live = events.info("source", "new tail")
        panel.poll()
        panel._history_completed(old_generation, boundary, (events.snapshot()[0],), "")
        panel._history_completed(generation, boundary, (), "")
        assert panel.displayed_text.count("new tail") == 1
        assert "seed" not in panel.displayed_text
        assert panel._last_sequence == live.sequence
    finally:
        _dispose(panel)


def test_large_render_yields_and_preserves_manual_scroll_and_text_selection() -> None:
    """大批日志可分片，关闭跟随后仍保留阅读位置与文本选择。"""
    app = _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.resize(900, 240)
    panel.show()
    assert QTest.qWaitForWindowExposed(panel)
    app.processEvents()
    try:
        for index in range(1600):
            events.info("worker", f"message {index:04d} " + "x" * 100)
        panel.poll()
        assert panel._pending
        heartbeat = []
        QTimer.singleShot(0, lambda: heartbeat.append(True))
        _wait_for(lambda: bool(heartbeat) and not panel._pending
                  and panel.viewer.document().blockCount() == 1600)
        assert panel.viewer.document().blockCount() == 1600
        panel.auto_scroll.setChecked(False)
        panel.viewer.verticalScrollBar().setValue(0)
        cursor = panel.viewer.textCursor()
        cursor.setPosition(0)
        cursor.setPosition(5, cursor.MoveMode.KeepAnchor)
        panel.viewer.setTextCursor(cursor)
        selected = panel.viewer.textCursor().selectedText()
        events.warn("worker", "new record while reading")
        panel.poll()
        app.processEvents()
        assert panel.viewer.verticalScrollBar().value() <= 2
        assert panel.viewer.textCursor().selectedText() == selected
        assert "new record while reading" in panel.displayed_text
    finally:
        _dispose(panel)


def test_archive_storage_error_preserves_search_with_explicit_warning(monkeypatch, capsys) -> None:
    """临时磁盘不可用时保留原有内存检索能力并明确告警。"""
    monkeypatch.setattr("ground_station_core.qt_ui.log_panel._HISTORY_CACHE_SIZE", 2)

    def unavailable(**_kwargs):
        """模拟归档目录不可写，不影响正常日志总线。"""
        raise OSError("test storage unavailable")

    monkeypatch.setattr("ground_station_core.qt_ui.log_history.tempfile.TemporaryDirectory", unavailable)
    _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.show()
    for index in range(4):
        events.info("source", f"record {index}")
        panel.poll()
    try:
        panel.search_input.setText("record 0")
        panel._rebuild()
        _wait_for(lambda: "record 0" in panel.displayed_text)
        assert any("回退内存历史" in event.message for event in events.snapshot())
        assert "test storage unavailable" in capsys.readouterr().err
    finally:
        _dispose(panel)


def test_source_tag_pause_and_archive_boundary(monkeypatch) -> None:
    """点来源标签精确过滤，查询暂停快照时不能夹带新增事件。"""
    from PySide6.QtCore import Qt

    monkeypatch.setattr("ground_station_core.qt_ui.log_panel._HISTORY_CACHE_SIZE", 3)
    _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.resize(900, 250)
    panel.show()
    assert QTest.qWaitForWindowExposed(panel)
    try:
        events.info("测试✈", "旧值 Straße")
        events.warn("测试✈-2", "同名前缀 Straße")
        events.error("测试✈", "告警 Straße")
        panel.poll()
        cursor = panel.viewer.document().find("测试✈")
        assert not cursor.isNull()
        cursor.setPosition(cursor.selectionStart() + 1)
        QTest.mouseClick(
            panel.viewer.viewport(), Qt.MouseButton.LeftButton,
            pos=panel.viewer.cursorRect(cursor).center(),
        )
        assert panel.source_filter.currentData() == "测试✈"
        assert "同名前缀" not in panel.displayed_text
        assert "命中 2" in panel.hit_label.text()

        panel.more_button.click()
        assert panel.more_menu.isVisible()
        actions = [action for action in panel.more_menu.actions() if not action.isSeparator()]
        assert actions == [panel.pause_action, panel.original_action, panel.alerts_action,
                           panel.reset_action, panel.clear_action]
        QTest.mouseClick(panel.more_menu, Qt.MouseButton.LeftButton,
                         pos=panel.more_menu.actionGeometry(panel.pause_action).center())
        assert panel.resume_button.isVisible() and panel.pause_action.isChecked()
        frozen = panel.displayed_text
        for index in range(5):
            events.warn("测试✈", f"新增 {index} Straße")
            panel.poll()
        assert panel.displayed_text == frozen
        assert "未读 5" in panel.hit_label.text()
        panel.search_input.setText("STRASSE")
        panel._rebuild()
        _wait_for(lambda: not panel._loading_history)
        assert panel.displayed_text == frozen
        panel.alerts_action.trigger()
        _wait_for(lambda: not panel._loading_history)
        assert panel.selected_levels() == {LogLevel.WARN, LogLevel.ERROR}
        assert "告警" in panel.displayed_text
        assert "同名前缀" not in panel.displayed_text
        assert "旧值" not in panel.displayed_text
        assert "新增" not in panel.displayed_text
        panel.resume_button.click()
        assert not panel.resume_button.isVisible() and not panel.pause_action.isChecked()
        _wait_for(lambda: not panel._loading_history)
        assert "命中 6" in panel.hit_label.text()
        assert panel.viewer.document().blockCount() == 3
        assert "新增 4" in panel.displayed_text
        panel.clear_action.trigger()
        panel.reset_action.trigger()
        _wait_for(lambda: not panel._loading_history)
        assert panel.displayed_text == ""
        assert panel.source_filter.currentIndex() == 0
        assert "W 6" in panel.hit_label.toolTip()
    finally:
        _dispose(panel)


def test_follow_does_not_extend_selection_or_replace_original() -> None:
    """选区恰好在文末时也能读取独立原文，不把新行选进去。"""
    _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.show()
    try:
        first = events.info("日志源", "<原始文字>\n第二行")
        panel.poll()
        panel.viewer.selectAll()
        panel.original_action.trigger()
        selected = panel.viewer.textCursor().selectedText()
        original = panel.records.original.toPlainText()
        assert f"[INFO] [{first.source}] {first.message}" in original
        events.warn("另一来源", "新行")
        panel.poll()
        assert panel.viewer.textCursor().selectedText() == selected
        assert panel.records.original.toPlainText() == original
        assert "新行" in panel.displayed_text
    finally:
        _dispose(panel)


def test_click_record_highlights_complete_event_without_stealing_drag_selection() -> None:
    """单击整条记录可复制，连续刷新和打开原文不会覆盖选择。"""
    from PySide6.QtCore import Qt
    from PySide6.QtGui import QTextCursor

    app = _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.resize(1260, 140)
    panel.show()
    assert QTest.qWaitForWindowExposed(panel)
    try:
        events.info("lease", "first line\nsecond line")
        events.warn("navigation", "navigation delayed")
        panel.poll()
        viewer = panel.viewer
        cursor = viewer.document().find("second line")
        cursor.setPosition(cursor.selectionStart() + 2)
        QTest.mouseClick(viewer.viewport(), Qt.MouseButton.LeftButton, pos=viewer.cursorRect(cursor).center())
        selection = viewer.textCursor().selectedText()
        assert "lease" in selection and "first line" in selection and "second line" in selection
        assert "delayed" not in selection
        assert viewer.extraSelections()
        events.info("upstream", "arrived later")
        panel.poll()
        panel.original_action.trigger()
        assert "second line" in panel.records.original.toPlainText()
        assert viewer.textCursor().selectedText() == selection
        panel.records.original_button.click()
        assert not panel.original_action.isChecked() and not panel.records.detail.isVisible()
        assert viewer.extraSelections()
        QTest.keyClick(viewer, Qt.Key.Key_Escape)
        assert not viewer.textCursor().hasSelection()
        assert not viewer.extraSelections()

        app.processEvents()
        # 拖动继续使用 Qt 原生字级选区，而非强制整行。
        cursor = viewer.document().find("navigation delayed")
        cursor.setPosition(cursor.selectionStart())
        start = viewer.cursorRect(cursor).center()
        cursor.movePosition(QTextCursor.MoveOperation.Right, QTextCursor.MoveMode.MoveAnchor, 3)
        end = viewer.cursorRect(cursor).center()
        QTest.mousePress(viewer.viewport(), Qt.MouseButton.LeftButton, pos=start)
        QTest.mouseMove(viewer.viewport(), end)
        QTest.mouseRelease(viewer.viewport(), Qt.MouseButton.LeftButton, pos=end)
        assert viewer.textCursor().selectedText() == "nav"
    finally:
        _dispose(panel)


def test_grouped_sources_bound_popup_and_filter_archived_and_live_rows(monkeypatch) -> None:
    """远端动态名字归在一组，分类同时作用于当前记录和归档历史。"""
    monkeypatch.setattr("ground_station_core.qt_ui.log_panel._HISTORY_CACHE_SIZE", 4)
    _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.show()
    try:
        events.info("onboard", "archived")
        for index in range(60):
            events.info(f"remote-rosout:node_{index:02d}", f"message #{index}")
        events.info("other", "other source")
        panel.poll()
        assert panel.group_filter.count() < 12
        assert panel.source_filter.isHidden()
        panel.group_filter.setCurrentIndex(panel.group_filter.findData("飞控与权限"))
        events.info("lease", "live")
        panel.poll()
        _wait_for(lambda: not panel._loading_history)
        assert "archived" in panel.displayed_text and "live" in panel.displayed_text
        assert "message #" not in panel.displayed_text and "other source" not in panel.displayed_text
        panel.group_filter.setCurrentIndex(panel.group_filter.findData("远端 ROS"))
        assert panel.source_filter.count() == 61
        assert panel.source_filter.maxVisibleItems() <= 10
        panel.source_filter.setCurrentIndex(panel.source_filter.findData("remote-rosout:node_00"))
        _wait_for(lambda: not panel._loading_history)
        assert "message #0" in panel.displayed_text and "message #1" not in panel.displayed_text
        assert "命中 1" in panel.hit_label.text()
    finally:
        _dispose(panel)


def test_short_log_bar_retains_level_filters_counts_and_original() -> None:
    """小屏一排工具栏可切换等级，放大后原控件与滚动阅读位置不被重建。"""
    app = _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.resize(857, 100)
    panel.show()
    try:
        for index in range(6):
            events.info("lease", f"info {index}" + "x" * 150)
        events.warn("lease", "warning")
        panel.poll()
        panel.group_filter.setCurrentIndex(panel.group_filter.findData("飞控与权限"))
        app.processEvents()
        assert panel.level_button.isVisible()
        assert panel.viewer.viewport().height() >= 2 * panel.viewer.fontMetrics().height()
        assert panel.auto_scroll.isVisible() and panel.source_filter.isVisible()
        assert not panel.records.original_button.isVisible()
        assert panel.more_button.isVisible()
        assert panel.original_action in panel.more_menu.actions()
        panel.level_menu.aboutToShow.emit()
        actions = {action.text(): action for action in panel.level_menu.actions()}
        actions["仅异常"].trigger()
        assert panel.selected_levels() == {LogLevel.WARN, LogLevel.ERROR}
        assert "info" not in panel.displayed_text and "warning" in panel.displayed_text
        assert "命中 1" in panel.compact_count.text()
        panel.original_action.trigger()
        panel.resize(1300, 180)
        app.processEvents()
        assert panel.level_checks[LogLevel.WARN].isVisible()
        assert not panel.level_checks[LogLevel.INFO].isChecked()
        assert "warning" in panel.records.original.toPlainText()
        panel.reset_action.trigger()
        assert "info" in panel.displayed_text
    finally:
        _dispose(panel)
