"""ui 闭环的 Qt 交互回归；使用共享替身，不连接实机。"""

from __future__ import annotations

from tests.support.qt import (
    _application,
    _close_window,
    _operational_snapshot,
    _window,
)
from dataclasses import replace
from unittest.mock import patch
from PySide6.QtCore import QEvent, QObject, QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QLabel, QMessageBox, QPushButton
from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.qt_ui.log_panel import LogPanel


def test_log_panel_combines_independent_source_generated_levels() -> None:
    """DEBUG 默认关闭；各等级仍可独立组合且不猜测消息严重度。"""
    application = _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.show()
    events.debug("source", "debug line")
    events.info("source", "warning word but source says info")
    events.warn("source", "warn line")
    events.error("source", "error line")
    events.info("source", "long " + "payload " * 100)
    panel.poll()
    assert panel.viewer.horizontalScrollBar().value() == 0
    assert not panel.level_checks[LogLevel.DEBUG].isChecked()
    assert "debug line" not in panel.displayed_text
    panel.level_checks[LogLevel.DEBUG].setChecked(True)
    panel.level_checks[LogLevel.INFO].setChecked(False)
    panel.level_checks[LogLevel.WARN].setChecked(False)
    application.processEvents()

    assert panel.selected_levels() == frozenset((LogLevel.DEBUG, LogLevel.ERROR))
    assert "debug line" in panel.displayed_text
    assert "error line" in panel.displayed_text
    assert "warn line" not in panel.displayed_text
    assert "warning word but source says info" not in panel.displayed_text
    assert panel.search_input.height() == panel.clear_button.height()
    assert not any(label.text() == "等级" for label in panel.findChildren(QLabel))
    panel.close()


def test_stable_refresh_skips_reapplying_unchanged_widget_state() -> None:
    """稳定快照仍被读取，但不得重复写门控属性或触发 tooltip 事件。"""

    class TooltipCounter(QObject):
        """统计应用级 tooltip 变化，验证周期刷新不会制造事件风暴。"""

        def __init__(self) -> None:
            super().__init__()
            self.changes = 0

        def eventFilter(self, watched: object, event: QEvent) -> bool:  # noqa: N802
            if event.type() == QEvent.Type.ToolTipChange:
                self.changes += 1
            return super().eventFilter(watched, event)

    window, ros = _window(_operational_snapshot(armed=False))
    application = _application()
    counter = TooltipCounter()
    application.installEventFilter(counter)
    try:
        with (
            patch.object(
                window.operations,
                "apply_availability",
                wraps=window.operations.apply_availability,
            ) as apply_operations,
            patch.object(
                window.waypoints,
                "apply_availability",
                wraps=window.waypoints.apply_availability,
            ) as apply_waypoints,
        ):
            window._refresh()
            application.processEvents()
            assert apply_operations.call_count == 0
            assert apply_waypoints.call_count == 0
            assert counter.changes == 0

            # 快照数值变化仍须立即进入原有遥测显示路径。
            ros.current_snapshot = replace(ros.current_snapshot, z=1.234)
            window._refresh()
            application.processEvents()
            assert window.operations.altitude_summary_value.text() == "+1.23"
            assert apply_operations.call_count == 0

            # 门控输入变化时，两块面板仍各完整应用一次原逻辑。
            window._environment_active = True
            window._connection_mode = "simulation"
            window._refresh()
            assert apply_operations.call_count == 1
            assert apply_waypoints.call_count == 1
    finally:
        application.removeEventFilter(counter)
        _close_window(window)


def test_compact_status_menu_shadow_and_external_entries_are_present() -> None:
    """顶部保留上位机、摄像头、修正、红色退出入口和四周阴影。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    try:
        assert window.findChild(type(window.connection_label), "windowTitle") is None
        assert [action.text() for action in window.menuBar().actions()] == [
            "设置",
            "帮助",
        ]
        assert [action.text() for action in window.settings_menu.actions()[:2]] == [
            "显示实时日志",
            "恢复默认布局",
        ]
        window.settings_menu.popup(window.mapToGlobal(QPoint(30, 40)))
        _application().processEvents()
        assert window.login_autostart_checkbox.isVisible()
        assert window.auto_connect_checkbox.isVisible()
        assert window.reboot_fcu_button.isVisible()
        window.settings_menu.hide()
        assert window.upstream_panel_button.isVisible()
        assert window.upstream_panel_button.text() == "上位机通讯"
        assert window.camera_panel_button.isVisible()
        assert window.camera_panel_button.text() == "摄像头"
        assert window.correction_panel_button.isVisible()
        assert window.correction_panel_button.text() == "标记校准"
        assert not hasattr(window, "terminal_button")
        assert window.exit_button.isVisible()
        assert window.exit_button.text() == "退出"
        assert window.exit_button.property("role") == "danger"
        assert window.camera_panel_button.x() > window.upstream_panel_button.x()
        assert window.correction_panel_button.x() > window.camera_panel_button.x()
        assert window.exit_button.x() > window.correction_panel_button.x()
        assert window.windowFlags() & Qt.WindowType.FramelessWindowHint
        assert window.testAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        assert window.outer_window_frame.graphicsEffect() is not None
        assert window.outer_window_frame.geometry() == window.rect().adjusted(
            14, 14, -14, -14
        )
        assert window.window_surface.graphicsEffect() is None
        assert window.minimize_button.isVisible()
        assert window.maximize_button.isVisible()
        assert window.close_button.isVisible()
        assert window._resize_edges_at(0, 0) == (Qt.Edge.LeftEdge | Qt.Edge.TopEdge)
        assert window._resize_edges_at(window.width(), window.height()) == (
            Qt.Edge.RightEdge | Qt.Edge.BottomEdge
        )
        assert window.activity_banner.maximumHeight() <= 42
        for badge in (
            window.link_badge,
            window.aircraft_badge,
            window.mode_badge,
            window.control_badge,
        ):
            assert badge.maximumHeight() <= 42
    finally:
        _close_window(window)


def test_all_message_boxes_use_frameless_shadow_surface() -> None:
    """确认、警告、帮助和关于共用带标题、边框与阴影的子窗口实现。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    dialog = window._message_box(
        "确认起飞",
        "已读取 5 个绝对本地 ENU 航点（单次上限 256 个）。\n"
        "Yaw 按角度读取，确认后将清空并替换当前 GUI 航点列表。\n\n"
        "该操作不会取消已经发送到机载端的任务。",
        QMessageBox.Icon.Warning,
        QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
        QMessageBox.StandardButton.Cancel,
    )
    try:
        dialog.show()
        QTest.qWait(50)
        QApplication.instance().processEvents()
        assert dialog.windowFlags() & Qt.WindowType.FramelessWindowHint
        assert dialog.testAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        assert dialog.surface.graphicsEffect() is not None
        assert dialog.surface.geometry() == dialog.rect().adjusted(14, 14, -14, -14)
        title = dialog.findChild(type(window.connection_label), "dialogTitle")
        close_button = dialog.findChild(QPushButton, "dialogCloseButton")
        assert title is not None
        assert close_button is not None
        assert dialog.defaultButton() is dialog.button(
            QMessageBox.StandardButton.Cancel
        )
        assert dialog.width() >= 430
        assert dialog.height() >= 180
        message_label = dialog.findChild(QLabel, "qt_msgbox_label")
        assert message_label is not None
        assert message_label.height() >= message_label.heightForWidth(
            message_label.width()
        )
    finally:
        dialog.close()
        _close_window(window)


def test_maximized_window_removes_shadow_margin_and_restores_it() -> None:
    """最大化时不保留透明缝隙，还原后恢复完整外缘阴影。"""
    from tests.support.qt import _wait_for

    window, _ros = _window(_operational_snapshot(armed=False))
    try:
        window._toggle_maximized()
        _wait_for(lambda: window.isMaximized() and window.contentsMargins().left() == 1)
        assert window.isMaximized()
        assert window.contentsMargins().left() == 1
        assert not window._window_shadow.isEnabled()
        assert window.outer_window_frame.property("windowMaximized") is True
        assert window.maximize_button.text() == "❐"

        window._toggle_maximized()
        _wait_for(lambda: not window.isMaximized() and window.contentsMargins().left() == 15)
        assert not window.isMaximized()
        assert window.contentsMargins().left() == 15
        assert window._window_shadow.isEnabled()
        assert window.outer_window_frame.property("windowMaximized") is False
        assert window.maximize_button.text() == "□"
    finally:
        _close_window(window)


def test_log_auto_scroll_can_be_disabled() -> None:
    """关闭自动滚动后，追加日志不得把视口强制拉到底部。"""
    application = _application()
    events = EventLog()
    panel = LogPanel(events)
    panel.resize(640, 240)
    panel.show()
    application.processEvents()

    for index in range(80):
        events.info("source", f"seed line {index:03d} " + ("x" * 40))
    panel.poll()
    application.processEvents()

    vertical = panel.viewer.verticalScrollBar()
    assert vertical.maximum() > 0
    vertical.setValue(0)
    panel.auto_scroll.setChecked(False)
    application.processEvents()
    assert vertical.value() == 0

    events.info("source", "new line while auto-scroll disabled " + ("y" * 40))
    panel.poll()
    application.processEvents()
    # 允许 1px 量级布局误差，但绝不能跳到末尾。
    assert vertical.value() <= 2
    assert vertical.value() < vertical.maximum()
    panel.close()


def test_activity_banner_animation_lifecycle_and_rendering() -> None:
    """扫光连续更新、终态单闪/循环及实际绘制均在隔离 Qt 中检查。"""
    from PySide6.QtCore import QAbstractAnimation
    from ground_station_core.qt_ui.widgets import ActivityBanner

    application = _application()
    banner = ActivityBanner()
    banner.resize(600, 42)
    banner.show()
    application.processEvents()
    try:
        banner.set_message("启动中", LogLevel.INFO, state="busy")
        banner._animation.setCurrentTime(300)
        first = banner.grab().toImage()
        banner.set_message("等待连接", LogLevel.WARN, state="busy")
        assert banner._animation.currentTime() == 300
        banner._animation.setCurrentTime(800)
        assert first != banner.grab().toImage()
        assert banner._animation.loopCount() == -1

        banner.set_message("完成", LogLevel.INFO)
        banner._animation.setCurrentTime(600)
        assert banner._glow.color().green() > banner._glow.color().red()
        assert banner._glow.color().alpha() > 200
        banner._animation.setCurrentTime(1200)
        assert banner._animation.state() == QAbstractAnimation.State.Stopped
        assert banner._glow.color().alpha() == 0
        banner.set_message("另一操作完成", LogLevel.INFO)
        assert banner._animation.state() == QAbstractAnimation.State.Running

        banner.set_message("导入失败", LogLevel.WARN)
        banner._animation.setCurrentTime(1800)
        assert banner._animation.state() == QAbstractAnimation.State.Running
        assert banner._animation.loopCount() == -1
        assert banner._glow.color().red() > banner._glow.color().green()
        banner.set_message("重新启动", LogLevel.INFO, state="busy")
        assert banner._glow.color().alpha() == 0
        banner.set_message("空闲", state="idle")
        assert banner._animation.state() == QAbstractAnimation.State.Stopped
    finally:
        banner.close()
        banner.deleteLater()
        application.processEvents()


def test_footer_shares_journal_and_keeps_event_filters_while_collapsed() -> None:
    """底栏、独立窗口共用连接，打开、切页、恢复布局均不重置会话。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._initialize_simulation()
        window.log_buttons[0].click()
        window.log_panel.search_input.setText("离线检查")
        window.log_panel.pause_button.click()
        window.log_buttons[1].click()
        window._upstream.journal.append("RX", "接收样例")
        window.frame_panel.poll()
        assert window.frame_panel.isVisible()
        assert "接收样例" in window.frame_panel.raw_log.toPlainText()
        window.frame_panel.raw_search_input.setFocus()
        QTest.keyClick(window.frame_panel.raw_search_input, Qt.Key.Key_W)
        assert not ros.calls
        window.log_buttons[1].click()
        assert not window.show_log_action.isChecked()
        window._reset_layout()
        assert window.log_panel.isVisible() and not window.frame_panel.isVisible()
        assert window.log_panel.pause_button.isChecked()
        assert window.log_panel.search_input.text() == "离线检查"
        assert window.operations.land_button.isVisible() and window.operations.land_button.isEnabled()
        assert sum(name == "start" for name, _ in window._upstream.calls) == 1
    finally:
        _close_window(window)


def test_short_desktop_keeps_flight_controls_visible_above_scrollable_details() -> None:
    """高缩放小屏展开详情与日志时，中间区域滚动，接管动作和完整遥测仍可达。"""
    from tests.support.qt import _wait_for

    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._initialize_simulation()
        window.resize(850, 470)
        panel = window.operations
        panel.engineering_toggle.click()
        area = window.work_scroll
        bar = area.verticalScrollBar()
        _wait_for(lambda: bar.maximum() > 0 and (
            panel.attitude_value.height() >= panel.attitude_value.minimumSizeHint().height()
        ))
        window.log_buttons[0].click()
        _wait_for(lambda: not window.log_panel.visibleRegion().isEmpty() and bar.value() > 0)
        for button in (panel.hover_button, panel.land_button):
            assert button.isEnabled() and button.visibleRegion().contains(button.rect().center())
        assert not ros.calls
        ros.current_snapshot = replace(ros.current_snapshot, onboard_available=False)
        window._refresh()
        assert window.aircraft_badge.value_label.text() == "飞控未知"
        assert window.mode_badge.value_label.text() == window.control_badge.value_label.text() == "--"
        assert panel.control_authority_chip.property("tone") != "good"
    finally:
        _close_window(window)
