"""ui 闭环的 Qt 交互回归；使用共享替身，不连接实机。"""

from __future__ import annotations

from tests.support.qt import (
    _application,
    _close_window,
    _connect_simulation,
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
from ground_station_core.qt_ui.theme import (
    COLORS, ENVIRONMENT_THEMES, FLIGHT_ACTION_HEIGHT, FLIGHT_ACTION_MAX_HEIGHT,
)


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
    assert panel.search_input.height() == panel.more_button.height()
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


def test_environment_theme_tracks_session_and_clears_preview_on_disconnect() -> None:
    """环境色和水印跟随会话，重复遥测刷新不重建预览底图。"""
    from PySide6.QtGui import QPainter, QPixmap
    from PySide6.QtWidgets import QStyle, QStyleOptionButton

    window, ros = _window(_operational_snapshot(armed=False))
    canvas = window.preview.canvas
    try:
        window.resize(820, 550)
        for mode, text, watermark in (
            ("simulation", "SITL 仿真", "SIMULATION"),
            ("hardware", "已连实机", "REAL"),
            ("none", "未连接", ""),
        ):
            window._connection_mode = mode
            window._environment_active = mode != "none"
            window._refresh()
            QApplication.processEvents()
            assert window.connection_label.isVisible()
            assert window.connection_label.text() == text
            assert window.connection_label.property("environment") == mode
            assert window.station_identity.mode == mode
            assert window.flight_panel_button.property("environment") == "none"
            theme = ENVIRONMENT_THEMES["none"]
            for button, expected in (
                (window.flight_panel_button, theme.accent),
                (window.maximize_button, theme.hover),
                (window.exit_button, COLORS["danger_soft"]),
                (window.close_button, COLORS["danger"]),
            ):
                # 离屏桌面可能比窗口窄，直接用控件样式绘制悬停态。
                option = QStyleOptionButton()
                button.initStyleOption(option)
                option.state |= QStyle.StateFlag.State_MouseOver
                pixmap = QPixmap(button.size())
                pixmap.fill(Qt.GlobalColor.transparent)
                with QPainter(pixmap) as painter:
                    button.style().drawControl(QStyle.ControlElement.CE_PushButton, option, painter, button)
                pixel = pixmap.toImage().pixelColor(5, button.height() // 2)
                assert pixel.name() == expected, button.text()
            assert window.operations.environment_card.property("environment") is None
            assert window.log_buttons[0].property("environment") is None
            assert canvas._background.name() == COLORS["surface_alt"]
            assert (canvas._watermark.text() if canvas._watermark else "") == watermark
            with patch.object(canvas, "set_environment") as apply_theme:
                ros.current_snapshot = replace(ros.current_snapshot, control_rate_hz=99.0)
                window._refresh()
                apply_theme.assert_not_called()
    finally:
        _close_window(window)


def test_compact_status_menu_shadow_and_external_entries_are_present() -> None:
    """顶部保留上位机、摄像头、修正、红色退出入口和四周阴影。"""
    window, _ros = _window(_operational_snapshot(armed=False))
    try:
        assert window.findChild(type(window.connection_label), "windowTitle") is None
        assert not window.menuBar().actions()
        assert window.login_autostart_checkbox.isVisible()
        assert window.auto_connect_checkbox.isVisible()
        assert window.preflight.button.isVisible() and not window.preflight.isVisible()
        window.preflight.button.click()
        assert QApplication.activePopupWidget() is None
        assert window.reboot_fcu_button.isVisible()
        assert not window.reboot_fcu_button.isEnabled()
        QTest.mouseClick(window.upstream_panel_button, Qt.MouseButton.LeftButton)
        assert not window.preflight.isVisible() and window.workspace.isVisible()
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

        # 半程扫光峰值在 54.5% 处，切换主状态应立即变色，不能重启动画。
        banner._animation.setCurrentTime(700)
        for tone in ("active", "warn", "good", "neutral"):
            banner.set_status("状态", tone)
            assert banner._animation.currentTime() == 700
            image = banner.grab().toImage()
            peak = image.pixelColor(round(image.width() * 0.545), image.height() // 2)
            assert peak != image.pixelColor(image.width() - 10, image.height() // 2)
            if tone == "warn":
                assert peak.red() > peak.green() > peak.blue()
            elif tone == "good":
                assert peak.green() > peak.blue() > peak.red()
            elif tone == "active":
                assert peak.blue() > peak.green() > peak.red()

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
    """底栏、工具页共用连接，打开、切页、恢复布局均不重置会话。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        _connect_simulation(window)
        assert window.log_panel.isVisible()
        window.log_panel.search_input.setText("离线检查")
        window.log_panel.pause_action.trigger()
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
        assert window.log_panel.pause_action.isChecked()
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
        _connect_simulation(window)
        window.resize(850, 470)
        panel = window.operations
        panel.engineering_toggle.click()
        area = window.work_scroll
        bar = area.verticalScrollBar()
        details = panel.engineering_panel
        pitch = details.metrics["俯仰"]
        _wait_for(lambda: bar.maximum() > 0 and pitch.height() >= pitch.minimumSizeHint().height())
        assert details.table.geometry().bottom() < details.diagnostics.y()
        details.options_button.click()
        _wait_for(lambda: panel.origin_summary.isVisible())
        assert area.horizontalScrollBar().maximum() == 0
        assert panel.origin_summary.width() >= panel.origin_summary.sizeHint().width()
        assert window.log_panel.isVisible()
        window.log_buttons[0].click()
        assert not window.log_panel.isVisible()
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


def test_header_uses_authoritative_pose_and_takeoff_gate_in_both_sessions() -> None:
    """显示任务系位姿与实际起飞准入；动作切换时保留原点击位置。"""
    # 模拟已完成设频的连接，缩放跨过维护定时器时仍核对同一会话的起飞门控。
    state = replace(
        _operational_snapshot(armed=False), navigation_frame="map", on_ground=True,
        message_rates_configured=True,
        x=77.0, y=88.0, z=99.0, task_position=(-9999.12, 123.02, -199.94), task_yaw=3.14,
    )
    for mode in ("simulation", "hardware"):
        window, ros = _window(state)
        try:
            window.resize(1280, 720)
            _application().processEvents()
            controls = window.operations
            assert not window.link_badge.isVisible()
            assert not controls.takeoff_button.isEnabled() and "未连接" in window.readiness.text()
            if mode == "simulation":
                start, stop = controls.simulation_button, controls.stop_simulation_button
            else:
                start, stop = controls.hardware_button, controls.disconnect_hardware_button
            start_pos = start.mapTo(window, QPoint())
            with patch.object(window, "_confirm_action", return_value=True) as confirm:
                if mode == "simulation":
                    _connect_simulation(window)
                else:
                    start.click()
            assert confirm.called == (mode == "hardware")
            _application().processEvents()
            assert not start.isVisible() and stop.isVisible()
            assert stop.mapTo(window, QPoint()) == start_pos
            assert stop.property("role") == "danger"
            # 按钮 ID 的局部样式可能覆盖角色色，核对实际填充色。
            image = stop.grab().toImage()
            assert image.pixelColor(image.width() // 2, round(4 * image.devicePixelRatio())).name() in (
                COLORS["danger"], COLORS["danger_hover"],
            )
            assert controls.mode_summary_value.text() == "GUIDED"
            assert controls.mode_summary_value.isVisible() and not controls.compact_mode.isVisible()
            assert controls.mode_summary_value.parentWidget().x() > controls.rate_summary_value.parentWidget().x()
            assert window.waypoints.strategy_combo.currentText() == window.waypoints.selected_strategy().label
            assert window.readiness.parentWidget() is window.activity_banner
            assert not any("飞行策略" in label.text() for label in controls.environment_card.findChildren(QLabel))
            assert controls.takeoff_button.isEnabled() and window.readiness.text() == "可起飞"
            values = (controls.x_summary_value, controls.y_summary_value,
                      controls.altitude_summary_value, controls.heading_summary_value)
            assert window.navigation_switch.isChecked()
            assert [v.text() for v in values] == ["-9999.12", "+123.02", "-199.94", "+179.9"]
            ros.current_snapshot = replace(state, autopilot_mode="STABILIZE")
            window._refresh()
            assert controls.flight_card.help_icon is None
            assert controls.altitude_label.text() == "Z"
            assert "起飞目标 Z" in controls.takeoff_altitude_input.toolTip()
            for width, height in ((1280, 720), (1154, 720), (911, 512), (820, 440), (1920, 1080)):
                window.resize(width, height)
                _application().processEvents()
                inline = controls.mode_summary_value.isVisible()
                assert inline == controls.rate_summary_value.isVisible()
                assert controls.compact_mode.isVisible() != inline
                mode_label = controls.mode_summary_value if inline else controls.compact_mode
                assert "STABILIZE" in mode_label.text()
                assert mode_label.fontMetrics().horizontalAdvance(mode_label.text()) <= mode_label.width()
                assert all(v.isVisible() and v.fontMetrics().horizontalAdvance(v.text()) <= v.width()
                           for v in values)
                assert window.navigation_switch.parentWidget() is controls.environment_card
                tall = width >= 1280
                assert controls.engineering_toggle.isVisible()
                if tall:
                    assert controls.action_card.y() == controls.environment_card.y()
                    assert controls.action_card.x() > controls.environment_card.geometry().right()
                else:
                    assert controls.action_card.y() == controls.flight_card.y()
                actions = (controls.takeoff_button, controls.hover_button, controls.manual_button, controls.land_button)
                for button in actions:
                    assert button.height() == (FLIGHT_ACTION_MAX_HEIGHT if tall else FLIGHT_ACTION_HEIGHT)
                    assert button.width() >= button.sizeHint().width()
                    assert button.visibleRegion().contains(button.rect().center())
                assert actions[0].width() == actions[2].width() == actions[3].width() <= actions[1].width()
                assert actions[0].geometry().right() < actions[1].x()
                assert actions[1].geometry().right() < actions[2].x()
                assert actions[2].geometry().right() < actions[3].x()
            if mode == "hardware":
                ros.current_snapshot = replace(state, battery_valid=True, battery_voltage=20.0)
                window._refresh()
                assert not controls.takeoff_button.isEnabled() and "电池" in window.readiness.text()
                assert "电池" not in window.activity_banner.message_label.text()
                ros.current_snapshot = replace(ros.current_snapshot, local_position_valid=False)
                window._refresh()
                assert "定位" in window.readiness.text() and "电池" in window.activity_banner.message_label.text()
            window._task.queued("takeoff")
            ros.current_snapshot = state
            window._refresh()
            assert not controls.takeoff_button.isEnabled() and "回执" in window.readiness.text()
            assert "电池" not in window.activity_banner.message_label.text()
            window._task.discard("takeoff")
            ros.current_snapshot = replace(state, endpoint_conflict=True)
            window._refresh()
            assert "冲突" in window.readiness.text() and not controls.takeoff_button.isEnabled()
            assert all(v.text() == "--" for v in values)
            assert not ros.calls
        finally:
            _close_window(window)


def test_header_keeps_protective_landing_visible_on_every_page_until_recovery() -> None:
    """普通消息、换页和折叠详情不能覆盖保护原因，历史原因不能污染恢复后的状态。"""
    from ground_station_core.models import FlightMode, WaypointFlightStrategy

    app = _application()
    hover = _operational_snapshot(armed=True)
    landing = replace(hover, active_mode=FlightMode.LAND, autopilot_mode="LAND", controller_active=False)
    cause = "检测到多个姿态 setpoint 发布者"
    protected = replace(landing, setpoint_conflict=True, failsafe_reason=cause)
    window, ros = _window(protected)
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        panel, chip = window.operations, window.readiness
        window.resize(1280, 720)
        # 使用真实导航和公共顶栏，工具内容用占位控件避免接触外部服务。
        with patch.object(window, "_create_tool", side_effect=lambda key: QLabel(key)):
            for page in ("flight", "upstream", "files", "correction", "camera"):
                window._show_page(page)
                window.show_log_action.setChecked(False)
                window._refresh()
                window.activity_banner.set_message("普通消息", LogLevel.INFO, state="success")
                window._refresh()
                app.processEvents()
                assert not panel.engineering_toggle.isChecked() and not window.log_panel.isVisible()
                assert chip.isVisible() and chip.property("tone") == "bad"
                assert "保护降落" in chip.text() and "姿态发布冲突" in chip.text()
                assert chip.fontMetrics().horizontalAdvance(chip.text()) <= chip.contentsRect().width()
                assert cause in chip.toolTip()
                modes = (window.operations.mode_summary_value, window.operations.compact_mode)
                assert any(label.isVisible() and "LAND" in label.text() for label in modes)
                assert panel.land_button.isEnabled() and not panel.hover_button.isEnabled()

        window.resize(820, 460)
        ros.current_snapshot = replace(
            protected, local_position_valid=False, flight_strategy=WaypointFlightStrategy.HOVER_ON_OBSTACLE,
        )
        window._refresh()
        app.processEvents()
        assert "姿态发布冲突" in chip.text() and "定位失效" in chip.text()
        assert chip.fontMetrics().horizontalAdvance(chip.text()) <= chip.contentsRect().width()
        # 冲突消失后若机载仍处于保护降落，继续显示原因，直到模式或原因解除。
        ros.current_snapshot = replace(landing, failsafe_reason=cause)
        window._refresh()
        assert "保护降落" in chip.text() and "冲突" in chip.text()
        ros.current_snapshot = landing
        window._refresh()
        assert chip.text() == "已武装 · 降落" and chip.property("tone") == "active"
        assert cause not in chip.toolTip() and panel.land_button.isEnabled()
        ros.current_snapshot = replace(hover, failsafe_reason=cause)
        window._refresh()
        assert "悬停" in chip.text() and cause not in chip.toolTip()
        assert panel.hover_button.isEnabled()
        ros.current_snapshot = replace(_operational_snapshot(armed=False), failsafe_reason=cause)
        window._refresh()
        assert chip.text() == "可起飞" and chip.property("tone") == "good"
        assert not ros.calls
    finally:
        _close_window(window)


def test_header_shows_live_control_faults_without_changing_landing_gate() -> None:
    """已武装时常显当前冲突和定位失效；控制权丢失时仍保留机载保护原因。"""
    from ground_station_core.models import FlightMode

    app = _application()
    hover = _operational_snapshot(armed=True)
    window, ros = _window(hover)
    try:
        window.resize(911, 512)
        _connect_simulation(window)
        window.show_log_action.setChecked(False)
        panel, chip = window.operations, window.readiness
        for fault, expected in (
            (replace(hover, setpoint_conflict=True), "姿态发布冲突"),
            (replace(hover, local_position_valid=False), "定位失效"),
            (replace(hover, navigation_frame="map", navigation_ready=False), "地图定位失效"),
            (replace(hover, thrust_mode_verified=False), "推力未验证"),
        ):
            ros.current_snapshot = fault
            window._refresh()
            app.processEvents()
            assert expected in chip.text() and chip.property("tone") == "bad"
            assert chip.fontMetrics().horizontalAdvance(chip.text()) <= chip.contentsRect().width()
            assert panel.land_button.isEnabled() and not panel.hover_button.isEnabled()
        ros.current_snapshot = replace(
            hover, active_mode=FlightMode.FAILSAFE, control_authority=False,
            failsafe_reason="地面站控制租约超时",
        )
        window._refresh()
        assert "保护悬停" in chip.text() and "租约超时" in chip.text()
        assert not panel.land_button.isEnabled()
        ros.current_snapshot = hover
        window._refresh()
        assert "悬停" in chip.text() and chip.property("tone") == "active"
        assert panel.land_button.isEnabled() and panel.hover_button.isEnabled()
        assert not ros.calls
    finally:
        _close_window(window)


def test_log_and_active_calibration_remain_visible_on_short_desktop() -> None:
    """720p 的两类日志均不能遮住活动航线、校准提示、任务进度及接管。"""
    from ground_station_core.models import FlightMode

    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window.resize(1280, 720)
        _connect_simulation(window)
        panel = window.waypoints
        panel.replace_waypoints(((1., 0., 1., 0.), (2., 0., 1., 0.)), "离线布局")
        window._refresh()
        ticket = window._send_waypoints(panel.waypoints)
        ros.current_snapshot = replace(
            ros.current_snapshot, active_mode=FlightMode.WAYPOINT, active_command_sequence=ticket,
            active_command_source_id=ros.source_id, active_command_lease_generation=ros.lease_generation,
            waypoint_count=2, waypoint_index=2, calibration_active=True, calibration_detail="等待融合结果",
        )
        window._refresh()
        for index in (0, 1):
            if index:
                window.log_buttons[index].click()
            _application().processEvents()
            for widget in (window.activity_banner, panel.status_label, window.log_pages.currentWidget(),
                           window.operations.hover_button, window.operations.land_button):
                assert widget.visibleRegion().contains(widget.rect().center())
            assert "等待融合结果" in panel.status_label.text()
            assert "1/2" in panel.progress_summary
        window.manual_button.click()
        _application().processEvents()
        back = window.manual_button
        assert back.isVisible() and "等待融合结果" in back.toolTip()
        assert [action for action, _ in ros.calls] == ["waypoints"]
    finally:
        _close_window(window)


def test_gallery_uses_production_controls_without_device_services() -> None:
    """样板与主站共用字号、控件高度和日志组件，操作只写示例日志。"""
    from PySide6.QtWidgets import (
        QCheckBox,
        QComboBox,
        QDoubleSpinBox,
        QLineEdit,
        QSpinBox,
    )

    from ground_station_core.qt_ui.style_gallery import create_gallery
    from ground_station_core.qt_ui.theme import CONTROL_HEIGHT
    from ground_station_core.qt_ui.widgets import Card

    app = _application()
    gallery = create_gallery()
    try:
        gallery.show()
        app.processEvents()
        chips = gallery.findChildren(QLabel, "environmentChip")
        assert {chip.property("environment") for chip in chips} == {"none", "simulation", "hardware"}
        assert all(chip.height() == CONTROL_HEIGHT for chip in chips)
        card = gallery.findChild(Card)
        for kind in (QPushButton, QComboBox, QDoubleSpinBox, QLineEdit, QSpinBox):
            assert card.findChild(kind).height() == CONTROL_HEIGHT
        card.findChild(QCheckBox).click()
        assert not card.findChild(QSpinBox).isEnabled()
        button = card.findChild(QPushButton)
        button.click()
        assert button.text() in gallery.findChild(LogPanel).viewer.toPlainText()
    finally:
        gallery.close()
        gallery.deleteLater()
        app.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_page_modes_restore_independently_and_reset() -> None:
    """自动显示飞行工作区，通讯页按需打开，恢复布局时一起收回。"""
    state = _operational_snapshot(armed=False)
    window, _ = _window(state)
    try:
        window.flight_panel_button.actions()[1].trigger()
        assert window.workspace.isWindow() and window.log_pages.isVisible()
        window.upstream_panel_button.actions()[1].trigger()
        assert window._upstream_panel.window() is not window
        assert window.workspace.isVisible()
    finally:
        _close_window(window)
    window, _ = _window(state)
    try:
        assert window.workspace.isWindow() and window.workspace.isVisible()
        assert not window._tool_pages
        window.upstream_panel_button.click()
        panel = window._upstream_panel
        assert panel.window() is not window and panel.isVisible()
        window._reset_layout()
        assert window.workspace.window() is window and window.workspace.isVisible()
        assert panel.window() is window and not panel.isVisible()
        window.upstream_panel_button.click()
        assert panel.isVisible() and not window.workspace.isVisible()
    finally:
        _close_window(window)


def test_module_buttons_follow_snapshots_without_changing_flight_controls() -> None:
    """切换健康状态时保持按钮位置、任务入口和飞行门控，断开后撤销机载状态。"""
    from ground_station_core.models import CalibrationConfig, VideoServiceSnapshot

    state = replace(_operational_snapshot(armed=False), avoidance_ready=True,
                    calibration_config=CalibrationConfig(frozenset({0}), 2, 1))
    window, ros = _window(state)
    try:
        window.resize(820, 550)
        window._environment_active = True
        window._connection_mode = "hardware"
        upstream = replace(window._upstream.snapshot(), connected=True, desired_connected=True, media_error="")
        video = VideoServiceSnapshot(service_available=True, running=True, state="running")
        window._upstream.snapshot = lambda: upstream
        ros.video_snapshot = lambda: video
        window._refresh()
        _application().processEvents()
        buttons = window._module_buttons
        assert all(button.tone == "good" for button in buttons)
        assert window.operations.takeoff_button.isEnabled()
        assert window.nav_left.geometry().right() < window.window_controls.x()
        positions = [button.geometry() for button in buttons]
        upstream = replace(upstream, connected=False, connection_failures=2, media_error="存储异常")
        video = replace(video, running=False, state="stopped")
        ros.current_snapshot = replace(state, avoidance_ready=False, calibration_config=None,
                                       calibration_service_error="校准服务状态超时")
        window._refresh()
        _application().processEvents()
        assert [b.tone for b in buttons] == ["bad", "warn", "warn", "bad", "warn", "good"]
        assert "超时" in window.correction_panel_button.toolTip()
        assert "避障未就绪" in window.waypoints.parameters_button.toolTip()
        assert [button.geometry() for button in buttons] == positions
        assert window.operations.takeoff_button.isEnabled() and not ros.calls
        window._environment_active = False
        window._connection_mode = "none"
        window._refresh()
        assert [b.tone for b in buttons] == ["bad", "unknown", "warn", "unknown", "unknown", "unknown"]
    finally:
        _close_window(window)


def test_calibration_indicator_tracks_idle_warning_expiry_and_disconnect() -> None:
    """接收过的状态过期显示失联，切换会话后不沿用旧告警。"""
    from ground_station_core.models import CalibrationConfig
    from ground_station_core.qt_ui.module_status import calibration_status
    from ground_station_core.ros_controller import _VehicleStateStore

    store = _VehicleStateStore("test")
    store.update_calibration(None, warning="配置不完整")
    assert calibration_status(store.snapshot()) == ("warn", "配置不完整")
    with patch("ground_station_core.ros_controller.time.monotonic", return_value=10):
        store.update_calibration(CalibrationConfig(frozenset({0}), 2, 1))
        assert calibration_status(store.snapshot())[0] == "good"
    with patch("ground_station_core.ros_controller.time.monotonic", return_value=14):
        assert calibration_status(store.snapshot())[0] == "bad"
        store.mark_disconnected()
        assert calibration_status(store.snapshot())[0] == "unknown"
