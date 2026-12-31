"""flight 闭环的 Qt 交互回归；使用共享替身，不连接实机。"""

from __future__ import annotations

from tests.support.qt import (
    _application,
    _close_window,
    _connect_simulation,
    _operational_snapshot,
    _window,
)
import math
from dataclasses import replace
from unittest.mock import patch
from PySide6.QtCore import QEvent, QPoint, QPointF, Qt
from PySide6.QtGui import QKeyEvent, QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QLabel
from ground_station_core.config import (
    HARDWARE_BATTERY_GOOD_VOLTAGE,
    HARDWARE_BATTERY_WARNING_VOLTAGE,
    LAND_SPEED,
    SIMULATION_BATTERY_GOOD_PERCENTAGE,
    SIMULATION_BATTERY_WARNING_PERCENTAGE,
    STATUS_RATE_TARGET_HZ,
    STATUS_RATE_TOLERANCE_HZ,
    TAKEOFF_SPEED,
    VELOCITY_SCALE,
)
from ground_station_core.event_log import LogLevel
from ground_station_core.models import CommandResult, FlightMode, VehicleSnapshot
from ground_station_core.qt_ui.odin_readout import OdinReading
from ground_station_core.qt_ui.state import derive_availability


def test_land_remains_available_in_every_armed_mode_and_busy_workflow() -> None:
    """可靠持权链上的任何已武装状态都允许幂等重发 LAND。"""
    snapshot = _operational_snapshot(armed=True)
    for mode in FlightMode:
        availability = derive_availability(
            replace(snapshot, active_mode=mode),
            ros_ready=True,
            busy=True,
            closing=False,
            environment_active=True,
            connection_mode="simulation",
            waypoint_count=1,
            waypoint_running=True,
            flight_sequence_active=True,
        )
        assert availability.land, mode
        assert not availability.takeoff

    # 重复发送仍必须服从真实链路边界，不会绕过关闭或端点冲突。
    closing = derive_availability(
        snapshot,
        ros_ready=True,
        busy=False,
        closing=True,
        environment_active=True,
        connection_mode="simulation",
        waypoint_count=1,
        waypoint_running=False,
    )
    assert not closing.land


def test_all_coordinate_inputs_ignore_mouse_wheel() -> None:
    """航点数值框与原点配置对话框内的数值框都不得因滚轮改变数值。"""
    from ground_station_core.qt_ui.operations_panel import OriginConfigDialog

    window, _ros = _window(_operational_snapshot(armed=False))
    dialog = OriginConfigDialog(window.operations.origin(), parent=window)
    try:
        controls = (
            dialog.latitude_input,
            dialog.longitude_input,
            dialog.altitude_input,
            window.operations.takeoff_altitude_input,
            window.operations.takeoff_speed_input,
            window.operations.land_speed_input,
            window.waypoints.x_input,
            window.waypoints.y_input,
            window.waypoints.z_input,
            window.waypoints.yaw_input,
        )
        assert len(controls) == 10
        for control in controls:
            # 滚轮语义与生产状态门控正交；逐个临时启用后直接投递事件。
            control.setEnabled(True)
            original = control.value()
            local_position = QPointF(control.rect().center())
            global_position = QPointF(control.mapToGlobal(QPoint(5, 5)))
            event = QWheelEvent(
                local_position,
                global_position,
                QPoint(0, 0),
                QPoint(0, 120),
                Qt.MouseButton.NoButton,
                Qt.KeyboardModifier.NoModifier,
                Qt.ScrollPhase.NoScrollPhase,
                False,
            )
            QApplication.sendEvent(control, event)
            assert control.value() == original
            assert not event.isAccepted()
    finally:
        dialog.close()
        _close_window(window)


def test_simulation_skips_takeoff_confirmation_but_hardware_keeps_it() -> None:
    """仿真起飞直接发送；相同操作在实机会话仍受默认取消确认保护。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        assert not window.operations.takeoff_button.isEnabled()
        _connect_simulation(window)
        window._refresh()
        assert window.operations.takeoff_button.isEnabled()

        window._confirm_action = lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError("仿真起飞不得弹出二次确认")
        )
        window.operations.takeoff_altitude_input.setValue(0.5)
        window._takeoff()
        assert ros.calls == [("takeoff", (0.5, 0, 2, 1))]

        window._task.discard("takeoff")
        window._connection_mode = "hardware"
        window._refresh()
        window._confirm_action = lambda *_args, **_kwargs: False
        window._takeoff()
        assert ros.calls == [("takeoff", (0.5, 0, 2, 1))]
        window._confirm_action = lambda *_args, **_kwargs: True
        window._takeoff()
        assert ros.calls == [("takeoff", (0.5, 0, 2, 1)), ("takeoff", (0.5, 0, 2, 1))]
        assert not window.operations.takeoff_button.isEnabled()
    finally:
        _close_window(window)


def test_simulation_skips_land_confirmation_but_hardware_keeps_it() -> None:
    """仿真 LAND 直接发送，实机 LAND 的二次确认与取消语义保持不变。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window._confirm_action = lambda *_args, **_kwargs: (_ for _ in ()).throw(
            AssertionError("仿真降落不得弹出二次确认")
        )
        window._land()
        assert ros.calls == [("land", None)]

        window._task.discard("land")
        window._connection_mode = "hardware"
        window._refresh()
        window._confirm_action = lambda *_args, **_kwargs: False
        window._land()
        assert ros.calls == [("land", None)]
        window._confirm_action = lambda *_args, **_kwargs: True
        window._land()
        assert ros.calls == [("land", None), ("land", None)]
    finally:
        _close_window(window)


def test_speed_presets_and_manual_selectors_match_ui_scope() -> None:
    """起降参数与手动选择器均跟随对应动作的状态门控。"""
    window, ros = _window(_operational_snapshot(armed=False))
    try:
        operations = window.operations
        assert operations.takeoff_speed() == TAKEOFF_SPEED
        assert operations.land_speed() == LAND_SPEED
        assert "暂不下传飞控" in operations.takeoff_speed_input.toolTip()
        assert "暂不下传飞控" in operations.land_speed_input.toolTip()
        assert operations.takeoff_altitude_input.suffix() == "m"
        assert operations.takeoff_speed_input.suffix() == "m/s"
        assert operations.land_speed_input.suffix() == "m/s"
        assert all(
            control.buttonSymbols() == control.ButtonSymbols.UpDownArrows
            for control in (
                operations.takeoff_altitude_input,
                operations.takeoff_speed_input,
                operations.land_speed_input,
            )
        )
        assert not operations.takeoff_button.isEnabled()
        assert not operations.takeoff_altitude_input.isEnabled()
        assert not operations.takeoff_speed_input.isEnabled()
        assert not operations.land_button.isEnabled()
        assert not operations.land_speed_input.isEnabled()
        assert all(
            not control.isEnabled()
            for control in (
                operations.coordinate_mode_combo,
                operations.left_sensitivity_combo,
                operations.right_sensitivity_combo,
            )
        )
        assert all(
            control.toolTip() == window._availability.flight_reason
            for control in (
                operations.coordinate_mode_combo,
                operations.left_sensitivity_combo,
                operations.right_sensitivity_combo,
            )
        )

        _connect_simulation(window)
        window._refresh()
        assert operations.takeoff_button.isEnabled()
        assert operations.takeoff_altitude_input.isEnabled()
        assert operations.takeoff_speed_input.isEnabled()
        assert not operations.land_button.isEnabled()
        assert not operations.land_speed_input.isEnabled()
        assert not operations.coordinate_mode_combo.isEnabled()
        assert not operations.left_sensitivity_combo.isEnabled()
        assert not operations.right_sensitivity_combo.isEnabled()

        ros.current_snapshot = _operational_snapshot(armed=True)
        window._refresh()
        assert not operations.takeoff_button.isEnabled()
        assert not operations.takeoff_altitude_input.isEnabled()
        assert not operations.takeoff_speed_input.isEnabled()
        assert operations.land_button.isEnabled()
        assert operations.land_speed_input.isEnabled()
        assert operations.coordinate_mode_combo.isEnabled()
        assert operations.left_sensitivity_combo.isEnabled()
        assert operations.right_sensitivity_combo.isEnabled()
        assert "机体坐标" in operations.coordinate_mode_combo.toolTip()
        assert "低 0.5×" in operations.left_sensitivity_combo.toolTip()
        assert "低 0.5×" in operations.right_sensitivity_combo.toolTip()
        assert operations.stop_simulation_button.text() == "终止仿真"
        assert operations.stop_simulation_button.property("role") == "danger"
    finally:
        _close_window(window)


def test_flight_details_distinguish_task_and_local_targets_and_clear_on_disconnect() -> None:
    """详情分开标注任务与本地目标，定位失效仍能查门控，链路失效不留旧值。"""
    sample = replace(
        _operational_snapshot(armed=True), navigation_frame="map", x=11.2, y=22.4,
        task_position=(123.45, -456.78, 1.22), task_yaw=math.radians(-106),
        task_velocity=(0.11, -0.04, 0.13), target_x=2.45, target_y=-0.21, target_z=1.25,
        target_yaw=math.radians(19.5), target_vx=0.35, target_vy=-0.12, target_vz=0.05,
        target_yaw_rate=0.17, max_jitter_ms=0.72, deadline_miss_count=2,
    )
    window, ros = _window(sample)
    try:
        _connect_simulation(window)
        window.operations.engineering_toggle.click()
        window._refresh()
        details = window.operations.engineering_panel
        assert details.actual_frame.text() == "map"
        assert [cell.text() for cell in details.actual] == [
            "+123.45", "-456.78", "+1.22", "-106.0", "+0.11", "-0.04", "+0.13", "—",
        ]
        assert any(label.text() == "FCU local" and label.isVisible() for label in details.table.findChildren(QLabel))
        expected = ["+2.45", "-0.21", "+1.25", "+19.5", "+0.35", "-0.12", "+0.05", "+0.17"]
        assert [cell.text() for cell in details.target] == expected
        assert details.metrics["最大抖动"].text() == "0.72 ms"
        assert details.metrics["周期超期"].text() == "2 次"

        ros.current_snapshot = replace(
            sample, local_position_valid=False, thrust_mode_verified=False, setpoint_conflict=True,
        )
        window._refresh()
        assert all(cell.text() == "—" for cell in details.actual)
        assert [cell.text() for cell in details.target] == expected
        for key, label, tone in (("本地定位", "无效", "bad"), ("推力模式", "未验证", "warn"),
                                 ("姿态发布", "冲突", "bad")):
            assert details.metrics[key].text() == label
            assert details.metrics[key].property("tone") == tone
        assert "就绪" not in window.navigation_label.text()
        assert "飞控本地定位无效" in window.navigation_label.toolTip()

        ros.current_snapshot = replace(sample, endpoint_conflict=True)
        window._refresh()
        assert not details.live.isVisible() and not window.aircraft_badge.isVisible()
        assert "多个机载发布者" in window.link_badge.value_label.text()
        assert all(cell.text() == "—" for cell in details.target)
        ros.current_snapshot = sample
        window._refresh()
        assert details.live.isVisible() and window.aircraft_badge.isVisible()
        assert details.metrics["姿态发布"].property("tone") == "good"
        ros.current_snapshot = replace(sample, onboard_available=False)
        window._refresh()
        assert not details.live.isVisible() and window.link_badge.isVisible()
        details.options_button.click()
        assert window.interface_label.isVisible() and window.operations.origin_summary.isVisible()
        assert not ros.calls
    finally:
        _close_window(window)


def test_raw_odin_row_does_not_substitute_estimate_or_follow_map_transform() -> None:
    """飞控、Odin 与目标分列展示，无传感器的仿真不生成 Odin 数据。"""
    snapshot = replace(
        _operational_snapshot(armed=False), navigation_frame="map", task_position=(7.1, 8.2, 9.3),
        task_yaw=0.0, target_x=4.6,
    )
    window, ros = _window(snapshot)
    try:
        _connect_simulation(window)
        details = window.operations.engineering_panel
        window.operations.engineering_toggle.click()
        with patch.object(window.preview, "update_snapshot", return_value=OdinReading()) as update:
            window._refresh()
            assert update.call_args.kwargs["odin"] and not details.odin_note.isVisible()
            details.update_odin(OdinReading(), simulation=False)
            assert details.odin_note.isVisible() and "等待 Odin" in details.odin_note.text()
            assert all(cell.text() == "—" for cell in details.odin)
            update.return_value = OdinReading((1.2, -2.3, 0.4, -89.1, -2.5, 1.7))
            window._refresh()
            assert details.odin_note.isVisible()
            assert details.actual_frame.text() == "map" and details.odin_row[1].text() == "odom"
            assert details.actual[0].text() == "+7.10" and details.target[0].text() == "+4.60"
            assert [cell.text() for cell in details.odin] == ["+1.20", "-2.30", "+0.40", "-89.1"]
            assert "俯仰 -2.5°" in details.odin_note.text() and "滚转 +1.7°" in details.odin_note.text()
            update.return_value = OdinReading(reason="数据超时")
            window._refresh()
            assert details.odin_note.text() == "数据超时"
            assert all(cell.text() == "—" for cell in details.odin)
            window.operations.engineering_toggle.click()
            update.return_value = None
            window._refresh()
            assert not update.call_args.kwargs["odin"]
            assert not ros.calls
    finally:
        _close_window(window)


def test_manual_tooltips_and_detailed_increment_state() -> None:
    """手动动作提示语义准确，详细状态按当前左右灵敏度即时更新。"""
    snapshot = replace(
        _operational_snapshot(armed=True),
        roll=math.radians(7.6),
        pitch=math.radians(-4.2),
        yaw=math.radians(92.3),
        vx=0.3,
        vy=0.4,
        battery_valid=True,
        battery_voltage=15.76,
        battery_current=3.21,
        battery_percentage=0.74,
        status_rate_hz=9.98,
        status_age_seconds=0.04,
    )
    window, _ros = _window(snapshot)
    try:
        window.resize(1600, 1020)
        window.manual_button.click()
        _application().processEvents()
        panel = window.operations
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()

        expected_tooltips = {
            "up": "增加向上的期望速度",
            "down": "增加向下的期望速度",
            "yaw_left": "增加向左偏航的期望角速度",
            "yaw_right": "增加向右偏航的期望角速度",
            "forward": "增加水平向前的期望速度",
            "back": "增加水平向后的期望速度",
            "left": "增加水平向左的期望速度",
            "right": "增加水平向右的期望速度",
        }
        for name, phrase in expected_tooltips.items():
            button = panel.motion_buttons[name]
            assert button.isEnabled()
            assert phrase in button.toolTip()
            assert button.accessibleDescription() == button.toolTip()
        assert "制动并悬停指令" in panel.hover_button.toolTip()
        assert panel.engineering_toggle.text() == "详细状态"

        panel.engineering_toggle.click()
        _application().processEvents()
        details = panel.engineering_panel
        assert details.live.isVisible()
        assert details.table.geometry().right() < details.diagnostics.x()
        assert not details.options.isVisible()
        details.options_button.click()
        _application().processEvents()
        assert details.options.isVisible()
        assert panel.takeoff_speed_input.isVisible() and panel.land_speed_input.isVisible()
        assert [value.text() for value in details.increments] == [
            "±0.20 m/s", "±11.5 °/s", "±0.20 m/s", "±0.20 m/s",
        ]
        assert details.metrics["俯仰"].text() == "-4.2°"
        assert details.metrics["滚转"].text() == "+7.6°"

        # 宽屏的五个状态块按指定顺序展示。
        status_chips = (
            panel.control_authority_chip,
            panel.autopilot_mode_chip,
            panel.battery_status_chip,
            panel.communication_rate_chip,
            panel.last_manual_command_chip,
        )
        chip_positions = [
            chip.mapTo(panel.manual_card, QPoint(0, 0)).x() for chip in status_chips
        ]
        assert chip_positions == sorted(chip_positions)
        assert panel.autopilot_mode_chip.text() == "飞控模式 · GUIDED"
        assert panel.battery_status_chip.text() == "电池 · 74%"
        assert panel.battery_status_chip.property("tone") == "good"
        assert panel.communication_rate_chip.text() == "通讯频率 · 9.98 Hz"
        assert panel.communication_rate_chip.property("tone") == "good"
        assert "age" not in panel.communication_rate_chip.text()

        # 实测量常驻顶部，指令量保留在手动操纵区。
        assert [
            label.text() for label in panel.telemetry_summary.findChildren(QLabel, "manualSummaryTitle")
        ] == ["位置 X", "位置 Y", "高度 Z", "航向 ψ", "速度", "电池", "状态频率", "飞控模式"]
        summary_titles = [
            label.text()
            for label in panel.manual_summary_panel.findChildren(QLabel)
            if label.objectName() == "manualSummaryTitle"
        ]
        assert summary_titles == [
            "指令水平速度",
            "指令垂直速度",
            "指令转向速度",
        ]
        assert panel.actual_speed_summary_value.text() == "0.50"
        assert details.actual_frame.text() == "odom"
        assert [cell.text() for cell in details.actual] == [
            "+0.00", "+0.00", "+0.00", "+92.3", "+0.30", "+0.40", "+0.00", "—",
        ]
        assert details.metrics["控制频率"].text() == "100.00 Hz"
        for gate in ("本地定位", "推力模式", "姿态发布"):
            assert details.metrics[gate].property("tone") == "good"

        panel.left_sensitivity_combo.setCurrentIndex(0)
        panel.right_sensitivity_combo.setCurrentIndex(2)
        assert [value.text() for value in details.increments] == [
            "±0.10 m/s", "±5.7 °/s", "±0.40 m/s", "±0.40 m/s",
        ]

        # 禁用态优先解释安全门控；重新就绪后恢复动作本身的语义提示。
        window._environment_active = False
        window._connection_mode = "none"
        window._refresh()
        assert panel.motion_buttons["left"].toolTip() == (
            window._availability.flight_reason
        )
        assert panel.hover_button.toolTip() == window._availability.flight_reason
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        assert "增加水平向左的期望速度" in panel.motion_buttons["left"].toolTip()
    finally:
        _close_window(window)


def test_manual_status_chip_thresholds_and_battery_mode_format() -> None:
    """通讯与电池状态块使用可调阈值，仿真/实机不混显单位。"""
    snapshot = replace(
        _operational_snapshot(armed=True),
        battery_valid=True,
        battery_voltage=HARDWARE_BATTERY_GOOD_VOLTAGE,
        battery_percentage=SIMULATION_BATTERY_GOOD_PERCENTAGE,
        status_rate_hz=STATUS_RATE_TARGET_HZ,
    )
    from tests.support.qt import _wait_for

    window, ros = _window(snapshot)
    try:
        window.manual_button.click()
        _application().processEvents()
        panel = window.operations
        window._environment_active = True
        window._connection_mode = "hardware"

        hardware_cases = (
            (HARDWARE_BATTERY_GOOD_VOLTAGE, "good"),
            (HARDWARE_BATTERY_GOOD_VOLTAGE - 0.01, "warning"),
            (HARDWARE_BATTERY_WARNING_VOLTAGE, "warning"),
            (HARDWARE_BATTERY_WARNING_VOLTAGE - 0.01, "bad"),
        )
        for voltage, tone in hardware_cases:
            ros.current_snapshot = replace(snapshot, battery_voltage=voltage)
            window._refresh()
            assert panel.battery_status_chip.text() == f"电池 · {voltage:.2f} V"
            assert panel.battery_status_chip.property("tone") == tone
            assert "%" not in panel.battery_status_chip.text()

        window._connection_mode = "simulation"
        simulation_cases = (
            (SIMULATION_BATTERY_GOOD_PERCENTAGE, "good"),
            (SIMULATION_BATTERY_GOOD_PERCENTAGE - 0.01, "warning"),
            (SIMULATION_BATTERY_WARNING_PERCENTAGE, "warning"),
            (SIMULATION_BATTERY_WARNING_PERCENTAGE - 0.01, "bad"),
        )
        for percentage, tone in simulation_cases:
            ros.current_snapshot = replace(
                snapshot,
                battery_percentage=percentage,
            )
            window._refresh()
            assert panel.battery_status_chip.text() == (
                f"电池 · {percentage * 100.0:.0f}%"
            )
            assert panel.battery_status_chip.property("tone") == tone
            assert " V" not in panel.battery_status_chip.text()

        rate_cases = (
            (STATUS_RATE_TARGET_HZ - STATUS_RATE_TOLERANCE_HZ, "good"),
            (STATUS_RATE_TARGET_HZ + STATUS_RATE_TOLERANCE_HZ, "good"),
            (STATUS_RATE_TARGET_HZ - STATUS_RATE_TOLERANCE_HZ - 0.01, "warning"),
            (STATUS_RATE_TARGET_HZ + STATUS_RATE_TOLERANCE_HZ + 0.01, "warning"),
        )
        for rate, tone in rate_cases:
            ros.current_snapshot = replace(snapshot, status_rate_hz=rate)
            window._refresh()
            assert panel.communication_rate_chip.text() == (f"通讯频率 · {rate:.2f} Hz")
            assert panel.communication_rate_chip.property("tone") == tone
            assert "age" not in panel.communication_rate_chip.text()

        # 常见的 9.xx/10.xx 位数变化不得改变组件或后续状态块的位置。
        ros.current_snapshot = replace(snapshot, status_rate_hz=10.0)
        window._refresh()
        window.resize(1600, 920)
        _wait_for(lambda: window.width() == 1600 and window.height() == 920)
        # 原生桌面还会投递布局请求；稳定后再测数值位数变化是否引发移动。
        QTest.qWait(30)
        stable_widths = []
        following_chip_positions = []
        for rate in (10.00, 9.99, 10.00, 9.98):
            ros.current_snapshot = replace(snapshot, status_rate_hz=rate)
            window._refresh()
            _application().processEvents()
            stable_widths.append(panel.communication_rate_chip.width())
            following_chip_positions.append(
                panel.last_manual_command_chip.mapTo(
                    panel.manual_card, QPoint(0, 0)
                ).x()
            )
        assert len(set(stable_widths)) == 1
        assert len(set(following_chip_positions)) == 1

        # 最小宽度不是固定/最大宽度，异常的更长内容仍能响应式扩展。
        ros.current_snapshot = replace(snapshot, status_rate_hz=100.0)
        window._refresh()
        _application().processEvents()
        assert panel.communication_rate_chip.width() > stable_widths[0]
        assert (
            panel.communication_rate_chip.width()
            >= panel.communication_rate_chip.sizeHint().width()
        )

        # 最小窗口使用较长实机文字时也不裁字。
        window._connection_mode = "hardware"
        ros.current_snapshot = replace(
            snapshot,
            autopilot_mode="STABILIZE",
            battery_voltage=HARDWARE_BATTERY_GOOD_VOLTAGE - 0.05,
        )
        window._refresh()
        panel.last_manual_command_chip.setText("最近指令 · 355.7 s")
        window.resize(1180, 700)
        QTest.qWait(30)
        chips = (
            panel.control_authority_chip,
            panel.autopilot_mode_chip,
            panel.battery_status_chip,
            panel.communication_rate_chip,
            panel.last_manual_command_chip,
        )
        assert panel._manual_status_wrapped is True
        chip_bounds = []
        for chip in chips:
            bounds = chip.rect().translated(chip.mapTo(panel.manual_card, QPoint()))
            assert panel.manual_card.rect().contains(bounds)
            assert not any(bounds.intersects(other) for other in chip_bounds)
            chip_bounds.append(bounds)
            assert chip.width() >= chip.sizeHint().width()
        # 分数缩放下坐标选择和两组方向键同时可用，不用左右滚动切换摇杆。
        window.resize(911, 512)
        QTest.qWait(60)
        assert window.workspace.pages.currentWidget().horizontalScrollBar().maximum() == 0
        for control in (panel.coordinate_mode_combo, *panel.motion_buttons.values()):
            assert control.visibleRegion().contains(control.rect().center())
    finally:
        _close_window(window)


def test_input_focus_blocks_keyboard_flight_shortcut() -> None:
    """数值输入聚焦时 W 等字符不能穿透成飞行命令。"""
    from tests.support.qt import _wait_for

    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        assert window.operations.motion_buttons["up"].isEnabled()

        window.activateWindow()
        window.waypoints.x_input.setFocus()
        _wait_for(window.waypoints.x_input.hasFocus)
        assert "SPACE" not in window.operations.hover_button.text()
        _application().processEvents()
        panel = window.operations
        actions = (panel.takeoff_button, panel.hover_button, panel.land_button)
        bounds = [button.geometry() for button in actions]
        QTest.keyClick(window, Qt.Key.Key_W)
        _application().processEvents()
        assert not ros.calls

        window.waypoints.x_input.clearFocus()
        window.activateWindow()
        window.setFocus()
        _wait_for(window.hasFocus)
        _application().processEvents()
        assert "SPACE" in window.operations.hover_button.text()
        assert [button.geometry() for button in actions] == bounds
        assert panel.hover_button.width() >= panel.hover_button.sizeHint().width()
        QTest.keyClick(window, Qt.Key.Key_W)
        _application().processEvents()
        assert ros.calls == [("motion", (0.0, 0.0, 0.2, 0.0))]

        QTest.mouseClick(window.manual_button, Qt.MouseButton.LeftButton)
        QTest.keyClick(window.manual_button, Qt.Key.Key_W)
        assert len(ros.calls) == 1
        card = window.operations.manual_card
        QTest.mouseClick(card, Qt.MouseButton.LeftButton, pos=QPoint(6, 6))
        _wait_for(card.hasFocus)
        QTest.keyClick(card, Qt.Key.Key_W)
        assert ros.calls == [("motion", (0.0, 0.0, 0.2, 0.0))] * 2
    finally:
        _close_window(window)


def test_virtual_sticks_mix_mouse_and_keyboard_offline() -> None:
    """离线双手操作、同杆优先级和越界释放均不依赖飞行门控。"""
    window, ros = _window(VehicleSnapshot())
    try:
        window.activateWindow()
        window.manual_button.click()
        panel = window.operations
        assert not panel.layout_button.isChecked() and not panel.motion_buttons["up"].isEnabled()
        QTest.mouseClick(panel.layout_button, Qt.MouseButton.LeftButton)
        _application().processEvents()
        sticks = panel.virtual_sticks
        left, right = sticks.left, sticks.right
        assert sticks.hasFocus() and not panel.classic_sticks.isVisible()
        QTest.keyPress(sticks, Qt.Key.Key_W)
        QTest.keyPress(sticks, Qt.Key.Key_D)
        assert left.offset.x() > 0 and left.offset.y() == -left.offset.x()
        assert math.isclose(math.hypot(left.offset.x(), left.offset.y()), 0.6)

        outside = QPoint(right.width() + 20, -10)
        QTest.mousePress(right, Qt.MouseButton.LeftButton)
        QTest.mouseMove(right, outside)
        assert right.offset.x() > 0 and right.offset.y() < 0
        assert math.isclose(math.hypot(right.offset.x(), right.offset.y()), 1.0)
        QTest.keyRelease(sticks, Qt.Key.Key_D)
        assert left.offset == QPointF(0, -0.6)
        QTest.keyRelease(sticks, Qt.Key.Key_W)
        assert left.offset.isNull() and not right.offset.isNull()
        QTest.mouseRelease(right, Qt.MouseButton.LeftButton, pos=outside)
        assert right.offset.isNull()

        # 鼠标接管左杆时不恢复旧按键，右杆仍能同时按键。
        panel.key_strength.setCurrentIndex(0)
        QTest.keyPress(sticks, Qt.Key.Key_A)
        assert left.offset == QPointF(-0.3, 0)
        QTest.mousePress(left, Qt.MouseButton.LeftButton, pos=left.rect().center() + QPoint(15, 0))
        dragged = left.offset
        QTest.keyPress(sticks, Qt.Key.Key_I)
        QTest.keyRelease(sticks, Qt.Key.Key_A)
        assert left.offset == dragged and left.offset.x() > 0 and right.offset == QPointF(0, -0.3)
        QTest.mouseRelease(left, Qt.MouseButton.LeftButton)
        assert left.offset.isNull() and right.offset == QPointF(0, -0.3)
        QTest.keyRelease(sticks, Qt.Key.Key_I)
        assert right.offset.isNull() and not ros.calls
    finally:
        _close_window(window)


def test_virtual_sticks_response_profiles() -> None:
    """按同一段输入比较推杆、回中和 Expo，按实际时间步进，不依赖桌面帧率。"""
    window, ros = _window(VehicleSnapshot())
    try:
        window.activateWindow()
        window.manual_button.click()
        panel = window.operations
        panel.layout_button.click()
        _application().processEvents()
        sticks = panel.virtual_sticks
        left, right = sticks.left, sticks.right
        assert panel.feel_group.checkedButton().text() == "直接"
        with patch("ground_station_core.qt_ui.virtual_sticks.monotonic") as clock:
            for index, steady in ((1, 0.60), (2, 0.3696)):
                QTest.mouseClick(panel.feel_group.button(index), Qt.MouseButton.LeftButton)
                assert sticks.hasFocus()
                clock.return_value = 0.0
                QTest.keyPress(sticks, Qt.Key.Key_W)
                # 鼠标推到右上方的圆周，验证径向曲线不改变方向或满杆行程。
                point = right.rect().center() + QPoint(20, -20)
                QTest.mousePress(right, Qt.MouseButton.LeftButton, pos=point)
                QTest.mouseMove(right, point + QPoint(200, -200))
                clock.return_value = 0.08
                left._advance()
                right._advance()
                pushed = -left.offset.y()
                assert 0 < pushed < steady
                if index == 1:
                    standard = pushed
                else:
                    assert pushed < standard
                clock.return_value = 2.0
                left._advance()
                right._advance()
                assert math.isclose(-left.offset.y(), steady)
                assert math.isclose(right.offset.x(), math.sqrt(0.5))
                assert right.offset.y() == -right.offset.x()
                QTest.keyRelease(sticks, Qt.Key.Key_W)
                QTest.mouseRelease(right, Qt.MouseButton.LeftButton)
                clock.return_value = 2.08
                left._advance()
                right._advance()
                assert 0 < -left.offset.y() < steady - pushed
                assert 0 < right.offset.x() < math.sqrt(0.5)
                clock.return_value = 3.0
                left._advance()
                right._advance()
                assert left.offset.isNull() and right.offset.isNull()
                assert not left._timer.isActive() and not right._timer.isActive()

            QTest.keyPress(sticks, Qt.Key.Key_A)
            clock.return_value = 3.1
            left._advance()
            assert left.offset.x() < 0
            panel.feel_group.button(0).click()
            assert left.offset.isNull() and not left._timer.isActive()
            QTest.keyRelease(sticks, Qt.Key.Key_A)
            QTest.keyPress(sticks, Qt.Key.Key_S)
            assert left.offset == QPointF(0, 0.6)
            QTest.keyRelease(sticks, Qt.Key.Key_S)
            assert left.offset.isNull() and not ros.calls
    finally:
        _close_window(window)


def test_virtual_sticks_reset_and_isolate_classic_flight_commands() -> None:
    """模拟持权时，试杆不提交运动，制动仍可用，切回后经典快捷键可重新启用。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.activateWindow()
        window.manual_button.click()
        panel = window.operations
        panel.layout_button.click()
        _application().processEvents()
        sticks = panel.virtual_sticks
        assert panel.motion_buttons["up"].isEnabled()
        QTest.keyPress(sticks, Qt.Key.Key_W)
        QTest.mousePress(sticks.right, Qt.MouseButton.LeftButton, pos=sticks.right.rect().center() + QPoint(15, 0))
        assert not sticks.left.offset.isNull() and not sticks.right.offset.isNull()
        window.preview.canvas.setFocus()
        assert sticks.left.offset.isNull() and sticks.right.offset.isNull()
        QTest.mouseRelease(sticks.right, Qt.MouseButton.LeftButton)
        sticks.setFocus()
        QApplication.sendEvent(sticks, QKeyEvent(
            QEvent.Type.KeyPress, Qt.Key.Key_W, Qt.KeyboardModifier.NoModifier, "w", True,
        ))
        assert sticks.left.offset.isNull()
        QTest.keyRelease(sticks, Qt.Key.Key_W)
        window.setFocus()
        QTest.keyClick(window, Qt.Key.Key_D)
        assert not ros.calls
        sticks.setFocus()
        QTest.keyPress(sticks, Qt.Key.Key_J)
        QTest.keyClick(sticks, Qt.Key.Key_Space)
        assert ros.calls == [("hover", None)] and sticks.right.offset.isNull()
        QTest.keyRelease(sticks, Qt.Key.Key_J)
        QTest.keyPress(sticks, Qt.Key.Key_S)
        window.manual_button.click()
        assert sticks.left.offset.isNull()
        QTest.keyRelease(sticks, Qt.Key.Key_S)
        window.manual_button.click()
        assert sticks.hasFocus()
        QTest.keyPress(sticks, Qt.Key.Key_L)
        panel.layout_button.click()
        assert sticks.right.offset.isNull() and panel.classic_sticks.isVisible()
        QTest.keyRelease(sticks, Qt.Key.Key_L)
        panel.manual_card.setFocus()
        QTest.keyClick(panel.manual_card, Qt.Key.Key_W)
        assert ros.calls == [("hover", None), ("motion", (0.0, 0.0, VELOCITY_SCALE, 0.0))]
    finally:
        _close_window(window)


def test_live_sticks_require_new_input_and_end_on_reset_or_lease_change() -> None:
    """持权后还需明确启用，混合杆量定时续发，回中不抢占下一会话。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.activateWindow()
        window.manual_button.click()
        panel = window.operations
        panel.layout_button.click()
        _application().processEvents()
        sticks, control = panel.virtual_sticks, panel.stick_control
        assert not control.isEnabled()
        QTest.keyPress(sticks, Qt.Key.Key_W)
        ros.current_snapshot = replace(ros.snapshot(), stick_available=True)
        window._refresh()
        control.click()
        assert control.isChecked() and sticks.hasFocus() and sticks.left.offset.isNull()
        QTest.keyRelease(sticks, Qt.Key.Key_W)
        assert not ros.calls
        QTest.keyPress(sticks, Qt.Key.Key_W)
        assert ros.calls == [("stick", ((0., 0., .6, 0.), True))]
        QTest.mousePress(sticks.right, Qt.MouseButton.LeftButton, pos=sticks.right.rect().center())
        QTest.mouseMove(sticks.right, QPoint(sticks.right.width() + 10, sticks.right.rect().center().y()))
        QTest.qWait(115)
        assert ros.calls[-1] == ("stick", ((0., -1., .6, 0.), False))
        QTest.keyRelease(sticks, Qt.Key.Key_W)
        QTest.qWait(65)
        assert ros.calls[-1] == ("stick", ((0., -1., 0., 0.), False))
        QTest.mouseRelease(sticks.right, Qt.MouseButton.LeftButton)
        centered = ("stick", ((0., 0., 0., 0.), False))
        assert ros.calls[-1] == centered
        QTest.keyPress(sticks, Qt.Key.Key_D)
        window.preview.canvas.setFocus()
        assert ros.calls[-2:] == [("stick", ((0., 0., 0., -.6), True)), centered]
        QTest.keyRelease(sticks, Qt.Key.Key_D)
        sticks.setFocus()
        QTest.keyPress(sticks, Qt.Key.Key_I)
        panel.layout_button.click()
        assert ros.calls[-1] == centered and not control.isChecked()
        panel.layout_button.click()
        control.click()
        QTest.keyPress(sticks, Qt.Key.Key_J)
        assert ros.calls[-1] == ("stick", ((0., .6, 0., 0.), True))
        count = len(ros.calls)
        ros.lease_generation += 1
        QTest.qWait(100)
        assert not control.isChecked() and sticks.right.offset.isNull() and len(ros.calls) == count
    finally:
        _close_window(window)


def test_live_stick_brake_and_rejection_stop_held_input() -> None:
    """在带阻尼的档位制动或被机载拒绝，保持按键也不得恢复运动。"""
    window, ros = _window(replace(_operational_snapshot(armed=True), stick_available=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.activateWindow()
        window.manual_button.click()
        panel = window.operations
        panel.layout_button.click()
        _application().processEvents()
        sticks = panel.virtual_sticks
        panel.feel_group.button(2).click()
        panel.stick_control.click()
        QTest.keyPress(sticks, Qt.Key.Key_W)
        QTest.qWait(110)
        axes, start = ros.calls[0][1]
        assert start and 0 < axes[2] < .6
        QTest.keyClick(sticks, Qt.Key.Key_Space)
        assert ros.calls[-1] == ("hover", None) and sticks.left.offset.isNull()
        count = len(ros.calls)
        QTest.qWait(100)
        assert len(ros.calls) == count
        QTest.keyRelease(sticks, Qt.Key.Key_W)
        QTest.keyPress(sticks, Qt.Key.Key_K)
        QTest.qWait(110)
        assert ros.calls[-1][1][0][0] < 0
        ros.results.append(CommandResult(1, ros._ticket, "stick", False, "摇杆已中断", True))
        window._refresh()
        assert not panel.stick_control.isChecked() and sticks.right.offset.isNull()
        count = len(ros.calls)
        QTest.qWait(100)
        assert len(ros.calls) == count
    finally:
        _close_window(window)


def test_virtual_sticks_layout_restores_and_fits_short_screen() -> None:
    """重开后只恢复布局，窄屏不滚动即可拖动两个圆盘和切回按键。"""
    window, _ = _window(VehicleSnapshot())
    try:
        window.manual_button.click()
        window.operations.layout_button.click()
    finally:
        _close_window(window)
    window, _ = _window(VehicleSnapshot())
    try:
        window.resize(911, 512)
        window.manual_button.click()
        QTest.qWait(30)
        panel = window.operations
        sticks = panel.virtual_sticks
        assert sticks.isVisible() and sticks.left.offset.isNull() and sticks.right.offset.isNull()
        assert window.workspace.pages.currentWidget().horizontalScrollBar().maximum() == 0
        for item in (panel.layout_button, panel.key_strength, *panel.feel_group.buttons(),
                     panel.stick_control, sticks.left, sticks.right):
            assert item.visibleRegion().contains(item.rect().center())
    finally:
        _close_window(window)


def test_preview_space_resets_only_the_view_and_releases_flight_keys() -> None:
    """预览获得焦点后不发送飞行命令，离开画布后空格仍可制动。"""
    window, ros = _window(_operational_snapshot(armed=True))
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        window.activateWindow()
        window.setFocus()
        _application().processEvents()
        assert window.operations.hover_button.isEnabled()
        canvas = window.preview.canvas
        QTest.mouseClick(canvas, Qt.MouseButton.LeftButton)
        assert canvas.hasFocus() and "SPACE" not in window.operations.hover_button.text()
        cam = canvas.camera
        initial = cam.yaw, cam.tilt, cam.scale
        cam.orbit(QPointF(10, 50))
        cam.zoom(2, cam.center)
        cam.pan(QPointF(50, 10))
        QTest.keyClick(canvas, Qt.Key.Key_W)
        QTest.keyClick(canvas, Qt.Key.Key_Space)
        assert (cam.yaw, cam.tilt, cam.scale) == initial and cam.focus == (0, 0, 0)
        assert not ros.calls
        window.setFocus()
        QTest.keyClick(window, Qt.Key.Key_Space)
        assert ros.calls == [("hover", None)]
    finally:
        _close_window(window)


def test_operations_layout_and_us_mode_manual_controls() -> None:
    """接管按钮常驻，手动区使用带反馈和摘要的美国手双摇杆。"""
    window, _ros = _window(_operational_snapshot(armed=True))
    try:
        window.manual_button.click()
        _application().processEvents()
        window.resize(1600, 920)
        _application().processEvents()
        panel = window.operations

        # 连接行下方是常驻动作和遥测，收起详情仍可接管。
        assert panel.environment_card.geometry().bottom() < panel.flight_card.y()
        assert panel.manual_card.title_label.text() == "手动操纵"
        assert panel.takeoff_button.isVisible() and panel.land_button.isVisible()
        assert panel.hover_button.isVisible()
        panel.engineering_toggle.click()
        assert panel.engineering_panel.isVisible() and panel.hover_button.isVisible()
        panel.engineering_toggle.click()
        assert not panel.engineering_panel.isVisible()
        _application().processEvents()
        assert panel.left_stick_group.property("joystickDeck") is True
        assert panel.right_stick_group.property("joystickDeck") is True

        def positions(group):
            layout = group.layout()
            return {
                layout.itemAt(index).widget(): layout.getItemPosition(index)[:2]
                for index in range(layout.count())
            }

        left = positions(panel.left_stick_group)
        assert left[panel.motion_buttons["up"]] == (0, 1)
        assert left[panel.motion_buttons["yaw_left"]] == (1, 0)
        assert left[panel.motion_buttons["yaw_right"]] == (1, 2)
        assert left[panel.motion_buttons["down"]] == (2, 1)

        right = positions(panel.right_stick_group)
        assert right[panel.motion_buttons["forward"]] == (0, 1)
        assert right[panel.motion_buttons["left"]] == (1, 0)
        assert right[panel.motion_buttons["right"]] == (1, 2)
        assert right[panel.motion_buttons["back"]] == (2, 1)
        assert left[panel.left_sensitivity_combo.parentWidget()] == (1, 1)
        assert right[panel.right_sensitivity_combo.parentWidget()] == (1, 1)

        # 新增下拉框复用航点策略的完整菜单，不使用会裁切的原生弹层。
        for combo in (
            panel.coordinate_mode_combo,
            panel.left_sensitivity_combo,
            panel.right_sensitivity_combo,
        ):
            combo.showPopup()
            _application().processEvents()
            popup = combo.popup_menu
            actions = popup.actions()
            assert len(actions) == combo.count()
            assert [action.text() for action in actions] == [
                combo.itemText(index) for index in range(combo.count())
            ]
            assert all(popup.actionGeometry(action).height() > 0 for action in actions)
            assert popup.actionGeometry(actions[-1]).bottom() < popup.height()
            assert (
                popup.frameGeometry().top()
                >= combo.mapToGlobal(QPoint(0, combo.height())).y()
            )
            combo.hidePopup()

        # 仅重排按钮位置，八个按钮对应的速度/偏航增量保持原值。
        emitted: list[tuple[float, float, float, float]] = []
        panel.motion_requested.connect(
            lambda vx, vy, vz, yaw: emitted.append((vx, vy, vz, yaw))
        )
        expected = {
            "up": (0.0, 0.0, VELOCITY_SCALE, 0.0),
            "down": (0.0, 0.0, -VELOCITY_SCALE, 0.0),
            "yaw_left": (0.0, 0.0, 0.0, VELOCITY_SCALE),
            "yaw_right": (0.0, 0.0, 0.0, -VELOCITY_SCALE),
            "forward": (VELOCITY_SCALE, 0.0, 0.0, 0.0),
            "back": (-VELOCITY_SCALE, 0.0, 0.0, 0.0),
            "left": (0.0, VELOCITY_SCALE, 0.0, 0.0),
            "right": (0.0, -VELOCITY_SCALE, 0.0, 0.0),
        }
        for name, command in expected.items():
            panel.motion_buttons[name].setEnabled(True)
            panel.motion_buttons[name].click()
            assert emitted[-1] == command

        def stick_spacing() -> tuple[int, int, int]:
            """返回相对手动卡片的左留白、右留白和两个底盘中缝。"""
            left_origin = panel.left_stick_group.mapTo(panel.manual_card, QPoint(0, 0))
            right_origin = panel.right_stick_group.mapTo(
                panel.manual_card, QPoint(0, 0)
            )
            return (
                left_origin.x(),
                panel.manual_card.width()
                - right_origin.x()
                - panel.right_stick_group.width(),
                right_origin.x() - left_origin.x() - panel.left_stick_group.width(),
            )

        assert panel.hover_button.mapTo(window, QPoint()).y() < panel.manual_card.mapTo(window, QPoint()).y()
        default_spacing = stick_spacing()
        assert min(default_spacing[:2]) > 24
        assert abs(default_spacing[0] - default_spacing[1]) < 12
        assert 20 <= default_spacing[2] <= 32

        # 外侧留白随可用宽度变化，中缝不会被无限拉大。
        window.resize(1180, 700)
        QTest.qWait(30)
        narrow_spacing = stick_spacing()
        window.resize(1800, 1000)
        _application().processEvents()
        wide_spacing = stick_spacing()
        assert min(narrow_spacing[:2]) > 12
        assert wide_spacing[0] > narrow_spacing[0]
        assert wide_spacing[1] > narrow_spacing[1]
        assert abs(narrow_spacing[0] - narrow_spacing[1]) < 12
        assert abs(wide_spacing[0] - wide_spacing[1]) < 12
        assert 20 <= narrow_spacing[2] <= 32
        assert 20 <= wide_spacing[2] <= 32
        assert not panel.hover_button.isEnabled()
        assert "SPACE" not in panel.hover_button.text()

        # 按下时按钮和底盘偏移同步，松开后都回中。
        forward = panel.motion_buttons["forward"]
        indicator = panel._motion_indicators["forward"]
        forward.pressed.emit()
        assert forward.property("manualActive") is True
        assert indicator.offset == (0.0, -1.0)
        forward.released.emit()
        assert forward.property("manualActive") is False
        assert indicator.offset == (0.0, 0.0)

        # 实际位姿常驻，目标位姿、jitter/miss 等工程信息默认折叠。
        assert panel.manual_summary_panel.isVisible()
        assert panel.altitude_summary_value.text() == "+0.00"
        assert panel.control_authority_chip.text() == "控制权 · 已取得"
        assert "尚未发送" in panel.last_manual_command_chip.text()
        assert not panel.engineering_panel.isVisible()
        panel.engineering_toggle.click()
        _application().processEvents()
        assert panel.engineering_panel.isVisible()
        assert panel.engineering_panel.metrics["最大抖动"].text() == "0.00 ms"
        assert panel.engineering_panel.metrics["周期超期"].text() == "0 次"
    finally:
        _close_window(window)


def test_manual_coordinate_modes_and_independent_stick_sensitivity() -> None:
    """机体/ENU 坐标转换和左右摇杆灵敏度对鼠标、键盘统一生效。"""
    snapshot = replace(
        _operational_snapshot(armed=True),
        yaw=math.pi / 2.0,
        z=3.25,
        vx=0.1,
        vy=0.2,
        vz=0.2,
        target_vx=0.3,
        target_vy=0.4,
        target_vz=-0.1,
        target_yaw_rate=math.radians(15.0),
    )
    window, ros = _window(snapshot)
    try:
        window._environment_active = True
        window._connection_mode = "simulation"
        window._refresh()
        panel = window.operations

        assert panel.coordinate_mode() == "enu"
        assert panel.coordinate_mode_combo.currentText() == "本地 ENU"
        assert panel.altitude_summary_value.text() == "+3.25"
        assert panel.actual_speed_summary_value.text() == "0.30"
        assert panel.horizontal_summary_value.text() == "0.50"
        assert panel.vertical_summary_value.text() == "-0.10"
        assert panel.yaw_rate_summary_value.text() == "+15.0"

        # 默认 ENU 不旋转，右摇杆低灵敏度的 I 直接增加本地 +X。
        panel.right_sensitivity_combo.setCurrentIndex(0)
        panel.motion_buttons["forward"].click()
        command = ros.calls[-1][1]
        assert ros.calls[-1][0] == "motion"
        assert abs(command[0] - VELOCITY_SCALE * 0.5) < 1e-9
        assert abs(command[1]) < 1e-9

        # 切换机体坐标后，机头朝 +Y 时 I 转换为 ENU +Y。
        panel.coordinate_mode_combo.setCurrentIndex(0)
        coordinate_event = window.event_log.snapshot()[-1]
        assert coordinate_event.level is LogLevel.INFO
        assert coordinate_event.source == "operator"
        assert "坐标系切换为「机体坐标」" in coordinate_event.message
        assert "按最新机头航向旋转" in coordinate_event.message
        panel.motion_buttons["forward"].click()
        command = ros.calls[-1][1]
        assert abs(command[0]) < 1e-9
        assert abs(command[1] - VELOCITY_SCALE * 0.5) < 1e-9

        # 切回 ENU 后恢复固定轴语义。
        panel.coordinate_mode_combo.setCurrentIndex(1)
        coordinate_event = window.event_log.snapshot()[-1]
        assert "坐标系切换为「本地 ENU」" in coordinate_event.message
        assert "固定 X/Y 轴" in coordinate_event.message

        # 左摇杆高灵敏度独立控制升降/偏航，不受右摇杆倍率影响。
        panel.left_sensitivity_combo.setCurrentIndex(2)
        panel.motion_buttons["up"].click()
        assert ros.calls[-1][1] == (0.0, 0.0, VELOCITY_SCALE * 2.0, 0.0)
        panel.motion_buttons["yaw_left"].click()
        assert ros.calls[-1][1] == (0.0, 0.0, 0.0, VELOCITY_SCALE * 2.0)

        # 键盘快捷键也使用当前 ENU 坐标和右摇杆低灵敏度。
        panel.coordinate_mode_combo.clearFocus()
        window.setFocus()
        QTest.keyClick(window, Qt.Key.Key_I)
        _application().processEvents()
        assert ros.calls[-1][1] == (VELOCITY_SCALE * 0.5, 0.0, 0.0, 0.0)
        assert "尚未发送" not in panel.last_manual_command_chip.text()
    finally:
        _close_window(window)


def test_reboot_fcu_confirmation_and_ground_gates() -> None:
    """Only fresh, unarmed hardware idle permits reboot; cancel/state race sends nothing."""
    snapshot = replace(_operational_snapshot(armed=False), on_ground=True)
    window, ros = _window(snapshot)
    ros.request_reboot_fcu = lambda **options: ros.calls.append(("reboot_fcu", None)) or 99
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        window._refresh()
        assert window.reboot_fcu_button.isEnabled()
        with patch.object(window, "_confirm_action", return_value=False):
            window._reboot_fcu()
        assert not ros.calls
        for changes in (
            {"armed": True},
            {"on_ground": False},
            {"calibration_active": True},
            {"waypoint_count": 3},
            {"reboot_in_progress": True},
            {"connected": False},
            {"controller_active": True},
            {"active_mode": FlightMode.WAYPOINT},
        ):
            ros.current_snapshot = replace(snapshot, **changes)
            window._refresh()
            assert not window.reboot_fcu_button.isEnabled()
        ros.current_snapshot = snapshot
        window._connection_mode = "simulation"
        window._refresh()
        assert not window.reboot_fcu_button.isEnabled()
        window._connection_mode = "hardware"

        window._task.queued("waypoints")
        window._task.discard("waypoints")  # 仅靠运行状态也要保持互锁。
        assert not window._pending_commands
        window._refresh()
        assert not window.reboot_fcu_button.isEnabled()
        assert window._task.interrupt_waypoints(None)
        window._refresh()
        assert window.reboot_fcu_button.isEnabled()

        def change_state(*args, **kwargs):
            ros.current_snapshot = replace(snapshot, armed=True)
            return True

        with patch.object(window, "_confirm_action", side_effect=change_state):
            window._reboot_fcu()
        assert not ros.calls
        ros.current_snapshot = snapshot
        with patch.object(window, "_confirm_action", return_value=True):
            window._reboot_fcu()
        assert ros.calls == [("reboot_fcu", None)]
        assert not window.reboot_fcu_button.isEnabled()
    finally:
        _close_window(window)


def test_preflight_keeps_maintenance_available_during_height_disagreement() -> None:
    """初次高度超差仍可连接；只在机载确认一致且原点维护完成后放行起飞。"""
    from ground_station_core.upstream.mapping import parse_command

    fault = replace(
        _operational_snapshot(armed=False), z=-0.16, external_z=0., origin_height_tolerance_m=.05,
        origin_confirmed=False, height_ready=False, battery_valid=True, battery_voltage=24.,
    )
    window, ros = _window(fault)
    tickets = []
    window._environment.maintain_hardware_connection = lambda origin, status, done: tickets.append(done) or True
    try:
        window.resize(911, 512)
        window._connect_hardware_workflow()
        assert window._environment_active and window._auto_reconnect_required
        assert not window.preflight.isVisible()
        assert "1 项异常" in window.preflight.button.text()
        with patch.object(window.preflight.button, "update") as redraw:
            window._animate_indicators()
            redraw.assert_called_once()
        assert "高度基准不一致" in window.operations.takeoff_button.toolTip()
        window.preflight.button.click()
        _application().processEvents()
        assert window.preflight.isVisible()
        assert "16.0 cm" in window.preflight.details.text()
        assert window.preflight.summary.text().startswith("禁止起飞")
        assert window.restart_onboard_button.isEnabled() and window.reboot_fcu_button.isEnabled()
        assert not window.operations.takeoff_button.isEnabled()
        assert window._takeoff() is None
        window.waypoints.replace_waypoints(((1., 0., .5, 0.),), "自检")
        for number in ("01", "03"):
            window._handle_upstream_command(parse_command(
                {"clientNo": "UAV01001", "commandNo": number}, "UAV01001",
            ))
        window.preflight.recheck.click()
        assert not tickets and not ros.calls and window._upstream_sequence is None
        # 两路数值相等也不能替代机载稳定窗口。
        ros.current_snapshot = replace(fault, z=0.)
        window._refresh()
        assert not window.operations.takeoff_button.isEnabled()
        assert window.preflight.button.tone == "warn"
        ros.current_snapshot = replace(ros.current_snapshot, height_ready=True)
        window.preflight.recheck.click()
        assert len(tickets) == 1 and not window.operations.takeoff_button.isEnabled()
        assert window.connection_label.text() == "已连实机"
        tickets.pop()(False, "原点确认超时")
        assert window._environment_active and window.reboot_fcu_button.isEnabled()
        assert "原点确认超时" in window.preflight.details.text()
        window.preflight.recheck.click()
        ros.current_snapshot = replace(ros.current_snapshot, origin_confirmed=True)
        tickets.pop()(True, "原点已确认")
        assert window.operations.takeoff_button.isEnabled()
        assert window.preflight.button.tone == "good" and not ros.calls
        assert all(row[-1].text() == "通过" for row in window.preflight._rows if row[-1].isVisible())
        ros.current_snapshot = replace(fault, connected=False)
        window._refresh()
        assert window.connection_label.text() == "已连机载"
        assert not window.operations.takeoff_button.isEnabled()
        assert not window.reboot_fcu_button.isEnabled() and not window.restart_onboard_button.isEnabled()
        ros.current_snapshot = replace(fault, onboard_available=False)
        window._refresh()
        assert not window.reboot_fcu_button.isEnabled()
        assert not window.restart_onboard_button.isEnabled()
        assert not any("16.0 cm" in label.text() for label in window.preflight.findChildren(QLabel)
                       if label.isVisible())
        window.preflight.button.click()
        assert not window.preflight.isVisible()
        window.preflight.button.click()
        _application().processEvents()
        QTest.keyClick(window.preflight, Qt.Key.Key_Escape)
        assert not window.preflight.isVisible()
    finally:
        _close_window(window)


def test_maintenance_and_takeoff_recheck_different_conditions() -> None:
    """自检故障不能锁死同模式重启，确认期间变坏也不能发送起飞。"""
    idle = _operational_snapshot(armed=False)
    window, ros = _window(idle)
    try:
        window._environment_active = True
        window._connection_mode = "hardware"
        for changes in (
            dict(message_rates_configured=False), dict(thrust_mode_verified=False),
            dict(home_altitude_received=False), dict(origin_confirmed=False),
            dict(local_position_valid=False), dict(setpoint_conflict=True),
            dict(minimum_takeoff_z=.6), dict(navigation_ready=False),
        ):
            ros.current_snapshot = replace(idle, **changes)
            window._refresh()
            assert not window.operations.takeoff_button.isEnabled()
            assert window.reboot_fcu_button.isEnabled() and window.restart_onboard_button.isEnabled()
        ros.current_snapshot = replace(idle, minimum_takeoff_z=.6)
        window._refresh()
        assert window.operations.takeoff_altitude_input.isEnabled()
        window.operations.takeoff_altitude_input.setValue(.8)
        window._refresh()
        assert window.operations.takeoff_button.isEnabled()

        def confirm(*args, **kwargs):
            ros.current_snapshot = replace(idle, height_ready=False, origin_height_tolerance_m=.05)
            return True

        window._confirm_action = confirm
        assert window._takeoff() is None and not ros.calls
    finally:
        _close_window(window)
