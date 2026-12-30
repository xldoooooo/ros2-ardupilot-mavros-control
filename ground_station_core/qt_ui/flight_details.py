"""ground_station 飞行详情。展示原始任务量、飞控目标和独立的安全诊断，不参与控制。"""

from __future__ import annotations

import math
from time import monotonic

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QBoxLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QSizePolicy,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from ..models import VehicleSnapshot
from .odin_readout import ODIN_TOPIC, OdinReading
from .widgets import (
    ElidedLabel,
    StatusBadge,
    repolish,
    set_text_if_changed,
    set_tooltip_if_changed,
)


def _caption(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName("mutedLabel")
    return label


def _value(name: str, *, centered: bool = False) -> QLabel:
    """等宽数字可选中复制，超长值保留完整提示。"""
    label = ElidedLabel("—")
    label.setAccessibleName(name)
    label.setObjectName("metricValue")
    label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    alignment = Qt.AlignmentFlag.AlignCenter if centered else Qt.AlignmentFlag.AlignRight
    label.setAlignment(alignment | Qt.AlignmentFlag.AlignVCenter)
    return label


def _show(label: QLabel, text: str, tone: str = "") -> None:
    if set_text_if_changed(label, text):
        set_tooltip_if_changed(label, f"{label.accessibleName()}  {text}")
    if tone and label.property("tone") != tone:
        label.setProperty("tone", tone)
        repolish(label)


def _number(value: float, fmt: str, suffix: str = "") -> str:
    return format(value, fmt) + suffix if math.isfinite(value) else "—"


class FlightDetails(QFrame):
    """常用诊断并排呈现，单次指令增量、速度预设和连接信息按需展开。"""

    # 预留八列可读数字和三组诊断；窄屏按整组换行，不拆散数值和单位。
    _INLINE_WIDTH = 1200

    def __init__(self, origin: QLabel, takeoff_speed: QWidget, land_speed: QWidget) -> None:
        super().__init__()
        self.setObjectName("manualEngineeringPanel")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(9, 5, 9, 6)
        layout.setSpacing(5)
        header = QHBoxLayout()
        self.session = QHBoxLayout()
        self.session.setSpacing(4)
        header.addLayout(self.session)
        header.addStretch()
        self.options_button = QToolButton()
        self.options_button.setObjectName("detailsOptions")
        self.options_button.setText("操纵与配置")
        self.options_button.setToolTip("单次指令增量、起降速度预设、连接原点和接口信息")
        self.options_button.setCheckable(True)
        self.options_button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        header.addWidget(self.options_button)
        layout.addLayout(header)

        self.live = QFrame()
        self.live.setObjectName("detailsSection")
        self.readings = QBoxLayout(QBoxLayout.Direction.LeftToRight, self.live)
        self.readings.setContentsMargins(0, 5, 0, 0)
        self.readings.setSpacing(6)
        self._build_comparison()
        self._build_diagnostics()
        layout.addWidget(self.live)
        self.live.hide()
        self._build_options(origin, takeoff_speed, land_speed)
        self.options_button.toggled.connect(self._show_options)
        self._show_options(False)
        self.hide()

    def _build_comparison(self) -> None:
        """任务坐标与 FCU 本地目标各自标注参考系，不计算跨坐标系差值。"""
        self.table = QFrame()
        grid = QGridLayout(self.table)
        grid.setContentsMargins(6, 0, 6, 0)
        grid.setHorizontalSpacing(4)
        grid.setVerticalSpacing(1)
        names = ("X (m)", "Y (m)", "Z (m)", "航向 (°)", "Vx (m/s)", "Vy (m/s)", "Vz (m/s)", "偏航率 (rad/s)")
        for column, text in enumerate(("坐标系", *names)):
            label = _caption(text)
            label.setObjectName("detailsHeader")
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(label, 0, column + 1)
            grid.setColumnStretch(column + 1, 13 if column in (0, 8) else 10)
        self.actual_frame = _caption("—")
        self.actual = [_value("实测 " + key, centered=True) for key in names]
        self.target = [_value("目标 " + key, centered=True) for key in names]
        self.actual[-1].setToolTip("机载状态未提供实测偏航角速度")
        stripe = QFrame()
        stripe.setObjectName("measuredRow")
        grid.addWidget(stripe, 1, 0, 1, len(names) + 2)
        self.odin = [_value("Odin 原始 " + key, centered=True) for key in names[:4]]
        self.odin_tip = (f"{ODIN_TOPIC} · odom ← fcu，飞控中心，未经 Tag 修正。\n"
                         "独立采样，接收时间按地面站计。未与飞控对时或转换到任务坐标系。")
        self.odin_note = ElidedLabel()
        self.odin_note.setObjectName("mutedLabel")
        self.odin_note.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.odin_note.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        grid.addWidget(self.odin_note, 2, 6, 1, 4)
        for row, (name, style, frame, cells) in enumerate((
            ("飞控实测", "actualRow", self.actual_frame, self.actual),
            ("Odin 原始", "odinRow", _caption("odom"), self.odin),
            ("飞控目标", "targetRow", _caption("FCU local"), self.target),
        ), 1):
            title = QLabel(name)
            title.setObjectName(style)
            title.setAlignment(Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(title, row, 0)
            frame.setAlignment(Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(frame, row, 1)
            for column, cell in enumerate(cells, 2):
                grid.addWidget(cell, row, column)
            if cells is self.odin:
                title.setToolTip(self.odin_tip)
                self.odin_row = (title, frame, *cells, self.odin_note)
                for field in self.odin_row:
                    field.hide()
        self.table.setToolTip("飞控实测使用当前任务坐标系，目标使用飞控本地坐标系。各行保留各自的原值。")
        self.readings.addWidget(self.table, 60)

    def update_odin(self, reading: OdinReading | None, *, simulation: bool) -> None:
        """单列未经 Tag 修正的原始位姿，仿真没有传感器时不占一行。"""
        if reading is None or (simulation and not reading.pose and not reading.reason):
            if not self.odin_note.isHidden():
                for field in self.odin_row:
                    field.hide()
                for label in self.odin:
                    _show(label, "—")
                self.odin_note.clear()
                self.odin_note.setToolTip("")
            return
        if self.odin_note.isHidden():
            for field in self.odin_row:
                field.show()
        for index, label in enumerate(self.odin):
            text = _number(reading.pose[index], "+.1f" if index == 3 else "+.2f") if reading.pose else "—"
            _show(label, text)
        if reading.pose:
            pitch, roll = reading.pose[4:]
            age = max(0, round((monotonic() - reading.received_at) * 1000))
            note = f"俯仰 {pitch:+.1f}°    滚转 {roll:+.1f}°    {age} ms 前收到"
        else:
            note = reading.reason or "等待 Odin 原始里程计"
        if set_text_if_changed(self.odin_note, note):
            set_tooltip_if_changed(self.odin_note, f"{note}\n{self.odin_tip}")

    def _build_diagnostics(self) -> None:
        self.diagnostics = QWidget()
        groups = QHBoxLayout(self.diagnostics)
        groups.setContentsMargins(0, 0, 0, 0)
        groups.setSpacing(0)
        self.metrics = {}
        for weight, labels in (
            (13, ("俯仰", "滚转", "悬停推力")),
            (16, ("控制频率", "最大抖动", "周期超期")),
            (13, ("本地定位", "推力模式", "姿态发布")),
        ):
            box = QFrame()
            box.setObjectName("detailsGroup")
            grid = QGridLayout(box)
            grid.setContentsMargins(10, 0, 10, 0)
            grid.setHorizontalSpacing(5)
            grid.setVerticalSpacing(2)
            grid.setColumnStretch(1, 1)
            for row, name in enumerate(labels):
                value = _value(name)
                self.metrics[name] = value
                grid.addWidget(_caption(name), row, 0)
                grid.addWidget(value, row, 1)
                grid.setRowMinimumHeight(row, 22)
            groups.addWidget(box, weight)
        self.readings.addWidget(self.diagnostics, 42)

    def _build_options(self, origin: QLabel, takeoff_speed: QWidget, land_speed: QWidget) -> None:
        self.options = QFrame()
        self.options.setObjectName("detailsSection")
        layout = QVBoxLayout(self.options)
        layout.setContentsMargins(5, 5, 5, 0)
        layout.setSpacing(4)
        self.controls = QBoxLayout(QBoxLayout.Direction.LeftToRight)
        layout.addLayout(self.controls)
        increments = QHBoxLayout()
        increments.setSpacing(6)
        heading = QLabel("单次增量")
        heading.setToolTip("按当前灵敏度，每按一次对应按键所请求的速度增量")
        increments.addWidget(heading)
        self.increments = []
        for name in ("升降 W/S", "偏航 A/D", "前后 I/K", "横移 J/L"):
            increments.addSpacing(6)
            increments.addWidget(_caption(name))
            value = _value(name)
            value.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
            increments.addWidget(value)
            self.increments.append(value)
        increments.addStretch()
        self.controls.addLayout(increments, 1)
        presets = QHBoxLayout()
        for name, field in (("起飞速度", takeoff_speed), ("降落速度", land_speed)):
            field.setAccessibleName(name + "预设")
            presets.addWidget(_caption(name))
            presets.addWidget(field)
        presets.addWidget(_caption("仅本地预设，不下传"))
        self.controls.addLayout(presets)
        self.controls.setAlignment(presets, Qt.AlignmentFlag.AlignLeft)
        self.connection = QBoxLayout(QBoxLayout.Direction.LeftToRight)
        self.connection.addWidget(origin)
        self.interface_label = ElidedLabel()
        self.interface_label.setObjectName("mutedLabel")
        for field in (origin, self.interface_label):
            field.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.connection.addWidget(self.interface_label, 1)
        layout.addLayout(self.connection)
        self.layout().addWidget(self.options)

    def _show_options(self, checked: bool) -> None:
        self.options_button.setArrowType(Qt.ArrowType.DownArrow if checked else Qt.ArrowType.RightArrow)
        self.options.setVisible(checked)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        width = event.size().width()
        for layout, minimum in ((self.readings, self._INLINE_WIDTH), (self.controls, 1150), (self.connection, 940)):
            layout.setDirection(QBoxLayout.Direction.LeftToRight if width >= minimum else QBoxLayout.Direction.TopToBottom)
        horizontal = (Qt.AlignmentFlag.AlignRight if self.connection.direction() == QBoxLayout.Direction.LeftToRight
                      else Qt.AlignmentFlag.AlignLeft)
        self.interface_label.setAlignment(horizontal | Qt.AlignmentFlag.AlignVCenter)
        for badge in self.findChildren(StatusBadge):
            badge.title_label.setVisible(width >= 1000)

    def update_snapshot(self, snapshot: VehicleSnapshot, online: bool, task_pose_ready: bool) -> None:
        """只展示有效会话的数据。定位无效时保留飞控目标和门控原因。"""
        if not online:
            if not self.live.isHidden():
                self.live.hide()
                self.actual_frame.setText("—")
                for label in (*self.actual, *self.target, *self.metrics.values()):
                    _show(label, "—", "neutral" if label.property("tone") else "")
            return
        if self.live.isHidden():
            self.live.show()
        set_text_if_changed(self.actual_frame, snapshot.navigation_frame)
        x, y, z, yaw = snapshot.task_pose
        actual = (x, y, z, math.degrees(yaw), *snapshot.task_velocity_values)
        target = (snapshot.target_x, snapshot.target_y, snapshot.target_z, math.degrees(snapshot.target_yaw),
                  snapshot.target_vx, snapshot.target_vy, snapshot.target_vz, snapshot.target_yaw_rate)
        for index, value in enumerate(target):
            fmt = "+.1f" if index == 3 else "+.2f"
            _show(self.target[index], _number(value, fmt))
            if index < len(actual):
                _show(self.actual[index], _number(actual[index], fmt) if task_pose_ready else "—")

        m = self.metrics
        for name, angle in (("俯仰", snapshot.pitch), ("滚转", snapshot.roll)):
            _show(m[name], _number(math.degrees(angle), "+.1f", "°") if snapshot.local_position_valid else "—")
        _show(m["悬停推力"], _number(snapshot.hover_throttle, ".3f"))
        _show(m["控制频率"], _number(snapshot.control_rate_hz, ".2f", " Hz"))
        _show(m["最大抖动"], _number(snapshot.max_jitter_ms, ".2f", " ms"))
        _show(m["周期超期"], f"{snapshot.deadline_miss_count} 次")
        _show(m["本地定位"], "有效" if snapshot.local_position_valid else "无效",
              "good" if snapshot.local_position_valid else "bad")
        _show(m["推力模式"], "已验证" if snapshot.thrust_mode_verified else "未验证",
              "good" if snapshot.thrust_mode_verified else "warn")
        _show(m["姿态发布"], "冲突" if snapshot.setpoint_conflict else "正常",
              "bad" if snapshot.setpoint_conflict else "good")
