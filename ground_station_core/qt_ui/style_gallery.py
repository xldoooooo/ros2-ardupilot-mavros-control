"""ground_station 离线控件样板。复用生产主题与控件，无连接、控制或设备服务。"""

from __future__ import annotations

import sys
from functools import partial

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..event_log import EventLog
from .log_panel import LogPanel
from .theme import (
    BODY_FONT,
    COLORS,
    CONTROL_HEIGHT,
    CONTROL_RADIUS,
    SMALL_RADIUS,
    TITLE_FONT,
    WINDOW_RADIUS,
    apply_theme,
)
from .widgets import ActivityBanner, Card, DownwardComboBox, NavigationModeSwitch, NoWheelDoubleSpinBox


def _row(card: Card, *widgets: QWidget) -> None:
    row = QHBoxLayout()
    row.setSpacing(8)
    for widget in widgets:
        row.addWidget(widget)
    card.content_layout.addLayout(row)


def create_gallery() -> QWidget:
    """可直接操作输入、切换、焦点、禁用态和日志选择的样板。"""
    window = QWidget()
    window.setObjectName("centralRoot")
    window.setWindowTitle("ground_station · 离线控件样板")
    layout = QVBoxLayout(window)
    layout.setSpacing(8)
    # 三种导航栏并排展示，工作区和语义按钮始终共用中性主题。
    navigation = QHBoxLayout()
    layout.addLayout(navigation)
    for mode, text in (("none", "未连接"), ("simulation", "SITL 仿真"), ("hardware", "实机")):
        strip = QFrame()
        strip.setObjectName("windowControlStrip")
        strip.setProperty("environment", mode)
        row = QHBoxLayout(strip)
        row.setContentsMargins(8, 4, 8, 4)
        row.addWidget(QLabel("地面站"))
        chip = QLabel(text)
        chip.setObjectName("environmentChip")
        chip.setProperty("environment", mode)
        row.addWidget(chip)
        row.addStretch()
        page = QPushButton("飞行控制")
        page.setProperty("environment", mode)
        page.setProperty("compact", True)
        page.setCheckable(True)
        page.setChecked(True)
        row.addWidget(page)
        navigation.addWidget(strip, 1)

    controls = Card("交互控件", "指针悬停、按下或使用 Tab 键查看各状态。所有操作只影响本窗口。")
    controls.title_row.addWidget(QLabel(
        f"正文 {BODY_FONT} px　标题 {TITLE_FONT} px　控件高 {CONTROL_HEIGHT} px　"
        f"圆角　窗口 {WINDOW_RADIUS} px · 控件 {CONTROL_RADIUS} px · 小标签 {SMALL_RADIUS} px"
    ))
    layout.addWidget(controls)
    buttons = []
    for role, text in (("neutral", "普通操作"), ("primary", "主要操作"), ("success", "确认操作"),
                       ("danger", "终止仿真"), ("danger", "断开实机连接"), ("neutral", "不可用")):
        button = QPushButton(text)
        button.setProperty("role", role)
        buttons.append(button)
    buttons[-1].setEnabled(False)
    locked = QCheckBox("锁定输入")
    _row(controls, *buttons, locked)
    field = QLineEdit()
    field.setPlaceholderText("文本输入")
    choice = DownwardComboBox()
    choice.addItems(("直线飞行", "避障飞行", "巡线飞行"))
    number = NoWheelDoubleSpinBox()
    number.setSuffix(" m")
    number.setValue(1.25)
    count = QSpinBox()
    count.setValue(8)
    inputs = (field, choice, number, count, NavigationModeSwitch())
    _row(controls, *inputs)
    for widget in inputs:
        locked.toggled.connect(widget.setDisabled)

    states = Card("全局状态")
    layout.addWidget(states)
    labels = []
    for tone, key, name in (("neutral", "muted", "离线"), ("active", "accent", "执行中"),
                            ("good", "success", "就绪"), ("warn", "warning", "等待"),
                            ("bad", "danger", "故障")):
        label = QLabel(f"{name}　{COLORS[key]}")
        label.setObjectName("readiness")
        label.setProperty("tone", tone)
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        label.setFixedHeight(CONTROL_HEIGHT)
        labels.append(label)
    _row(states, *labels)
    banner = ActivityBanner()
    banner.set_status("航点执行中", "active", detail="正在前往航点 4 / 6")
    _row(states, banner)

    tabs = QTabWidget()
    events = EventLog()
    log = LogPanel(events)
    tabs.addTab(log, "事件日志")
    hint = QLabel("本窗口仅展示控件。点击示例按钮可在事件日志中查看操作记录。")
    hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
    tabs.addTab(hint, "使用说明")
    layout.addWidget(tabs, 1)

    def record(text: str) -> None:
        events.info("ui", f"点击「{text}」")
        log.poll()

    for button in buttons:
        button.clicked.connect(partial(record, button.text()))
    events.info("ui", "离线样板已就绪，点击按钮仅写入此处的示例日志。")
    events.warn("navigation", "警告示例 · 当前坐标系尚未就绪")
    events.error("camera", "错误示例 · 视频地址不可用")
    log.poll()
    window.resize(1060, 580)
    return window


if __name__ == "__main__":
    app = QApplication(sys.argv)
    apply_theme(app)
    gallery = create_gallery()
    gallery.show()
    sys.exit(app.exec())
