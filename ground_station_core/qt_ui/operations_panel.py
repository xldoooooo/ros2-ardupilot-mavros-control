"""环境、起降、手动意图和遥测操作面板。"""

from __future__ import annotations

import math
from pathlib import Path
import time

from PySide6.QtCore import QEvent, QPointF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import (
    QBrush,
    QColor,
    QIcon,
    QPaintEvent,
    QPainter,
    QPen,
)
from PySide6.QtWidgets import (
    QBoxLayout,
    QButtonGroup,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QSpacerItem,
    QStackedWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from ..config import (
    DEFAULT_GPS_ORIGIN,
    HARDWARE_BATTERY_GOOD_VOLTAGE,
    HARDWARE_BATTERY_WARNING_VOLTAGE,
    LAND_SPEED,
    SIMULATION_BATTERY_GOOD_PERCENTAGE,
    SIMULATION_BATTERY_WARNING_PERCENTAGE,
    STATUS_RATE_TARGET_HZ,
    STATUS_RATE_TOLERANCE_HZ,
    TAKEOFF_ALTITUDE,
    TAKEOFF_SPEED,
    VELOCITY_SCALE,
)
from ..models import VehicleSnapshot
from .flight_details import FlightDetails
from .state import UiAvailability
from .theme import COLORS, CONTROL_HEIGHT
from .virtual_sticks import STICK_FEELS, VirtualSticks
from .widgets import (
    Card,
    DownwardComboBox,
    ElidedLabel,
    NoWheelDoubleSpinBox,
    repolish,
    set_text_if_changed,
    set_tooltip_if_changed,
)


# 手动按钮描述的是“期望量增量”，避免把机载接受命令误写成已实现的物理运动。
_MANUAL_MOTION_TOOLTIPS = {
    "up": "向飞行器发送指令，增加向上的期望速度",
    "down": "向飞行器发送指令，增加向下的期望速度",
    "yaw_left": "向飞行器发送指令，增加向左偏航的期望角速度",
    "yaw_right": "向飞行器发送指令，增加向右偏航的期望角速度",
    "forward": "向飞行器发送指令，增加水平向前的期望速度；方向按当前坐标系解释",
    "back": "向飞行器发送指令，增加水平向后的期望速度；方向按当前坐标系解释",
    "left": "向飞行器发送指令，增加水平向左的期望速度；方向按当前坐标系解释",
    "right": "向飞行器发送指令，增加水平向右的期望速度；方向按当前坐标系解释",
}
_HOVER_TOOLTIP = "向机载服务发送制动并悬停指令，清零目标速度并保持当前位置"


class OriginConfigDialog(QDialog):
    """配置完整实机连接使用的 EKF/飞控原点，仅在本地保存。"""

    def __init__(
        self,
        origin: tuple[float, float, float],
        parent: QWidget | None = None,
    ) -> None:
        """用当前缓存原点填充表单。"""
        super().__init__(parent)
        self.setObjectName("originConfigDialog")
        self.setWindowTitle("配置飞控原点")
        self.setModal(True)
        self.setMinimumWidth(360)

        root = QVBoxLayout(self)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(10)
        hint = QLabel(
            "此处仅缓存实机飞控/EKF 原点，连接后满足地面维护条件时写入。"
            "本地 SITL 使用自身 Home，Wi-Fi 通讯检测也不会写入该值。"
        )
        hint.setObjectName("mutedLabel")
        hint.setWordWrap(True)
        root.addWidget(hint)

        form = QFormLayout()
        form.setHorizontalSpacing(10)
        form.setVerticalSpacing(8)
        self.latitude_input = self._spin_box(-90.0, 90.0, 7, " °")
        self.longitude_input = self._spin_box(-180.0, 180.0, 7, " °")
        self.altitude_input = self._spin_box(-1000.0, 10000.0, 1, " m")
        self.latitude_input.setValue(origin[0])
        self.longitude_input.setValue(origin[1])
        self.altitude_input.setValue(origin[2])
        form.addRow("纬度", self.latitude_input)
        form.addRow("经度", self.longitude_input)
        form.addRow("海拔", self.altitude_input)
        root.addLayout(form)

        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Save
            | QDialogButtonBox.StandardButton.Cancel
        )
        buttons.button(QDialogButtonBox.StandardButton.Save).setText("保存")
        buttons.button(QDialogButtonBox.StandardButton.Cancel).setText("取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        root.addWidget(buttons)

    @staticmethod
    def _spin_box(
        minimum: float, maximum: float, decimals: int, suffix: str
    ) -> NoWheelDoubleSpinBox:
        """创建与主面板一致的无滚轮数值框。"""
        control = NoWheelDoubleSpinBox()
        control.setRange(minimum, maximum)
        control.setDecimals(decimals)
        control.setSingleStep(10 ** (-min(decimals, 3)))
        control.setSuffix(suffix)
        control.setProperty("compactValueInput", True)
        control.setKeyboardTracking(False)
        return control

    def origin(self) -> tuple[float, float, float]:
        """返回对话框中当前编辑的原点。"""
        return (
            self.latitude_input.value(),
            self.longitude_input.value(),
            self.altitude_input.value(),
        )


class _JoystickOffsetIndicator(QWidget):
    """在摇杆中央显示当前按键对应的二维偏移。"""

    def __init__(self, parent: QWidget | None = None) -> None:
        """创建固定尺寸的回中圆盘指示器。"""
        super().__init__(parent)
        self._offset = (0.0, 0.0)
        self.setObjectName("joystickOffsetIndicator")
        self.setFixedSize(44, 26)
        self.setAccessibleName("摇杆实时偏移")

    @property
    def offset(self) -> tuple[float, float]:
        """返回当前归一化偏移，供界面回归检查。"""
        return self._offset

    def set_offset(self, x: float, y: float) -> None:
        """更新归一化偏移并立即重绘。"""
        self._offset = (
            max(-1.0, min(1.0, float(x))),
            max(-1.0, min(1.0, float(y))),
        )
        self.update()

    def paintEvent(self, event: QPaintEvent) -> None:  # noqa: N802 - Qt API
        """绘制底盘、回中十字与随按键移动的实心圆点。"""
        del event
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        bounds = self.rect().adjusted(4, 2, -4, -2)
        center = QPointF(bounds.center())
        painter.setPen(QPen(QColor(COLORS["border_strong"]), 1.2))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(bounds)
        painter.setPen(QPen(QColor(COLORS["border"]), 1.0))
        painter.drawLine(
            QPointF(bounds.left() + 5, center.y()),
            QPointF(bounds.right() - 5, center.y()),
        )
        painter.drawLine(
            QPointF(center.x(), bounds.top() + 4),
            QPointF(center.x(), bounds.bottom() - 4),
        )
        dot = QPointF(
            center.x() + self._offset[0] * 11.0,
            center.y() + self._offset[1] * min(5.0, (bounds.height() - 8) / 2),
        )
        painter.setPen(QPen(QColor(COLORS["accent"]), 1.0))
        painter.setBrush(QBrush(QColor(COLORS["accent"])))
        painter.drawEllipse(dot, 4.5, 4.5)


class OperationsPanel(QWidget):
    """组织常驻飞行条和可独立布局的手动操纵区，统一发出 UI 意图。"""

    # 齿轮与 Wi-Fi 均使用紧凑正方形，给最小窗口下的两个文字按钮保留宽度。
    _AUXILIARY_BUTTON_SIZE = CONTROL_HEIGHT
    # 窄窗口改用两行状态布局，避免五个状态块文字被裁切。
    _STATUS_WRAP_WIDTH = 690
    # 跨行时给连接控件和动态条保留约 820 个逻辑像素。
    _TALL_ACTIONS_WIDTH = 1210

    simulation_requested = Signal()
    hardware_requested = Signal()
    communication_test_requested = Signal()
    stop_simulation_requested = Signal()
    disconnect_hardware_requested = Signal()
    takeoff_requested = Signal()
    land_requested = Signal()
    hover_requested = Signal()
    motion_requested = Signal(float, float, float, float)
    coordinate_mode_changed = Signal(str, str)
    origin_changed = Signal(object)

    def __init__(self, parent: QWidget | None = None) -> None:
        """飞行动作与遥测常驻，手动卡片由主窗放入工作区。"""
        super().__init__(parent)
        self._origin = tuple(DEFAULT_GPS_ORIGIN)
        self._latest_yaw = 0.0
        self._last_manual_command_at: float | None = None
        root = QGridLayout(self)
        root.setColumnStretch(0, 1)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(4)
        self.environment_card = self._build_environment_card()
        self.manual_panel = QWidget(self)
        self.manual_panel.setObjectName("manualOperationsPanel")
        manual_layout = QVBoxLayout(self.manual_panel)
        manual_layout.setContentsMargins(0, 0, 0, 0)
        self.manual_card = self._build_manual_card()
        manual_layout.addWidget(self.manual_card)
        self._arrange_manual_status(wrapped=False)
        self.flight_card = self._build_flight_card()
        self.engineering_panel = FlightDetails(
            self.origin_summary, self.takeoff_speed_input, self.land_speed_input,
        )
        self.left_sensitivity_combo.currentIndexChanged.connect(self._refresh_manual_increment_details)
        self.right_sensitivity_combo.currentIndexChanged.connect(self._refresh_manual_increment_details)
        self._refresh_manual_increment_details()
        self.telemetry_summary.installEventFilter(self)
        self.manual_card.installEventFilter(self)
        root.addWidget(self.environment_card, 0, 0, 1, 2)
        root.addWidget(self.flight_card, 1, 0)
        root.addWidget(self.action_card, 1, 1)
        self._tall_actions = False
        self._compact_header = None

    def resizeEvent(self, event) -> None:
        """窄屏将动态消息换行，保留连接、位姿和接管的稳定点击位置。"""
        super().resizeEvent(event)
        width = event.size().width()
        self._arrange_flight_actions(width)
        compact = width < 1100
        self.actual_speed_summary_value.parentWidget().setVisible(width >= 835)
        if self._compact_header != compact:
            self._compact_header = compact
            direction = QBoxLayout.Direction.TopToBottom if compact else QBoxLayout.Direction.LeftToRight
            self.environment_layout.setDirection(direction)
            # 连接区换成两行时收紧留白，短屏展开日志仍能看到三行完整航点。
            margin = 3 if compact else 5
            self.environment_layout.setContentsMargins(8, margin, 8, margin)
            self.environment_layout.setSpacing(6 if compact else 7)
            self.rate_summary_value.parentWidget().setVisible(not compact)
            self.mode_summary_value.parentWidget().setVisible(not compact)
            self.compact_mode.setVisible(compact)
            self.altitude_label.setVisible(not compact)
            self.takeoff_altitude_input.setFixedWidth(76 if compact else 94)

    def _arrange_flight_actions(self, width: int) -> None:
        """宽屏右侧跨两行，窄屏让动态条独占上行。只随窗口尺寸改变点击位置。"""
        tall = width >= self._TALL_ACTIONS_WIDTH
        if tall != self._tall_actions:
            self._tall_actions = tall
            grid = self.layout()
            if tall:
                grid.addWidget(self.environment_card, 0, 0)
                grid.addWidget(self.action_card, 0, 1, 2, 1)
                # 详情入口紧跟遥测，为多项保护原因保留一行宽度。
                self.flight_card.title_row.insertWidget(1, self.engineering_toggle)
            else:
                grid.addWidget(self.environment_card, 0, 0, 1, 2)
                grid.addWidget(self.action_card, 1, 1)
                self.activity_row.addWidget(self.engineering_toggle)
            for button in self.flight_actions:
                button.setProperty("tallAction", tall)
                repolish(button)
        # 预留 SPACE 提示宽度，避免焦点变化导致按钮移动。
        action_width = min(112, width // 16) if tall else 72
        for button in self.flight_actions:
            extra = 48 if button is self.hover_button and self.window().width() >= 1000 else 0
            button.setFixedWidth(action_width + extra)

    def eventFilter(self, watched, event):  # noqa: N802
        """手动面板与常驻飞行条的宽度独立变化。"""
        if watched is self.manual_card and event.type() == QEvent.Type.Resize:
            self._arrange_manual_status(event.size().width() < self._STATUS_WRAP_WIDTH)
        if watched is self.telemetry_summary and event.type() == QEvent.Type.Resize:
            width = event.size().width()
            # 最长带符号坐标占 8 个等宽字符。单位放标题行，窄屏仍保留两位小数。
            mode = self.mode_summary_value.parentWidget()
            mode_width = 0 if mode.isHidden() else mode.minimumWidth()
            available = width - mode_width
            density = "narrow" if available < 555 else "compact" if available < 730 else "normal"
            if watched.property("density") != density:
                watched.setProperty("density", density)
                for label in watched.findChildren(QLabel, "manualSummaryValue"):
                    repolish(label)
        return super().eventFilter(watched, event)

    def _arrange_manual_status(self, wrapped: bool) -> None:
        """先让两个底盘并排可用，次要状态在下方按三列或五列排布。"""
        if self._manual_status_wrapped is wrapped:
            return
        self._manual_status_wrapped = wrapped
        self._arrange_trial_header()
        layout = self.manual_status_chip_group.layout()
        columns = 3 if wrapped else 5
        for index, chip in enumerate(self._manual_chips):
            layout.addWidget(chip, index // columns, index % columns, Qt.AlignmentFlag.AlignLeft)
        # 矮屏缩小留白和回中指示器，八个动作按钮的高度、含义和布置不变。
        self.manual_card.layout().setContentsMargins(6, 2 if wrapped else 9, 6, 6)
        self.manual_card.layout().setSpacing(2 if wrapped else 8)
        for group in (self.left_stick_group, self.right_stick_group):
            grid = group.layout()
            margins = (3, 2, 3, 2) if wrapped else (12, 11, 12, 11)
            grid.setContentsMargins(*margins)
            grid.setSpacing(2 if wrapped else 7)
        for indicator in set(self._motion_indicators.values()):
            indicator.setFixedHeight(16 if wrapped else 26)

    def _build_environment_card(self) -> QFrame:
        """让启动与停止共用同一按钮位置，仍由原有独立信号和门控驱动。"""
        card = QFrame()
        card.setObjectName("card")
        self.environment_layout = QBoxLayout(QBoxLayout.Direction.LeftToRight, card)
        self.session_row = QHBoxLayout()
        self.session_row.setSpacing(5)
        self.environment_layout.addLayout(self.session_row)
        self.activity_row = QHBoxLayout()
        self.activity_row.setSpacing(6)
        self.environment_layout.addLayout(self.activity_row, 1)
        self.simulation_button = self._button(
            "启动仿真", "primary", "simulationButton"
        )
        self.hardware_button = self._button(
            "连接实机", "primary", "hardwareButton"
        )
        # 正方形齿轮与通讯图标保持同一紧凑尺寸。
        self.origin_settings_button = self._button(
            "⚙", "neutral", "originSettingsButton"
        )
        self.origin_settings_button.setSizePolicy(
            QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed
        )
        self.origin_settings_button.setToolTip(
            "配置实机飞控/EKF 原点，连接后满足地面维护条件时自动确认"
        )
        # 独立 Wi-Fi 按钮只触发纯订阅检测，位置固定在原点齿轮右侧。
        self.communication_test_button = self._button(
            "", "neutral", "communicationTestButton"
        )
        asset_directory = Path(__file__).resolve().parent / "assets"
        self._wifi_icon = QIcon(str(asset_directory / "wifi.svg"))
        self._communication_stop_icon = QIcon(
            str(asset_directory / "stop-square.svg")
        )
        self.communication_test_button.setIcon(self._wifi_icon)
        self.communication_test_button.setIconSize(QSize(20, 20))
        self.communication_test_button.setSizePolicy(
            QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed
        )
        self.communication_test_button.setAccessibleName("检测实机通讯链路")
        self.communication_test_button.setAccessibleDescription(
            "只接收状态与日志，不申请控制租约或发送命令"
        )
        self.simulation_button.clicked.connect(self.simulation_requested)
        self.hardware_button.clicked.connect(self.hardware_requested)
        self.origin_settings_button.clicked.connect(self._open_origin_settings)
        self.communication_test_button.clicked.connect(
            self.communication_test_requested
        )
        self._size_auxiliary_buttons()
        self.origin_summary = QLabel()
        self.origin_summary.setObjectName("mutedLabel")
        self.origin_summary.setToolTip("本机保存的实机连接原点，SITL 使用仿真原点。")
        self._refresh_origin_summary()

        self.stop_simulation_button = self._button(
            "终止仿真", "danger", "stopSimulationButton"
        )
        self.disconnect_hardware_button = self._button(
            "断开实机连接", "danger", "disconnectHardwareButton"
        )
        self.stop_simulation_button.clicked.connect(self.stop_simulation_requested)
        self.disconnect_hardware_button.clicked.connect(
            self.disconnect_hardware_requested
        )
        self.simulation_slot = QStackedWidget()
        self.hardware_slot = QStackedWidget()
        for slot, start, stop in (
            (self.simulation_slot, self.simulation_button, self.stop_simulation_button),
            (self.hardware_slot, self.hardware_button, self.disconnect_hardware_button),
        ):
            slot.setFixedSize(98, CONTROL_HEIGHT)
            for button in (start, stop):
                button.setProperty("compact", True)
                slot.addWidget(button)
            self.session_row.addWidget(slot)
        self.session_row.addWidget(self.origin_settings_button)
        self.session_row.addWidget(self.communication_test_button)
        return card

    def _build_flight_card(self) -> Card:
        """创建起飞（含高度设定）与降落的高风险动作区。"""
        card = Card("飞行动作")
        card.layout().setContentsMargins(8, 3, 8, 3)
        card.layout().setSpacing(0)
        row = card.title_row
        row.setSpacing(6)
        row.setStretch(row.count() - 1, 0)
        card.title_label.hide()
        row.insertWidget(0, self.telemetry_summary, 1)
        self.takeoff_button = self._button("起飞", "success", "takeoffButton")
        self.takeoff_button.clicked.connect(self.takeoff_requested)
        altitude_label = self.altitude_label = QLabel("Z")
        altitude_label.setObjectName("mutedLabel")
        # Task coordinates may be negative or far from zero; onboard validates the actual climb.
        self.takeoff_altitude_input = self._spin_box(-1000.0, 1000.0, 1, "m")
        self.takeoff_altitude_input.setObjectName("takeoffAltitudeInput")
        self.takeoff_altitude_input.setAccessibleName("起飞目标 Z，单位米")
        self.takeoff_altitude_input.setValue(TAKEOFF_ALTITUDE)
        self.takeoff_altitude_input.setSingleStep(0.1)
        self.takeoff_altitude_input.setToolTip("起飞目标 Z（当前 map/odom 坐标系，单位：m）")
        self.takeoff_altitude_input.setMinimumWidth(68)
        self.takeoff_altitude_input.setFixedWidth(94)
        self.takeoff_speed_input = self._spin_box(0.1, 10.0, 1, "m/s")
        self.takeoff_speed_input.setObjectName("takeoffSpeedInput")
        self.takeoff_speed_input.setValue(TAKEOFF_SPEED)
        self.takeoff_speed_input.setSingleStep(0.1)
        self.takeoff_speed_input.setToolTip(
            "起飞速度预设，单位：m/s（本次仅完善界面，暂不下传飞控）"
        )
        self.takeoff_speed_input.setMinimumWidth(80)
        self.takeoff_speed_input.setMaximumWidth(84)
        self.land_button = self._button("降落", "danger", "landButton")
        self.land_button.clicked.connect(self.land_requested)
        self.land_speed_input = self._spin_box(0.3, 2.0, 1, "m/s")
        self.land_speed_input.setObjectName("landSpeedInput")
        self.land_speed_input.setValue(LAND_SPEED)
        self.land_speed_input.setSingleStep(0.1)
        self.land_speed_input.setToolTip(
            "降落速度预设，单位：m/s（本次仅完善界面，暂不下传飞控）"
        )
        self.land_speed_input.setMinimumWidth(80)
        self.land_speed_input.setMaximumWidth(84)
        row.addWidget(altitude_label)
        row.addWidget(self.takeoff_altitude_input)
        self.action_card = QFrame()
        self.action_card.setObjectName("card")
        actions = QHBoxLayout(self.action_card)
        actions.setContentsMargins(5, 3, 5, 3)
        actions.setSpacing(6)
        self.manual_button = QPushButton("手动")
        self.manual_button.setCheckable(True)
        self.manual_button.setProperty("viewTab", True)
        self.flight_actions = (self.takeoff_button, self.hover_button, self.manual_button, self.land_button)
        for button in self.flight_actions:
            button.setProperty("flightAction", True)
            button.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
            actions.addWidget(button)
        return card

    def _build_manual_card(self) -> Card:
        """创建带双摇杆反馈、状态摘要和折叠工程信息的手动区。"""
        card = Card(
            "手动操纵",
            "经典按键按次增加期望速度，可选机体坐标或本地 ENU。\n"
            "虚拟摇杆默认仅试杆。持权且飞行条件允许时，点击「启用操纵」后推杆接管。\n"
            "WASD、IJKL 或拖动圆盘。右杆跟随机头方向，两杆均松开时请求悬停。",
        )
        card.content_layout.setSpacing(7)
        card.layout().setStretch(1, 1)
        card.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.keyboard_hint = ElidedLabel("点击卡片空白处使用快捷键")
        self.keyboard_hint.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.keyboard_hint.setObjectName("mutedLabel")
        card.title_row.addWidget(self.keyboard_hint, 8)
        self.motion_buttons: dict[str, QPushButton] = {}
        self._motion_vectors: dict[
            str, tuple[float, float, float, float]
        ] = {}
        self._motion_indicators: dict[str, _JoystickOffsetIndicator] = {}
        self._motion_offsets: dict[str, tuple[float, float]] = {}
        self._active_indicator_action: dict[
            _JoystickOffsetIndicator, str
        ] = {}

        # 方向键与坐标系同时可见，避免为了确认参考系离开操纵位置。
        self.coordinate_status_group = QWidget()
        self.coordinate_status_group.setSizePolicy(
            QSizePolicy.Policy.Fixed,
            QSizePolicy.Policy.Fixed,
        )
        coordinate_layout = QHBoxLayout(self.coordinate_status_group)
        coordinate_layout.setContentsMargins(0, 0, 0, 0)
        coordinate_layout.setSpacing(5)
        coordinate_label = QLabel("坐标系")
        coordinate_label.setObjectName("mutedLabel")
        self.coordinate_mode_combo = DownwardComboBox()
        self.coordinate_mode_combo.setObjectName("manualCoordinateMode")
        self.coordinate_mode_combo.addItem("机体坐标", "body")
        self.coordinate_mode_combo.addItem("本地 ENU", "enu")
        # 本地 ENU 是默认输入语义；初始设值不产生一条伪造的操作日志。
        self.coordinate_mode_combo.setCurrentIndex(1)
        self.coordinate_mode_combo.setToolTip(
            "机体坐标：I/J 始终沿机头前方/左侧；本地 ENU：按固定 X/Y 轴输入"
        )
        self.coordinate_mode_combo.setProperty(
            "baseToolTip", self.coordinate_mode_combo.toolTip()
        )
        self.coordinate_mode_combo.setAccessibleName("手动操纵坐标系")
        self.coordinate_mode_combo.currentIndexChanged.connect(
            self._emit_coordinate_mode_changed
        )
        coordinate_layout.addWidget(coordinate_label)
        coordinate_layout.addWidget(self.coordinate_mode_combo)
        card.title_row.insertWidget(2, self.coordinate_status_group)
        self.layout_button = QPushButton("虚拟摇杆")
        self.layout_button.setObjectName("manualLayoutSwitch")
        self.layout_button.setCheckable(True)
        self.layout_button.setProperty("compact", True)
        self.layout_button.setToolTip("在经典按键和虚拟摇杆之间切换")
        card.title_row.insertWidget(2, self.layout_button)
        self.key_strength = DownwardComboBox()
        self.key_strength.setAccessibleName("虚拟摇杆键盘杆量")
        self.key_strength.setToolTip("键盘推杆幅度，鼠标拖动仍可使用全部行程")
        for percent in (30, 60, 100):
            self.key_strength.addItem(f"键盘 {percent}%", percent / 100)
        self.key_strength.setCurrentIndex(1)
        self.key_strength.hide()
        card.title_row.insertWidget(3, self.key_strength)
        self.feel_switch = QWidget()
        self.feel_switch.setAccessibleName("摇杆手感")
        self.feel_group = QButtonGroup(self.feel_switch)
        choices = QHBoxLayout(self.feel_switch)
        choices.setContentsMargins(0, 0, 0, 0)
        choices.setSpacing(2)
        self.feel_label = QLabel("手感")
        self.feel_label.setObjectName("mutedLabel")
        self.feel_label.setContentsMargins(6, 0, 4, 0)
        choices.addWidget(self.feel_label)
        self.feel_switch.setStyleSheet(
            "QPushButton { padding: 0 7px; }"
            f"QPushButton:checked {{ background: {COLORS['success']}; color: white;"
            f" border-color: {COLORS['success']}; }}"
        )
        for index, feel in enumerate(STICK_FEELS):
            button = QPushButton(feel.name)
            button.setCheckable(True)
            button.setToolTip(feel.hint)
            self.feel_group.addButton(button, index)
            choices.addWidget(button)
        self.feel_group.button(0).setChecked(True)
        self.feel_switch.hide()
        card.title_row.insertWidget(4, self.feel_switch)
        self.stick_control = QPushButton("仅试杆")
        self.stick_control.setCheckable(True)
        self.stick_control.setEnabled(False)
        self.stick_control.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.stick_control.setProperty("compact", True)
        self.stick_control.setStyleSheet(
            f"QPushButton:checked {{ background: {COLORS['success']}; color: white; }}"
        )
        self.stick_control.hide()
        card.title_row.addWidget(self.stick_control)

        self.manual_status_chip_group = QWidget()
        # 让卡片先收到窄屏尺寸，避免长模式名撑起最小宽度而永远无法换行。
        self.manual_status_chip_group.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
        chip_layout = QGridLayout(self.manual_status_chip_group)
        chip_layout.setColumnStretch(5, 1)
        chip_layout.setContentsMargins(0, 0, 0, 0)
        chip_layout.setSpacing(4)
        self.control_authority_chip = QLabel("控制权 · 未取得")
        self.control_authority_chip.setObjectName("manualStatusChip")
        self.control_authority_chip.setProperty("tone", "bad")
        self.autopilot_mode_chip = QLabel("飞控模式 · --")
        self.autopilot_mode_chip.setObjectName("manualStatusChip")
        self.autopilot_mode_chip.setProperty("tone", "neutral")
        self.battery_status_chip = QLabel("电池 · --")
        self.battery_status_chip.setObjectName("manualStatusChip")
        self.battery_status_chip.setProperty("tone", "warning")
        self.battery_status_chip.setToolTip(
            f"实机显示电压：≥ {HARDWARE_BATTERY_GOOD_VOLTAGE:.1f} V 正常，"
            f"≥ {HARDWARE_BATTERY_WARNING_VOLTAGE:.1f} V 告警，更低为危险；"
            f"仿真显示百分比：≥ {SIMULATION_BATTERY_GOOD_PERCENTAGE * 100:.0f}% "
            f"正常，≥ {SIMULATION_BATTERY_WARNING_PERCENTAGE * 100:.0f}% 告警"
        )
        # 按正常范围所需整数位数预留宽度，避免 9.99/10.00 Hz 往返时推挤相邻状态块。
        # 这里只设置最小宽度；更长文本仍可扩展，窄窗口的两行响应布局也保持不变。
        normal_rate_ceiling = STATUS_RATE_TARGET_HZ + STATUS_RATE_TOLERANCE_HZ
        normal_integer_digits = max(
            1, len(str(int(math.ceil(normal_rate_ceiling))))
        )
        nominal_rate_text = (
            f"通讯频率 · {'8' * normal_integer_digits}.88 Hz"
        )
        self.communication_rate_chip = QLabel(nominal_rate_text)
        self.communication_rate_chip.setObjectName("manualStatusChip")
        self.communication_rate_chip.setProperty("tone", "warning")
        self.communication_rate_chip.setToolTip(
            f"按 ControlStatus 实际到达时间计算最近 5 秒频率；"
            f"{STATUS_RATE_TARGET_HZ:.0f} ± {STATUS_RATE_TOLERANCE_HZ:.0f} Hz 显示为正常"
        )
        self.communication_rate_chip.ensurePolished()
        self.communication_rate_chip.setMinimumWidth(
            self.communication_rate_chip.sizeHint().width()
        )
        self.communication_rate_chip.setText("通讯频率 · -- Hz")
        self.last_manual_command_chip = QLabel("最近指令 · 尚未发送")
        self.last_manual_command_chip.setObjectName("manualStatusChip")
        self.last_manual_command_chip.setProperty("tone", "neutral")
        self._manual_chips = (
            self.control_authority_chip,
            self.autopilot_mode_chip,
            self.battery_status_chip,
            self.communication_rate_chip,
            self.last_manual_command_chip,
        )
        self._manual_status_wrapped: bool | None = None

        # 左摇杆：W/S 控制升降，A/D 控制偏航。
        left_definitions = (
            ("up", "上升  W", 0, 1, (0.0, 0.0, VELOCITY_SCALE, 0.0)),
            (
                "yaw_left",
                "左转  A",
                1,
                0,
                (0.0, 0.0, 0.0, VELOCITY_SCALE),
            ),
            (
                "yaw_right",
                "右转  D",
                1,
                2,
                (0.0, 0.0, 0.0, -VELOCITY_SCALE),
            ),
            ("down", "下降  S", 2, 1, (0.0, 0.0, -VELOCITY_SCALE, 0.0)),
        )
        self.left_sensitivity_combo = self._sensitivity_combo("左摇杆灵敏度")
        self.left_stick_group = self._build_motion_group(
            "left", left_definitions, self.left_sensitivity_combo
        )

        # 右摇杆：I/K 控制前后，J/L 控制左右平移。
        right_definitions = (
            ("forward", "前进  I", 0, 1, (VELOCITY_SCALE, 0.0, 0.0, 0.0)),
            ("left", "左移  J", 1, 0, (0.0, VELOCITY_SCALE, 0.0, 0.0)),
            (
                "right",
                "右移  L",
                1,
                2,
                (0.0, -VELOCITY_SCALE, 0.0, 0.0),
            ),
            ("back", "后退  K", 2, 1, (-VELOCITY_SCALE, 0.0, 0.0, 0.0)),
        )
        self.right_sensitivity_combo = self._sensitivity_combo("右摇杆灵敏度")
        self.right_stick_group = self._build_motion_group(
            "right", right_definitions, self.right_sensitivity_combo
        )

        # 外侧弹性留白与底盘按 1:4 分配剩余宽度，中缝保持紧凑；窄屏不贴边，
        # 宽屏优先放大底盘，达到最大宽度后再自然增加两侧留白。
        self.classic_sticks = QWidget()
        stick_row = QHBoxLayout(self.classic_sticks)
        stick_row.setContentsMargins(0, 0, 0, 0)
        stick_row.setSpacing(0)
        stick_row.addStretch(1)
        stick_row.addWidget(
            self.left_stick_group,
            4,
            Qt.AlignmentFlag.AlignVCenter,
        )
        stick_row.addItem(QSpacerItem(24, 0, QSizePolicy.Policy.Maximum))
        stick_row.addWidget(
            self.right_stick_group,
            4,
            Qt.AlignmentFlag.AlignVCenter,
        )
        stick_row.addStretch(1)
        card.content_layout.addWidget(self.classic_sticks, 1)
        self.virtual_sticks = VirtualSticks()
        self.virtual_sticks.hide()
        self.virtual_sticks.deactivated.connect(lambda: self.stick_control.setChecked(False))
        card.content_layout.addWidget(self.virtual_sticks, 1)
        self.key_strength.currentIndexChanged.connect(self._set_key_strength)
        self.key_strength.activated.connect(lambda: self.virtual_sticks.setFocus())
        self.feel_group.idClicked.connect(self.virtual_sticks.set_feel)
        self.layout_button.toggled.connect(self._switch_manual_layout)
        card.content_layout.addWidget(self.manual_status_chip_group)

        self.hover_button = self._button(
            "制动", "success", "hoverButton"
        )
        self.hover_button.setToolTip(_HOVER_TOOLTIP)
        self.hover_button.setProperty("baseToolTip", _HOVER_TOOLTIP)
        self.hover_button.setAccessibleDescription(_HOVER_TOOLTIP)
        self.hover_button.clicked.connect(self.virtual_sticks.reset)
        self.hover_button.clicked.connect(self.hover_requested)
        self.hover_button.setProperty("role", "primary")
        # 实际量常驻飞行条，手动区仅显示三个指令量。
        self.telemetry_summary = QWidget()
        actual = QHBoxLayout(self.telemetry_summary)
        actual.setContentsMargins(0, 0, 0, 0)
        actual.setSpacing(0)
        self.manual_summary_panel = QWidget()
        self.manual_summary_panel.setObjectName("manualSummaryPanel")
        summary = QHBoxLayout(self.manual_summary_panel)
        summary.setContentsMargins(0, 0, 0, 0)
        summary.setSpacing(7)
        summary_definitions = (
            ("位置 X", "m", "x_summary_value"),
            ("位置 Y", "m", "y_summary_value"),
            ("高度 Z", "m", "altitude_summary_value"),
            ("航向 ψ", "°", "heading_summary_value"),
            ("速度", "m/s", "actual_speed_summary_value"),
            ("电池", "V", "battery_summary_value"),
            ("状态频率", "Hz", "rate_summary_value"),
            ("指令水平速度", "m/s", "horizontal_summary_value"),
            ("指令垂直速度", "m/s", "vertical_summary_value"),
            ("指令转向速度", "°/s", "yaw_rate_summary_value"),
        )
        for title, unit, attribute in summary_definitions:
            metric, value = self._summary_metric(title, unit)
            setattr(self, attribute, value)
            (summary if title.startswith("指令") else actual).addWidget(metric, 1)
        # 为带符号的长坐标、航向及频率标题留出最小空间，不挤占起降操作。
        for coordinate in (self.x_summary_value, self.y_summary_value, self.altitude_summary_value):
            coordinate.parentWidget().setMinimumWidth(70)
        self.heading_summary_value.parentWidget().setMinimumWidth(55)
        self.rate_summary_value.parentWidget().setMinimumWidth(76)
        mode, self.mode_summary_value = self._summary_metric("飞控模式", "", mode=True)
        mode.setMinimumWidth(100)
        actual.addWidget(mode, 1)
        self.compact_mode = QLabel()
        self.compact_mode.setObjectName("flightFact")
        self.compact_mode.setTextFormat(Qt.TextFormat.PlainText)
        self.battery_unit = self.battery_summary_value.parentWidget().findChild(QLabel, "manualSummaryUnit")
        self.battery_summary_value.setToolTip(self.battery_status_chip.toolTip())
        self.rate_summary_value.setToolTip(self.communication_rate_chip.toolTip())
        card.content_layout.addWidget(self.manual_summary_panel)

        self.engineering_toggle = QToolButton()
        self.engineering_toggle.setObjectName("engineeringTelemetryToggle")
        self.engineering_toggle.setText("详细状态")
        self.engineering_toggle.setCheckable(True)
        self.engineering_toggle.setChecked(False)
        self.engineering_toggle.setArrowType(Qt.ArrowType.RightArrow)
        self.engineering_toggle.setToolButtonStyle(
            Qt.ToolButtonStyle.ToolButtonTextBesideIcon
        )
        self.engineering_toggle.setToolTip("查看飞控与 Odin 位姿对照、机载链路、控制诊断、安全门控及操纵配置")
        self.engineering_toggle.toggled.connect(self._set_engineering_visible)
        return card

    def _set_key_strength(self) -> None:
        """只改变试操的按键杆量，保留经典布局的左右杆独立设置。"""
        self.virtual_sticks.strength = self.key_strength.currentData()

    def _arrange_trial_header(self) -> None:
        """窄栏为三档手感让出标题位置，始终保留操纵状态。"""
        compact = self._manual_status_wrapped and self.layout_button.isChecked()
        self.manual_card.title_label.setVisible(not compact)
        self.feel_label.setVisible(not compact)

    def set_stick_availability(self, ready: bool, reason: str = "") -> None:
        """试杆一直可用，切换布局和恢复连接均不得自动开始发送。"""
        button = self.stick_control
        if not ready:
            button.setChecked(False)
        button.setEnabled(ready)
        if button.isChecked():
            text, hint = "操纵已启用", "按机体方向操纵，松开双杆悬停。点击退出操纵。"
        elif ready:
            text, hint = "启用操纵", "当前仅试杆。点击后重新推杆将接管飞行，右杆按机体方向平移。"
        else:
            text, hint = "仅试杆", reason
        set_text_if_changed(button, text)
        set_tooltip_if_changed(button, hint)

    def _switch_manual_layout(self, trial: bool) -> None:
        """仅记忆布局，重新进入虚拟摇杆时须显式启用发送。"""
        self.stick_control.setChecked(False)
        self.layout_button.setText("切回按键" if trial else "虚拟摇杆")
        self.manual_card.title_label.setText("虚拟摇杆" if trial else "手动操纵")
        for widget in (self.classic_sticks, self.coordinate_status_group, self.keyboard_hint, self.manual_summary_panel):
            widget.setVisible(not trial)
        for widget in (self.virtual_sticks, self.key_strength, self.feel_switch, self.stick_control):
            widget.setVisible(trial)
        self._arrange_trial_header()
        self.manual_card.setFocusProxy(self.virtual_sticks if trial else None)
        if trial and self.virtual_sticks.isVisible():
            self.virtual_sticks.setFocus()

    def _build_motion_group(
        self,
        side: str,
        definitions: tuple[
            tuple[str, str, int, int, tuple[float, float, float, float]], ...
        ],
        sensitivity: QComboBox,
    ) -> QFrame:
        """创建带轮廓、回中指示和中央灵敏度控件的十字摇杆。"""
        group = QFrame()
        group.setObjectName(f"{side}JoystickDeck")
        group.setProperty("joystickDeck", True)
        group.setMinimumWidth(218)
        group.setMaximumWidth(380)
        group.setSizePolicy(
            QSizePolicy.Policy.Expanding,
            QSizePolicy.Policy.Fixed,
        )
        grid = QGridLayout(group)
        grid.setContentsMargins(12, 11, 12, 11)
        grid.setHorizontalSpacing(7)
        grid.setVerticalSpacing(7)
        indicator = _JoystickOffsetIndicator()
        for name, text, row, column, values in definitions:
            grid.addWidget(self._motion_button(name, text, values), row, column)
            self._motion_indicators[name] = indicator
            self._motion_offsets[name] = (float(column - 1), float(row - 1))

        center = QWidget()
        center.setObjectName("joystickCenterControls")
        center_layout = QVBoxLayout(center)
        center_layout.setContentsMargins(0, 0, 0, 0)
        center_layout.setSpacing(3)
        center_layout.addWidget(
            indicator, 0, Qt.AlignmentFlag.AlignHCenter
        )
        center_layout.addWidget(
            sensitivity, 0, Qt.AlignmentFlag.AlignHCenter
        )
        grid.addWidget(center, 1, 1, Qt.AlignmentFlag.AlignCenter)
        for column in range(3):
            grid.setColumnStretch(column, 1)
        return group

    @staticmethod
    def _sensitivity_combo(accessible_name: str) -> DownwardComboBox:
        """创建低、中、高三档的单次摇杆增量倍率选择器。"""
        combo = DownwardComboBox()
        combo.setProperty("sensitivityControl", True)
        combo.setAccessibleName(accessible_name)
        combo.setToolTip(f"{accessible_name}：低 0.5× / 中 1.0× / 高 2.0×")
        combo.setProperty("baseToolTip", combo.toolTip())
        combo.addItem("低 0.5×", 0.5)
        combo.addItem("中 1.0×", 1.0)
        combo.addItem("高 2.0×", 2.0)
        combo.setCurrentIndex(1)
        combo.setFixedWidth(86)
        return combo

    @staticmethod
    def _summary_metric(title: str, unit: str, *, mode: bool = False) -> tuple[QFrame, QLabel]:
        """创建一个标题、醒目数值和单位组成的摘要卡片。"""
        metric = QFrame()
        metric.setObjectName("manualSummaryMetric")
        metric.setMinimumWidth(50)
        metric.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
        layout = QVBoxLayout(metric)
        layout.setContentsMargins(4, 0, 2, 0)
        layout.setSpacing(1)
        title_label = QLabel(title)
        title_label.setObjectName("manualSummaryTitle")
        value = ElidedLabel("--") if mode else QLabel("--")
        value.setObjectName("flightModeValue" if mode else "manualSummaryValue")
        unit_label = QLabel(unit)
        unit_label.setObjectName("manualSummaryUnit")
        caption = QHBoxLayout()
        caption.setSpacing(3)
        caption.addWidget(title_label)
        caption.addWidget(unit_label)
        caption.addStretch(1)
        layout.addLayout(caption)
        layout.addWidget(value)
        return metric, value

    def _set_engineering_visible(self, visible: bool) -> None:
        """展开或收起位姿、速度、控制周期与指令增量。"""
        self.engineering_panel.setVisible(visible)
        self.engineering_toggle.setArrowType(
            Qt.ArrowType.DownArrow if visible else Qt.ArrowType.RightArrow
        )

    def _refresh_manual_increment_details(self, _index: int = -1) -> None:
        """按两个摇杆的当前倍率刷新用户可读的单次期望量增量。"""
        left_increment = VELOCITY_SCALE * float(
            self.left_sensitivity_combo.currentData()
        )
        right_increment = VELOCITY_SCALE * float(
            self.right_sensitivity_combo.currentData()
        )
        values = (
            f"±{left_increment:.2f} m/s", f"±{math.degrees(left_increment):.1f} °/s",
            f"±{right_increment:.2f} m/s", f"±{right_increment:.2f} m/s",
        )
        for label, value in zip(self.engineering_panel.increments, values):
            set_text_if_changed(label, value)

    @staticmethod
    def _button(text: str, role: str, object_name: str) -> QPushButton:
        """创建带语义角色和自动宽度策略的按钮。"""
        button = QPushButton(text)
        button.setObjectName(object_name)
        button.setProperty("role", role)
        button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        button.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        return button

    @staticmethod
    def _spin_box(
        minimum: float, maximum: float, decimals: int, suffix: str
    ) -> NoWheelDoubleSpinBox:
        """创建带明确范围的坐标输入，避免自由文本解析歧义。"""
        control = NoWheelDoubleSpinBox()
        control.setRange(minimum, maximum)
        control.setDecimals(decimals)
        control.setSingleStep(10 ** (-min(decimals, 3)))
        control.setSuffix(suffix)
        control.setProperty("compactValueInput", True)
        control.setKeyboardTracking(False)
        return control

    @staticmethod
    def _set_status_chip(chip: QLabel, text: str, tone: str) -> None:
        """仅在文字或语义颜色变化时刷新顶部状态块。"""
        set_text_if_changed(chip, text)
        if chip.property("tone") != tone:
            chip.setProperty("tone", tone)
            repolish(chip)

    @staticmethod
    def _battery_chip_state(
        snapshot: VehicleSnapshot,
        connection_mode: str,
    ) -> tuple[str, str]:
        """按仿真/实机语义返回电池状态块文字与颜色。"""
        if not snapshot.onboard_available or not snapshot.battery_valid:
            return "电池 · --", "warning"

        if connection_mode == "simulation":
            percentage = snapshot.battery_percentage
            if not math.isfinite(percentage) or not 0.0 <= percentage <= 1.0:
                return "电池 · --", "warning"
            if percentage >= SIMULATION_BATTERY_GOOD_PERCENTAGE:
                tone = "good"
            elif percentage >= SIMULATION_BATTERY_WARNING_PERCENTAGE:
                tone = "warning"
            else:
                tone = "bad"
            return f"电池 · {percentage * 100.0:.0f}%", tone

        voltage = snapshot.battery_voltage
        if not math.isfinite(voltage) or voltage <= 0.0:
            return "电池 · --", "warning"
        if voltage >= HARDWARE_BATTERY_GOOD_VOLTAGE:
            tone = "good"
        elif voltage >= HARDWARE_BATTERY_WARNING_VOLTAGE:
            tone = "warning"
        else:
            tone = "bad"
        return f"电池 · {voltage:.2f} V", tone

    def _motion_button(
        self, name: str, text: str, values: tuple[float, float, float, float]
    ) -> QPushButton:
        """创建运动按钮，统一绑定鼠标反馈和命令生成入口。"""
        button = self._button(text, "neutral", f"motion_{name}")
        button.setProperty("compact", True)
        button.setProperty("manualActive", False)
        tooltip = _MANUAL_MOTION_TOOLTIPS[name]
        button.setToolTip(tooltip)
        button.setProperty("baseToolTip", tooltip)
        button.setAccessibleDescription(tooltip)
        button.pressed.connect(
            lambda action=name: self._set_motion_feedback(action, True)
        )
        button.released.connect(
            lambda action=name: self._set_motion_feedback(action, False)
        )
        button.clicked.connect(
            lambda _checked=False, action=name: self.trigger_motion(
                action, pulse=False
            )
        )
        self.motion_buttons[name] = button
        self._motion_vectors[name] = values
        return button

    def coordinate_mode(self) -> str:
        """返回当前手动 XY 输入坐标系标识。"""
        return str(self.coordinate_mode_combo.currentData())

    def _emit_coordinate_mode_changed(self, _index: int) -> None:
        """把坐标系实际切换作为语义信号交给主窗口记录。"""
        self.coordinate_mode_changed.emit(
            self.coordinate_mode(), self.coordinate_mode_combo.currentText()
        )

    def _sensitivity_for(self, name: str) -> float:
        """返回目标动作所属摇杆的当前倍率。"""
        combo = (
            self.left_sensitivity_combo
            if name in {"up", "down", "yaw_left", "yaw_right"}
            else self.right_sensitivity_combo
        )
        return float(combo.currentData())

    def _command_for(self, name: str) -> tuple[float, float, float, float]:
        """应用独立灵敏度，并按需把机体 XY 增量旋转到本地 ENU。"""
        factor = self._sensitivity_for(name)
        vx, vy, vz, yaw_rate = (
            value * factor for value in self._motion_vectors[name]
        )
        if self.coordinate_mode() == "body" and (vx != 0.0 or vy != 0.0):
            cosine = math.cos(self._latest_yaw)
            sine = math.sin(self._latest_yaw)
            vx, vy = cosine * vx - sine * vy, sine * vx + cosine * vy
        values = (vx, vy, vz, yaw_rate)
        return tuple(0.0 if abs(value) < 1e-12 else value for value in values)

    def trigger_motion(self, name: str, *, pulse: bool = True) -> None:
        """让鼠标和键盘通过同一路径生成摇杆增量并更新反馈。"""
        button = self.motion_buttons.get(name)
        # 点击卡片以外区域时窗口仍可能收到旧快捷键，虚拟摇杆禁止穿透到增量接口。
        if self.virtual_sticks.isVisible() or button is None or not button.isEnabled():
            return
        if pulse:
            self._set_motion_feedback(name, True)
            QTimer.singleShot(
                160,
                button,
                lambda action=name: self._set_motion_feedback(action, False),
            )
        self.motion_requested.emit(*self._command_for(name))

    def _set_motion_feedback(self, name: str, active: bool) -> None:
        """同步按钮高亮与所属底盘的二维实时偏移。"""
        button = self.motion_buttons.get(name)
        indicator = self._motion_indicators.get(name)
        if button is None or indicator is None:
            return
        if button.property("manualActive") != active:
            button.setProperty("manualActive", active)
            repolish(button)
        if active:
            self._active_indicator_action[indicator] = name
            indicator.set_offset(*self._motion_offsets[name])
        elif self._active_indicator_action.get(indicator) == name:
            self._active_indicator_action.pop(indicator, None)
            indicator.set_offset(0.0, 0.0)

    def mark_manual_command(self) -> None:
        """记录最近一次实际发送的运动或制动悬停指令。"""
        self._last_manual_command_at = time.monotonic()
        self._refresh_manual_command_age()

    def _refresh_manual_command_age(self) -> None:
        """刷新最近手动指令距当前时刻的可扫读年龄。"""
        if self._last_manual_command_at is None:
            text = "最近指令 · 尚未发送"
        else:
            elapsed = max(0.0, time.monotonic() - self._last_manual_command_at)
            text = f"最近指令 · {elapsed:.1f} s"
        set_text_if_changed(self.last_manual_command_chip, text)

    def _size_auxiliary_buttons(self) -> None:
        """把齿轮与 Wi-Fi 按钮固定为一致的紧凑正方形。"""
        for button in (
            self.origin_settings_button,
            self.communication_test_button,
        ):
            button.setFixedSize(
                self._AUXILIARY_BUTTON_SIZE,
                self._AUXILIARY_BUTTON_SIZE,
            )

    def origin(self) -> tuple[float, float, float]:
        """返回实机连接后用于原点确认的本地坐标。"""
        return self._origin

    def takeoff_altitude(self) -> float:
        """返回当前起飞设定高度（米）。"""
        return float(self.takeoff_altitude_input.value())

    def takeoff_speed(self) -> float:
        """返回当前起飞最大爬升速度（米/秒）。"""
        return float(self.takeoff_speed_input.value())

    def land_speed(self) -> float:
        """返回当前 LAND 目标下降速度（米/秒）。"""
        return float(self.land_speed_input.value())

    def _refresh_origin_summary(self) -> None:
        """在环境卡片展示当前缓存原点摘要。"""
        lat, lon, alt = self._origin
        set_text_if_changed(
            self.origin_summary,
            f"实机连接原点 · 纬度 {lat:.7f}  经度 {lon:.7f}  高度 {alt:.1f} m"
        )

    def _open_origin_settings(self) -> None:
        """打开原点配置对话框；确认后只更新本地缓存。"""
        dialog = OriginConfigDialog(self._origin, parent=self)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            self.set_origin(dialog.origin())

    def set_origin(self, origin: tuple[float, float, float]) -> None:
        """应用本机已保存或人工修改的原点，并通知启动偏好保存。"""
        self._origin = tuple(origin)
        self._refresh_origin_summary()
        self.origin_changed.emit(self._origin)

    def update_snapshot(
        self,
        snapshot: VehicleSnapshot,
        connection_mode: str = "none",
    ) -> None:
        """刷新摘要、常驻状态与默认折叠的机载工程诊断。"""
        x, y, z, task_yaw = snapshot.task_pose
        vx, vy, vz = snapshot.task_velocity_values
        online = snapshot.onboard_available and snapshot.connected and not snapshot.endpoint_conflict
        task_pose_ready = (online and snapshot.local_position_valid and snapshot.navigation_ready
                           and all(math.isfinite(item) for item in snapshot.task_pose))
        for label, value in ((self.x_summary_value, x), (self.y_summary_value, y)):
            set_text_if_changed(label, f"{value:+.2f}" if task_pose_ready else "--")
            set_tooltip_if_changed(label, f"{snapshot.navigation_frame} 任务坐标系（米）")

        set_tooltip_if_changed(
            self.takeoff_altitude_input,
            f"起飞目标 Z（{snapshot.navigation_frame} 坐标系，单位：m）；最小实际上升量由机载参数决定",
        )
        self._latest_yaw = snapshot.yaw
        set_tooltip_if_changed(self.altitude_summary_value, f"{snapshot.navigation_frame} 坐标系 Z（m）")
        set_tooltip_if_changed(self.heading_summary_value, f"{snapshot.navigation_frame} 坐标系航向（°）")
        set_text_if_changed(self.altitude_summary_value, f"{z:+.2f}" if task_pose_ready else "--")
        set_text_if_changed(
            self.actual_speed_summary_value,
            f"{math.hypot(vx, vy, vz):.2f}" if task_pose_ready else "--",
        )
        set_text_if_changed(
            self.heading_summary_value,
            f"{math.degrees(task_yaw):+.1f}" if task_pose_ready else "--",
        )
        set_text_if_changed(
            self.horizontal_summary_value,
            f"{math.hypot(snapshot.target_vx, snapshot.target_vy):.2f}" if online else "--",
        )
        set_text_if_changed(
            self.vertical_summary_value, f"{snapshot.target_vz:+.2f}" if online else "--"
        )
        set_text_if_changed(
            self.yaw_rate_summary_value,
            f"{math.degrees(snapshot.target_yaw_rate):+.1f}" if online else "--",
        )

        authority = snapshot.onboard_available and not snapshot.endpoint_conflict and snapshot.control_authority
        self._set_status_chip(
            self.control_authority_chip,
            "控制权 · 已取得" if authority else "控制权 · 未取得",
            "good" if authority else "bad",
        )
        autopilot_mode = (
            snapshot.autopilot_mode
            if online and snapshot.autopilot_mode
            else "--"
        )
        set_text_if_changed(self.mode_summary_value, autopilot_mode)
        set_tooltip_if_changed(self.mode_summary_value, f"飞控模式 · {autopilot_mode}")
        set_text_if_changed(self.compact_mode, f"飞控  {autopilot_mode}")
        self._set_status_chip(
            self.autopilot_mode_chip,
            f"飞控模式 · {autopilot_mode}",
            "neutral",
        )
        battery_text, battery_tone = self._battery_chip_state(
            snapshot,
            str(connection_mode or "none").lower(),
        )
        if snapshot.endpoint_conflict:
            battery_text, battery_tone = "电池 · --", "warning"
        self._set_status_chip(
            self.battery_status_chip,
            battery_text,
            battery_tone,
        )
        battery = battery_text.removeprefix("电池 · ").removesuffix("%").removesuffix(" V")
        set_text_if_changed(self.battery_unit, "%" if connection_mode == "simulation" else "V")
        self._set_status_chip(self.battery_summary_value, battery, battery_tone)
        status_rate = snapshot.status_rate_hz
        status_rate_valid = (
            snapshot.onboard_available and not snapshot.endpoint_conflict
            and math.isfinite(status_rate)
            and status_rate > 0.0
        )
        rate_text = f"{status_rate:.2f} Hz" if status_rate_valid else "-- Hz"
        rate_good = status_rate_valid and (
            STATUS_RATE_TARGET_HZ - STATUS_RATE_TOLERANCE_HZ
            <= status_rate
            <= STATUS_RATE_TARGET_HZ + STATUS_RATE_TOLERANCE_HZ
        )
        self._set_status_chip(
            self.communication_rate_chip,
            f"通讯频率 · {rate_text}",
            "good" if rate_good else "warning",
        )
        self._set_status_chip(
            self.rate_summary_value, rate_text.removesuffix(" Hz"),
            "good" if rate_good else "warning",
        )
        self._refresh_manual_command_age()
        self.engineering_panel.update_snapshot(snapshot, online, task_pose_ready)

    def apply_availability(
        self,
        state: UiAvailability,
        closing: bool = False,
        communication_running: bool = False,
        communication_cancel_pending: bool = False,
    ) -> None:
        """统一应用状态机，并让检测中的 Wi-Fi 按钮保留显式终止入口。"""
        self.simulation_slot.setCurrentIndex(int(state.stop_simulation))
        self.hardware_slot.setCurrentIndex(int(state.disconnect_hardware))
        self.simulation_button.setEnabled(state.start_environment)
        self.hardware_button.setEnabled(state.start_environment)
        self.communication_test_button.setEnabled(
            (state.communication_test or communication_running)
            and not communication_cancel_pending
            and not closing
        )
        self.origin_settings_button.setEnabled(state.origin_settings)
        self.stop_simulation_button.setEnabled(state.stop_simulation)
        self.disconnect_hardware_button.setEnabled(state.disconnect_hardware)
        self.takeoff_button.setEnabled(state.takeoff)
        # 目标高度超限时必须保留修改入口。
        self.takeoff_altitude_input.setEnabled((state.takeoff or state.waypoint_configuration) and not closing)
        self.takeoff_speed_input.setEnabled(state.takeoff and not closing)
        self.land_speed_input.setEnabled(state.land and not closing)
        self.land_button.setEnabled(state.land)
        self.hover_button.setEnabled(state.hover)
        for button in self.motion_buttons.values():
            button.setEnabled(state.motion)
        # 坐标系和灵敏度会改变下一条手动指令，与运动按钮共用同一门控。
        for control in (
            self.coordinate_mode_combo,
            self.left_sensitivity_combo,
            self.right_sensitivity_combo,
        ):
            control.setEnabled(state.motion)
            control.setToolTip(
                str(control.property("baseToolTip") or "")
                if state.motion
                else state.flight_reason
            )
        if not state.motion:
            for name in self.motion_buttons:
                self._set_motion_feedback(name, False)

        if state.start_environment:
            self.simulation_button.setToolTip(
                "启动本机 SITL、MAVROS、仿真机载节点和避障演示，使用 SITL 自身 Home"
            )
            self.hardware_button.setToolTip(
                "连接机载服务并申请控制权，连接后自动检查飞行条件"
            )
        else:
            env_tip = (
                "当前已有仿真或机载会话，请先关闭仿真/断开实机后再切换"
                if not closing
                else "地面站正在安全退出"
            )
            self.simulation_button.setToolTip(env_tip)
            self.hardware_button.setToolTip(env_tip)

        if communication_running:
            self.communication_test_button.setIcon(self._communication_stop_icon)
            self.communication_test_button.setAccessibleName("终止实机通讯链路检测")
            self.communication_test_button.setAccessibleDescription(
                "立即终止当前纯订阅通讯检测"
            )
            self.communication_test_button.setToolTip(
                "正在检测实机通讯；点击红色方块终止检测"
                if not communication_cancel_pending
                else "正在终止实机通讯检测…"
            )
        elif state.communication_test:
            self.communication_test_button.setIcon(self._wifi_icon)
            self.communication_test_button.setAccessibleName("检测实机通讯链路")
            self.communication_test_button.setAccessibleDescription(
                "只接收状态与日志，不申请控制租约或发送命令"
            )
            self.communication_test_button.setToolTip(
                "检测实机通讯链路：只接收状态与日志，不申请租约、不发送命令、"
                "不启动或停止任何机载服务"
            )
        elif closing:
            self.communication_test_button.setIcon(self._wifi_icon)
            self.communication_test_button.setToolTip("地面站正在安全退出")
        else:
            self.communication_test_button.setIcon(self._wifi_icon)
            self.communication_test_button.setToolTip(
                "已有环境会话或工作流正在执行，请先完成或断开后再检测通讯"
            )

        if state.origin_settings:
            self.origin_settings_button.setToolTip(
                "配置飞控/EKF 原点，连接后满足地面维护条件时自动确认"
            )
        elif closing:
            self.origin_settings_button.setToolTip("地面站正在安全退出")
        else:
            self.origin_settings_button.setToolTip(
                "仿真运行中或已连接实机时不可修改原点；请先关闭仿真/断开实机"
            )

        if state.stop_simulation:
            self.stop_simulation_button.setToolTip(
                "释放控制权并结束本项目启动的本地 SITL、MAVROS、仿真机载及避障进程"
            )
        else:
            self.stop_simulation_button.setToolTip(
                "仅在本地仿真会话（或正在启动仿真）时可用"
            )
        if state.disconnect_hardware:
            self.disconnect_hardware_button.setToolTip(
                "释放实机控制租约；不会远程终止机载服务进程"
            )
        else:
            self.disconnect_hardware_button.setToolTip(
                "仅在实机连接会话（或正在连接实机）时可用"
            )

        for button in (self.takeoff_button, self.land_button):
            button.setToolTip(state.flight_reason)
        for button in (self.hover_button, *self.motion_buttons.values()):
            button.setToolTip(
                str(button.property("baseToolTip") or "")
                if button.isEnabled()
                else state.flight_reason
            )
