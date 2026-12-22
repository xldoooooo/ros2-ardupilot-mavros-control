"""独立标记校准面板：Tag 配置、滑窗操作、位姿对照与折叠诊断。"""

from __future__ import annotations

from typing import Any

from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QResizeEvent, QWheelEvent
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ground_station_core.qt_ui.theme import STYLE_SHEET
from ground_station_core.qt_ui.window_chrome import ShadowWindowChromeMixin

from .ros_client import CorrectionPanelClient
from .tag_editor import TagConfigEditor

# 独立面板桌面身份；保持与已有启动入口兼容。
DESKTOP_APPLICATION_NAME = "ROS 2 AprilTag Odin Correction"
# 既有校准协议；Tag 编辑为新增的独立可选服务。
INTERFACE_VERSION = "2.0"
# 对应 StartCorrection 首次和后续操作枚举。
OPERATION_FIRST = 1
OPERATION_NEXT = 2
# 窄屏使用纵向状态组及可换行位姿详情。
COMPACT_LAYOUT_WIDTH_PX = 820
# 两个编辑区域均保留完整输入宽度后，再切为左右并排。
SIDE_BY_SIDE_WIDTH_PX = 1100
# 复用主GUI主题，仅补充独立校准面板的布局与状态层级。
PANEL_STYLE_SHEET = STYLE_SHEET + """
QWidget#correctionPanelRoot, QWidget#correctionBody { background: #f2f6fa; }
QFrame#correctionSection {
    background: white; border: 1px solid #cfdeea; border-radius: 7px;
}
QLabel#valueLabel { font-size: 9.5pt; }
QLabel#warningLabel { color: #8b4a18; }
QLabel#summaryValue { color: #095987; font-weight: 600; }
QLabel#ownership {
    color: #095987; background: #e5f2fc; padding: 3px 7px;
    border-radius: 4px; font-size: 9pt; font-weight: 600;
}
QFrame#windowSummary { background: #f2f6fa; border-radius: 5px; }
QPushButton#diagnostics { text-align: left; color: #095987; background: white; }
QPushButton#diagnostics:hover { background: #e5f2fc; }
QTableWidget#tagConfigTable QLineEdit { min-height: 20px; padding: 0; }
QSpinBox {
    min-height: 25px; padding: 2px 7px; background: white;
    border: 1px solid #afc3d6; border-radius: 4px;
}
QSpinBox:disabled { color: #98a4b1; background: #edf0f2; border-color: #dbe0e5; }
"""


class _NoWheelSpinBox(QSpinBox):
    """禁用滚轮改值，避免滚动页面时误改 Tag ID 或滑窗长度。"""

    def wheelEvent(self, event: QWheelEvent) -> None:
        """将滚轮交还页面滚动，不改输入值。"""
        event.ignore()


class _AutomaticReadOnlyTagEditor(TagConfigEditor):
    """复用现有配置编辑器；自动校准期间只保留查看和重新读取。"""

    def set_service_status(self, status: dict[str, Any]) -> None:
        """将 owner 作为保存门控，不改变真实校准状态或覆盖编辑草稿。"""
        super().set_service_status({
            **status, "active": bool(status.get("active") or status.get("automatic_owner"))
        })
        # 手动空闲可尝试保存；空表/unknown 的拒绝仍由原保存逻辑和服务负责。
        if (
            not status.get("automatic_owner") and not status.get("active")
            and status.get("fresh") and status.get("service_available")
            and status.get("interface_version") == INTERFACE_VERSION
        ):
            self.save_button.setEnabled(not self._busy)
        if status.get("automatic_owner"):
            self.connection_notice.setText(f"自动校准独占中：{status['automatic_owner']}；Tag 配置只读")
        self._update_row_controls()

    def _update_row_controls(self, *_args: Any) -> None:
        """读取完成和选中行变化也不能重新开放自动期间的编辑按钮。"""
        super()._update_row_controls(*_args)
        if not hasattr(self, "_manual_edit_triggers"):
            self._manual_edit_triggers = self.table.editTriggers()
        automatic = bool(self._status.get("automatic_owner"))
        self.table.setEditTriggers(
            QAbstractItemView.EditTrigger.NoEditTriggers
            if automatic else self._manual_edit_triggers
        )
        self.add_button.setEnabled(not automatic and not self._busy)
        for widget in self._parameter_inputs:
            widget.setEnabled(not automatic and not self._busy)
        if automatic:
            for button in (self.save_button, self.up_button, self.down_button,
                           self.delete_button, self.clear_button):
                button.setEnabled(False)


class _PanelBridge(QObject):
    """把 ROS 客户端线程的请求结果投递到 Qt 主线程。"""

    completed = Signal(str, object, str)


class CorrectionPanelWindow(ShadowWindowChromeMixin, QMainWindow):
    """不加入飞行会话、也不发送飞行命令的滑窗标定子面板。"""

    def __init__(
        self,
        *,
        client: CorrectionPanelClient | None = None,
        parent: QWidget | None = None,
    ) -> None:
        """创建独立面板与异步客户端，不接管飞行会话。"""
        super().__init__(parent)
        self.client = client or CorrectionPanelClient()
        self._bridge = _PanelBridge(self)
        self._bridge.completed.connect(self._on_completed)
        self._request_busy = False
        self._latest_status: dict[str, Any] = {}
        self._window_value_initialized = False
        self._automatic_owner = ""
        self._deferred_apply_requested = False
        self._deferred_apply_job_id = ""
        self._compact_layout: bool | None = None
        self._side_by_side: bool | None = None

        self.setWindowTitle(DESKTOP_APPLICATION_NAME)
        self._configure_window_chrome()
        self.setMinimumSize(560, 460)
        available = self.screen().availableGeometry()
        self.resize(min(1180, available.width()), min(860, available.height()))
        self._build_ui()
        self.client.start()
        self._timer = QTimer(self)
        self._timer.setInterval(250)
        self._timer.timeout.connect(self._refresh)
        self._timer.start()
        self._refresh()

    def _build_ui(self) -> None:
        """服务端滑窗与草稿分区，候选和实际修正常显，诊断按需展开。"""
        root = QWidget()
        root.setObjectName("correctionPanelRoot")
        self.setCentralWidget(root)
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(0, 0, 0, 0)
        root_layout.setSpacing(0)
        root_layout.addWidget(self._build_window_title_bar("标记校准"))

        scroll = QScrollArea()
        self._scroll = scroll
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        body = QWidget()
        body.setObjectName("correctionBody")
        scroll.setWidget(body)
        layout = QVBoxLayout(body)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(8)
        warning = QLabel(
            "仅修正 X、Y 和航向。应用 ACK 不代表 EKF 已稳定，PoseStamped 无 reset counter。"
            "本窗不解锁、不起飞、不切换飞行模式。"
        )
        warning.setObjectName("warningLabel")
        warning.setWordWrap(True)
        layout.addWidget(warning)

        self._main_layout = QGridLayout()
        self._main_layout.setSpacing(10)
        layout.addLayout(self._main_layout)
        self._tag_group, tag_layout = self._section("Tag 配置 · 世界坐标")
        self.tag_editor = _AutomaticReadOnlyTagEditor(self.client)
        tag_layout.addWidget(self.tag_editor)
        self._calibration_column = self._build_controls()

        self._status_layout = QGridLayout()
        self._status_layout.setSpacing(10)
        layout.addLayout(self._status_layout)
        self.correction_state = self._value_label()
        self.candidate_value = self._value_label()
        self.candidate_value.setObjectName("summaryValue")
        self.delta_value = self._value_label()
        self.apply_state_value = self._value_label()
        self._correction_group = self._readings("候选与质量", (
            ("采样任务", self.correction_state),
            ("候选修正", self.candidate_value),
            ("变化 / 预计跳变", self.delta_value),
            ("应用状态", self.apply_state_value),
        ))
        self.extnav_state = self._value_label()
        self.extnav_value = self._value_label()
        self.extnav_value.setObjectName("summaryValue")
        self.extnav_event = self._value_label()
        self.final_sample = self._value_label()
        self._extnav_group = self._readings("extnav 实际修正", (
            ("Odin / 修正", self.extnav_state),
            ("生效值", self.extnav_value),
            ("最终样本", self.final_sample),
            ("最近事件", self.extnav_event),
        ))

        self.details_group = QPushButton("▸  诊断与任务详情")
        self.details_group.setObjectName("diagnostics")
        self.details_group.setCheckable(True)
        self.details_group.setProperty("compact", True)
        layout.addWidget(self.details_group)
        self.details = self._build_diagnostics()
        self.details.hide()
        self.details_group.toggled.connect(self._toggle_details)
        layout.addWidget(self.details)
        layout.addStretch(1)
        root_layout.addWidget(scroll, 1)
        self._update_responsive_layout(self.width())
        self._sync_window_chrome()

    @staticmethod
    def _section(title: str) -> tuple[QFrame, QVBoxLayout]:
        """标题和内容采用独立布局，允许长状态换行。"""
        section = QFrame()
        section.setObjectName("correctionSection")
        layout = QVBoxLayout(section)
        layout.setContentsMargins(11, 9, 11, 9)
        layout.setSpacing(6)
        label = QLabel(title)
        label.setObjectName("cardTitle")
        layout.addWidget(label)
        return section, layout

    def _build_controls(self) -> QFrame:
        """请求参数和滑窗回读并列，保留手动调试及服务端拒绝路径。"""
        column, layout = self._section("多 Tag 滑窗校准")
        inputs = QHBoxLayout()
        self.tag_id_input = _NoWheelSpinBox()
        self.tag_id_input.setRange(0, 2_147_483_647)
        self.window_size_input = _NoWheelSpinBox()
        self.window_size_input.setRange(2, 20)
        self.window_size_input.setValue(5)
        self.window_size_input.setToolTip("非空滑窗由服务端锁定长度。清空后可按新长度开始首次校准。")
        for name, control in (("预期 Tag ID", self.tag_id_input),
                              ("滑窗长度", self.window_size_input)):
            control.setAccessibleName(name)
            inputs.addWidget(QLabel(name))
            inputs.addWidget(control)
        inputs.addStretch(1)
        self.ownership = QLabel()
        self.ownership.setObjectName("ownership")
        inputs.addWidget(self.ownership)
        layout.addLayout(inputs)

        summary = QFrame()
        summary.setObjectName("windowSummary")
        form = QFormLayout(summary)
        form.setContentsMargins(9, 6, 9, 6)
        form.setVerticalSpacing(3)
        self.window_summary = self._value_label()
        self.window_summary.setObjectName("summaryValue")
        self.window_tags = self._value_label()
        form.addRow("服务端滑窗", self.window_summary)
        form.addRow("Tag 顺序", self.window_tags)
        layout.addWidget(summary)

        self.service_notice = self._value_label()
        self.service_notice.setObjectName("mutedLabel")
        layout.addWidget(self.service_notice)
        self.apply_checkbox = QCheckBox("收敛后确认应用（默认仅采样）")
        self.apply_checkbox.toggled.connect(self._refresh_ownership)
        layout.addWidget(self.apply_checkbox)
        self.first_button = QPushButton("开始首次校准")
        self.first_button.setProperty("role", "primary")
        self.first_button.clicked.connect(lambda: self._start(OPERATION_FIRST))
        self.start_button = self.first_button
        self.next_button = QPushButton("开始第 2 次校准")
        self.next_button.setProperty("role", "primary")
        self.next_button.clicked.connect(lambda: self._start(OPERATION_NEXT))
        self.stop_button = QPushButton("停止本次采样")
        self.stop_button.setToolTip("停止当前活动任务。已发送的修正仍会继续对账。")
        self.stop_button.clicked.connect(self._stop)
        self.clear_button = QPushButton("清空滑窗")
        self.clear_button.clicked.connect(self._clear)
        self.apply_saved_button = QPushButton("应用当前滑窗结果")
        self.apply_saved_button.clicked.connect(self._apply_saved)

        for buttons in ((self.first_button, self.next_button, self.stop_button),
                        (self.clear_button, self.apply_saved_button)):
            row = QHBoxLayout()
            for button in buttons:
                button.setProperty("compact", True)
                row.addWidget(button, 1)
            layout.addLayout(row)
        self.command_message = self._value_label()
        self.command_message.setObjectName("mutedLabel")
        self.command_message.setText("停止仅对活动任务生效。已发出的修正会继续对账。")
        layout.addWidget(self.command_message)
        layout.addStretch(1)
        return column

    def _readings(self, title: str, rows: tuple[tuple[str, QLabel], ...]) -> QFrame:
        """分组展示可选择的读数和说明。"""
        section, layout = self._section(title)
        form = QFormLayout()
        form.setHorizontalSpacing(12)
        form.setVerticalSpacing(5)
        for name, label in rows:
            heading = QLabel(name)
            heading.setObjectName("mutedLabel")
            label.setAccessibleName(name)
            form.addRow(heading, label)
        layout.addLayout(form)
        layout.addStretch(1)
        return section

    def _build_diagnostics(self) -> QWidget:
        """位姿对照、关键帧与会话均跟随同一快照，收起只影响可见性。"""
        details = QWidget()
        layout = QVBoxLayout(details)
        layout.setContentsMargins(0, 0, 0, 0)
        compare, compare_layout = self._section("FCU 位姿对照 · 各参考系不可直接相减")
        self.pose_table = QTableWidget(4, 5)
        self.pose_table.setHorizontalHeaderLabels(("X (m)", "Y (m)", "Z (m)", "Yaw (°)", "年龄 (s)"))
        self.pose_table.setVerticalHeaderLabels(("FCU 原始", "FCU 修正", "FCU 输入", "EKF 融合"))
        self.pose_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.pose_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.pose_table.setAlternatingRowColors(True)
        self.pose_table.verticalHeader().setDefaultSectionSize(29)
        self.pose_table.setFixedHeight(
            self.pose_table.horizontalHeader().sizeHint().height()
            + self.pose_table.verticalHeader().length() + 2 * self.pose_table.frameWidth()
        )
        for row in range(4):
            for column in range(5):
                item = QTableWidgetItem("—")
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.pose_table.setItem(row, column, item)
        compare_layout.addWidget(self.pose_table)
        notes = QLabel(
            "原始为 odom，修正使用世界 XY 与原始 Z。FCU 输入为 extnav，融合输出来自 MAVROS。"
        )
        notes.setWordWrap(True)
        notes.setObjectName("mutedLabel")
        compare_layout.addWidget(notes)
        layout.addWidget(compare)
        self.raw_pose = self._value_label()
        self.corrected_pose = self._value_label()
        self.pose_fcu = self._value_label()
        self.final_pose = self._value_label()
        self.pose_list = QWidget()
        poses = QFormLayout(self.pose_list)
        poses.setContentsMargins(0, 0, 0, 0)
        poses.addRow("FCU 原始", self.raw_pose)
        poses.addRow("FCU 修正", self.corrected_pose)
        poses.addRow("FCU 输入", self.pose_fcu)
        poses.addRow("EKF 融合", self.final_pose)
        compare_layout.addWidget(self.pose_list)

        self._diagnostics_layout = QGridLayout()
        self._diagnostics_layout.setSpacing(10)
        layout.addLayout(self._diagnostics_layout)
        self.keyframe_values = self._value_label()
        self.quality_value = self._value_label()
        self.registration_value = self._value_label()
        self.sample_value = self._value_label()
        self.performance_value = self._value_label()
        self._quality_group = self._readings("关键帧与拟合质量", (
            ("关键帧 P / Q", self.keyframe_values),
            ("停留段质量", self.quality_value),
            ("基线与配准", self.registration_value),
            ("帧 / 样本", self.sample_value),
            ("耗时 / 时间源", self.performance_value),
        ))
        self.window_revisions = self._value_label()
        self.session_value = self._value_label()
        self.reference_value = self._value_label()
        self.result_value = self._value_label()
        self.result_value.setText("尚无终态结果")
        self._session_group = self._readings("服务与任务", (
            ("实例 / 版本", self.window_revisions),
            ("会话 / 重置", self.session_value),
            ("中心 / 原点 b", self.reference_value),
            ("最近任务终态", self.result_value),
        ))
        return details

    def _toggle_details(self, expanded: bool) -> None:
        """只切换诊断区，不触发重新读取或采样。"""
        self.details_group.setText(("▾" if expanded else "▸") + "  诊断与任务详情")
        self.details.setVisible(expanded)
        if expanded:
            QTimer.singleShot(0, self._reveal_details)

    def _reveal_details(self) -> None:
        """等待布局完成后显示诊断开头，保留折叠入口。"""
        if self.details.isVisible():
            self._scroll.verticalScrollBar().setValue(self.details_group.y())

    @staticmethod
    def _value_label() -> QLabel:
        """值可复制，长路径和服务消息不撑宽面板。"""
        label = QLabel("—")
        label.setObjectName("valueLabel")
        label.setTextFormat(Qt.TextFormat.PlainText)
        label.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse | Qt.TextInteractionFlag.TextSelectableByKeyboard
        )
        label.setWordWrap(True)
        label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        return label

    def _update_responsive_layout(self, width: int) -> None:
        """宽屏并列编辑与校准，窄屏优先采样操作并改用换行位姿。"""
        side_by_side = width >= SIDE_BY_SIDE_WIDTH_PX
        compact = width < COMPACT_LAYOUT_WIDTH_PX
        if self._side_by_side != side_by_side:
            self._side_by_side = side_by_side
            self._main_layout.removeWidget(self._calibration_column)
            self._main_layout.removeWidget(self._tag_group)
            if side_by_side:
                self._main_layout.addWidget(self._tag_group, 0, 0)
                self._main_layout.addWidget(self._calibration_column, 0, 1)
            else:
                self._main_layout.addWidget(self._calibration_column, 0, 0)
                self._main_layout.addWidget(self._tag_group, 1, 0)
            self._main_layout.setColumnStretch(0, 1)
            self._main_layout.setColumnStretch(1, int(side_by_side))
        if self._compact_layout != compact:
            self._compact_layout = compact
            for grid, left, right in (
                (self._status_layout, self._correction_group, self._extnav_group),
                (self._diagnostics_layout, self._quality_group, self._session_group),
            ):
                grid.removeWidget(left)
                grid.removeWidget(right)
                grid.addWidget(left, 0, 0)
                grid.addWidget(right, 1 if compact else 0, 0 if compact else 1)
                grid.setColumnStretch(0, 1)
                grid.setColumnStretch(1, int(not compact))
            self.pose_list.setVisible(compact)
            self.pose_table.setVisible(not compact)

    def resizeEvent(self, event: QResizeEvent) -> None:
        """窗口缩放时同步自绘边框，并在断点两侧重排面板。"""
        super().resizeEvent(event)
        if hasattr(self, "_session_group"):
            self._update_responsive_layout(event.size().width())

    def _start(self, operation: int = OPERATION_FIRST) -> None:
        """先异步 dry-run；选中应用时待候选冻结后再逐值二次确认。"""
        correction = self._latest_status.get("correction", {})
        if correction.get("automatic_owner"):
            self.command_message.setText("自动校准期间面板只读，请通过飞行任务取消/接管")
            return
        extnav = self._latest_status.get("extnav", {})
        self._deferred_apply_requested = self.apply_checkbox.isChecked()
        self._deferred_apply_job_id = ""
        self._request_busy = True
        self.command_message.setText(
            "正在提交 dry-run start 请求；候选冻结前不会授权 extnav 写入…"
            if self._deferred_apply_requested
            else "正在提交 dry-run start 请求…"
        )
        self.client.request_start(
            operation,
            self.tag_id_input.value(),
            self.window_size_input.value(),
            False,
            str(correction.get("service_instance_id", "")),
            int(correction.get("window_revision", 0)),
            int(extnav.get("revision", 0)),
            lambda payload, error: self._bridge.completed.emit("start", payload, error),
        )
        self._refresh_controls()

    def _stop(self) -> None:
        """停止状态中唯一 job；提交已发出时后端仍会如实完成对账。"""
        correction = self._latest_status.get("correction", {})
        if correction.get("automatic_owner"):
            self.command_message.setText("自动校准期间面板只读，请通过飞行任务取消/接管")
            return
        self._request_busy = True
        self.command_message.setText("正在提交 stop 请求…")
        self.client.request_stop(
            str(correction.get("job_id", "")),
            str(correction.get("service_instance_id", "")),
            lambda payload, error: self._bridge.completed.emit("stop", payload, error),
        )
        self._refresh_controls()

    def _clear(self) -> None:
        """默认取消确认后只清空服务窗口，明确说明 extnav active 不受影响。"""
        correction = self._latest_status.get("correction", {})
        if correction.get("automatic_owner"):
            self.command_message.setText("自动校准期间面板只读，请通过飞行任务取消/接管")
            return
        answer = QMessageBox.warning(
            self,
            "确认清空滑窗",
            f"将清空 {correction.get('window_count', 0)} 个 keyframe、候选和累计 N。\n"
            "extnav 当前 active correction 不会被清除。",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        self._request_busy = True
        self.client.request_clear(
            str(correction.get("service_instance_id", "")),
            int(correction.get("window_revision", 0)),
            lambda payload, error: self._bridge.completed.emit("clear", payload, error),
        )
        self._refresh_controls()

    def _apply_saved(self) -> None:
        """逐值展示保存候选、阶段、revisions 和预计跳变后再显式应用。"""
        correction = self._latest_status.get("correction", {})
        if correction.get("automatic_owner"):
            self.command_message.setText("自动校准期间面板只读，请通过飞行任务取消/接管")
            return
        extnav = self._latest_status.get("extnav", {})
        unknown = correction.get("application_state") == "unknown"
        text = (
            f"候选阶段：{correction.get('candidate_stage', '—')}\n"
            f"C = x {correction.get('x_m', 0):+.4f} m，"
            f"y {correction.get('y_m', 0):+.4f} m，"
            f"yaw {correction.get('yaw_deg', 0):+.3f}°\n"
            f"窗口：{correction.get('window_count', 0)}/"
            f"{correction.get('window_size', 0)}，"
            f"window r{correction.get('window_revision', 0)}，"
            f"session={extnav.get('session', '—')}，"
            f"extnav r{extnav.get('revision', 0)}\n"
            f"最近复算预计跳变：{correction.get('position_jump_m', 0):.4f} m / "
            f"{correction.get('yaw_jump_deg', 0):.3f}°。"
            "服务会重新短时订阅 raw 并再次门控。\n\n"
            + (
                "当前为 application_unknown；将使用同一 job/candidate 幂等重试，"
                "不会刷新 CAS 强行覆盖。\n"
                if unknown
                else ""
            )
            + "PoseStamped 无 estimator reset counter；应用事实不等于 EKF 稳定或可实飞。"
        )
        answer = QMessageBox.warning(
            self,
            "确认应用保存候选" if not unknown else "确认重试未知应用",
            text,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        self._request_busy = True
        self.client.request_apply_saved(
            str(correction.get("service_instance_id", "")),
            int(correction.get("window_revision", 0)),
            int(extnav.get("revision", 0)),
            lambda payload, error: self._bridge.completed.emit(
                "apply_saved", payload, error
            ),
        )
        self._refresh_controls()

    def _on_completed(self, kind: str, payload: dict[str, Any], error: str) -> None:
        """显示服务级 ACK；采样/应用可靠终态仍以 result 话题为准。"""
        self._request_busy = False
        if error:
            if kind == "start":
                self._deferred_apply_requested = False
                self._deferred_apply_job_id = ""
            self.command_message.setText(f"{kind} 被拒绝/失败：{error}")
        else:
            job = f" job={payload.get('job_id')}" if payload.get("job_id") else ""
            if kind == "start" and self._deferred_apply_requested:
                self._deferred_apply_job_id = str(payload.get("job_id", ""))
                self._deferred_apply_requested = False
                self.apply_checkbox.setChecked(False)
                self.command_message.setText(
                    f"dry-run 已接受{job}；候选保存后将逐值弹窗确认应用"
                )
            else:
                self.command_message.setText(
                    f"{kind} 已接受{job}：{payload.get('message', '')}"
                )
        self._refresh_controls()

    def _refresh(self) -> None:
        """读取纯数据快照并刷新窗口、候选、应用事实和四段位姿。"""
        status = self.client.status()
        self._latest_status = status
        self.tag_editor.set_service_status({
            **status.get("correction", {}),
            "client_error": str(status.get("startup_error", "")),
            "aircraft_available": any(
                status.get(key, {}).get("fresh")
                for key in ("extnav", "raw", "corrected", "pose_fcu", "final")
            ),
        })
        correction = status.get("correction", {})
        extnav = status.get("extnav", {})
        startup_error = str(status.get("startup_error", ""))
        correction_fresh = bool(correction.get("fresh"))
        extnav_fresh = bool(extnav.get("fresh"))

        if startup_error:
            self.command_message.setText(startup_error)
        elif self._automatic_owner and not correction.get("automatic_owner"):
            self.command_message.setText("自动校准已释放。" if correction_fresh else "等待服务状态。")
        self._automatic_owner = correction.get("automatic_owner", "")
        if correction_fresh:
            window_notice = str(correction.get("window_message", ""))
            if correction.get("window_count"):
                window_notice = f"服务端已锁定长度 {correction.get('window_size', '—')}，清空后可调整。{window_notice}"
            self.service_notice.setText(window_notice or "当前窗口为空，首次采样时设置滑窗长度。")
            if not self._window_value_initialized:
                self.window_size_input.setValue(
                    max(2, int(correction.get("window_size", 5)))
                )
                self._window_value_initialized = True
            self.next_button.setText(
                f"开始第 {correction.get('next_calibration', 2)} 次校准"
            )
            self.correction_state.setText(
                f"{correction.get('operation', '—')}/"
                f"{correction.get('state', '—')} · {correction.get('message', '')}"
            )
            self.window_summary.setText(
                f"{correction.get('window_state', '—')} · "
                f"{correction.get('window_count', 0)}/"
                f"{correction.get('window_size', 0)} · "
                f"成功 N={correction.get('success_count', 0)}，"
                f"下一次={correction.get('next_calibration', 1)}"
            )
            extnav_revision = extnav.get("revision", "—") if extnav_fresh else "—"
            self.window_revisions.setText(
                f"{correction.get('service_instance_id', '—')} / "
                f"window r{correction.get('window_revision', 0)} / "
                f"extnav r{extnav_revision}\n"
                f"service session={correction.get('service_session', '—')} / "
                f"window session={correction.get('window_session', '—')}"
            )
            keyframes = correction.get("keyframes", [])
            self.window_tags.setText(
                " → ".join(str(item.get("tag_id")) for item in keyframes) or "空"
            )
            self.keyframe_values.setText(self._format_keyframes(keyframes))
            candidate_text = (
                f"{correction.get('candidate_stage', '—')} · "
                f"x={correction.get('x_m', 0):+.4f} m  "
                f"y={correction.get('y_m', 0):+.4f} m  "
                f"yaw={correction.get('yaw_deg', 0):+.3f}°  "
                f"tilt={correction.get('tilt_deg', 0):.3f}°"
            )
            quality_text = (
                f"pos σ={correction.get('position_std_m', 0):.4f} m  "
                f"yaw σ={correction.get('yaw_std_deg', 0):.3f}°  "
                f"reproj={correction.get('reprojection_px', 0):.3f} px  "
                f"match={correction.get('odom_match_ms', 0):.2f} ms"
            )
            registration_text = (
                f"Tag {correction.get('baseline_tag_a', -1)}↔"
                f"{correction.get('baseline_tag_b', -1)} · "
                f"O/W={correction.get('odin_baseline_m', 0):.3f}/"
                f"{correction.get('world_baseline_m', 0):.3f} m · "
                f"RMS/max={correction.get('registration_rms_m', 0):.4f}/"
                f"{correction.get('registration_max_m', 0):.4f} m · "
                f"model yaw σ={correction.get('model_yaw_std_deg', 0):.3f}°"
            )
            delta_text = (
                f"Δ=({correction.get('delta_x_m', 0):+.4f}, "
                f"{correction.get('delta_y_m', 0):+.4f}) m / "
                f"{correction.get('delta_yaw_deg', 0):+.3f}° · "
                f"FCU jump={correction.get('position_jump_m', 0):.4f} m / "
                f"{correction.get('yaw_jump_deg', 0):.3f}°"
            )
            self.sample_value.setText(
                f"recv/proc={correction.get('frames_received', 0)}/"
                f"{correction.get('frames_processed', 0)}  "
                f"Tag解码次数={correction.get('detections', 0)}  "
                f"accept/reject={correction.get('samples', 0)}/"
                f"{correction.get('rejected', 0)}"
            )
            self.performance_value.setText(
                f"{correction.get('processing_rate_hz', 0):.2f} Hz / "
                f"{correction.get('processing_time_ms', 0):.1f} ms · "
                f"{correction.get('odom_time_source', '—')}"
            )
            if correction.get("candidate_stale"):
                candidate_text = "已过期 · " + candidate_text
            elif not (correction.get("candidate_saved") or correction.get("candidate_valid")
                      or correction.get("candidate_stage")):
                candidate_text = "暂无候选"
                delta_text = "—"
            self.candidate_value.setText(candidate_text)
            self.delta_value.setText(delta_text)
            self.quality_value.setText(
                quality_text if correction.get("samples") or keyframes else "暂无样本"
            )
            self.registration_value.setText(
                registration_text if int(correction.get("baseline_tag_a", -1)) >= 0 else "暂无基线"
            )
            state = correction.get("application_state", "none")
            availability = "可应用" if correction.get("can_apply") else "不可应用 / 需复查"
            if state == "unknown":
                availability = "应用结果未知，等待对账"
            elif correction.get("candidate_stale"):
                availability = "候选已过期"
            reason = correction.get("apply_reason", "")
            self.apply_state_value.setText(
                f"{state} · {availability}" + (f" · {reason}" if reason else "")
            )
        else:
            self.correction_state.setText("correction_service 状态不可用/过期")
            self.service_notice.setText("正在等待修正服务状态。")
            self.next_button.setText("开始后续校准")
            for label in (self.window_summary, self.window_tags, self.candidate_value,
                          self.delta_value, self.apply_state_value, self.window_revisions,
                          self.keyframe_values, self.quality_value, self.registration_value,
                          self.sample_value, self.performance_value):
                label.setText("不可用/过期")

        if extnav_fresh:
            self.extnav_state.setText(
                f"Odin={'可用' if extnav.get('odin_available') else '不可用'} · "
                f"correction={'有效' if extnav.get('valid') else 'identity'} · "
                f"API {extnav.get('interface_version', '—')}"
            )
            self.extnav_value.setText(
                f"x={extnav.get('x_m', 0):+.4f} m  "
                f"y={extnav.get('y_m', 0):+.4f} m  "
                f"yaw={extnav.get('yaw_deg', 0):+.3f}°"
            )
            self.session_value.setText(
                f"{extnav.get('session', '—')} / r{extnav.get('revision', 0)} "
                f"reset={extnav.get('reset_counter', 0)}"
            )
            lever = extnav.get("lever_arm_m", (0.0, 0.0, 0.0))
            if extnav.get("final_sample_available"):
                final_sample = (
                    f"sample={extnav.get('final_sample_reference_mode', '—')} "
                    f"({'valid' if extnav.get('final_sample_valid') else 'identity'}) "
                    f"r{extnav.get('final_sample_revision', 0)} "
                    f"session={extnav.get('final_sample_session', '—')}"
                )
            else:
                final_sample = "sample=waiting fresh raw"
            self.final_sample.setText(
                f"{extnav.get('final_sample_reference_mode', '—')} · "
                f"{'修正有效' if extnav.get('final_sample_valid') else 'identity'} · "
                f"r{extnav.get('final_sample_revision', 0)}"
                if extnav.get("final_sample_available") else "等待新鲜原始样本"
            )
            self.reference_value.setText(
                f"active={extnav.get('reference_mode', '—')} / "
                f"b=({lever[0]:+.3f},{lever[1]:+.3f},{lever[2]:+.3f}) m / "
                f"{final_sample}"
            )
            event = str(extnav.get("last_event", "—"))
            error = str(extnav.get("last_error", ""))
            self.extnav_event.setText(f"{event} · {error}" if error else event)
        else:
            self.extnav_state.setText("extnav correction 状态不可用/过期")
            for label in (self.extnav_value, self.extnav_event, self.session_value,
                          self.reference_value, self.final_sample):
                label.setText("不可用/过期")

        for row, key in enumerate(("raw", "corrected", "pose_fcu", "final")):
            snapshot = status.get(key, {})
            for column, field in enumerate(("x_m", "y_m", "z_m", "yaw_deg", "age_seconds")):
                if field == "age_seconds" and field in snapshot:
                    text = f"{snapshot[field]:.4f}" + ("" if snapshot.get("fresh") else " · 过期")
                elif snapshot.get("fresh") and field in snapshot:
                    text = f"{snapshot[field]:+.4f}"
                else:
                    text = "—"
                # 原位更新，避免刷新时清除选择或打断复制。
                item = self.pose_table.item(row, column)
                if item.text() != text:
                    item.setText(text)
                    item.setToolTip(text)
        self.raw_pose.setText(self._format_pose(status.get("raw", {})))
        self.corrected_pose.setText(self._format_pose(status.get("corrected", {})))
        self.pose_fcu.setText(self._format_pose(status.get("pose_fcu", {})))
        self.final_pose.setText(self._format_pose(status.get("final", {})))
        result = status.get("result", {})
        if result.get("fresh"):
            self.result_value.setText(
                f"service={result.get('service_instance_id', '—')}\n"
                f"job={result.get('job_id', '—')} · success={result.get('success')} · "
                f"window_saved={result.get('window_saved')} · "
                f"resources_released={result.get('resources_released')} · "
                f"application={result.get('application_state', 'none')} "
                f"(status_confirm={result.get('confirmed_by_status')})\n"
                f"{result.get('outcome', '')} · {result.get('message', '')}\n"
                f"C=({result.get('x_m', 0):+.4f}, {result.get('y_m', 0):+.4f}) m, "
                f"yaw={result.get('yaw_deg', 0):+.3f}° · "
                f"window r{result.get('window_revision', 0)} · "
                f"N={result.get('success_count', 0)}\n"
                f"log={result.get('log_path', '')}"
            )
            self._maybe_offer_deferred_apply(result, correction)
        self._refresh_controls()

    def _maybe_offer_deferred_apply(
        self, result: dict[str, Any], correction: dict[str, Any]
    ) -> None:
        """只为匹配 job 的已保存 dry-run 候选弹出一次逐值应用确认。"""
        if correction.get("automatic_owner"):
            self._deferred_apply_job_id = ""
            return
        if not self._deferred_apply_job_id:
            return
        if str(result.get("job_id", "")) != self._deferred_apply_job_id:
            return
        if not result.get("success") or not result.get("window_saved"):
            self.command_message.setText("dry-run 未保存合格候选，已取消后续应用确认")
            self._deferred_apply_job_id = ""
            return
        candidate_ready = bool(
            correction.get("candidate_saved")
            and correction.get("candidate_valid")
            and int(correction.get("candidate_window_revision", -1))
            == int(result.get("window_revision", -2))
        )
        if not candidate_ready:
            return
        self._deferred_apply_job_id = ""
        QTimer.singleShot(0, self._apply_saved)

    @staticmethod
    def _format_keyframes(keyframes: list[dict[str, Any]]) -> str:
        """逐行显示 P/Q、样本、时间块和绝对公制 sigma。"""
        if not keyframes:
            return "空窗口"
        return "\n".join(
            f"Tag {item.get('tag_id')}: "
            f"P=({item.get('p_x_m', 0):+.3f},{item.get('p_y_m', 0):+.3f}) m, "
            f"Q=({item.get('q_x_m', 0):+.3f},{item.get('q_y_m', 0):+.3f}) m, "
            f"σeff={item.get('sigma_m', 0):.4f} m\n"
            f"samples/blocks={item.get('samples', 0)}/{item.get('blocks', 0)}, "
            f"{item.get('time_source', '—')}"
            for item in keyframes
        )

    @staticmethod
    def _format_pose(snapshot: dict[str, Any]) -> str:
        """格式化一类位姿并显式显示本机接收年龄。"""
        if not snapshot.get("fresh"):
            return (f"过期 · {snapshot['age_seconds']:.2f} s"
                    if "age_seconds" in snapshot else "不可用")
        return (
            f"x={snapshot.get('x_m', 0):+.4f} m  "
            f"y={snapshot.get('y_m', 0):+.4f} m  "
            f"z={snapshot.get('z_m', 0):+.4f} m  "
            f"yaw={snapshot.get('yaw_deg', 0):+.3f}°  "
            f"age={snapshot.get('age_seconds', 0):.2f}s"
        )

    def _refresh_ownership(self) -> None:
        """指示当前实际所有权与请求意图，不将勾选框当作应用事实。"""
        status = self._latest_status.get("correction", {})
        if not status.get("fresh") or not status.get("service_available"):
            text = "未连接"
        elif status.get("interface_version") != INTERFACE_VERSION:
            text = "接口不兼容"
        elif status.get("automatic_owner"):
            text = "自动 · 只读"
        elif status.get("active"):
            text = "手动 · 执行中"
        elif self.apply_checkbox.isChecked():
            text = "手动 · 待确认"
        else:
            text = "手动 · 仅采样"
        self.ownership.setText(text)

    def _refresh_controls(self) -> None:
        """自动期间只读；手动空闲时开放调试，由服务保留原有准入规则。"""
        correction = self._latest_status.get("correction", {})
        correction_ready = bool(
            correction.get("fresh")
            and correction.get("service_available")
            and correction.get("interface_version") == INTERFACE_VERSION
        )
        manual = not bool(correction.get("automatic_owner"))
        active = bool(correction.get("active"))
        unknown = correction.get("application_state") == "unknown"
        # 手动空闲时允许调试全部命令；窗口、Tag 和应用准入由服务解释拒绝原因。
        writable = correction_ready and manual and not active and not self._request_busy
        self.first_button.setEnabled(writable)
        self.next_button.setEnabled(writable)
        self.stop_button.setEnabled(correction_ready and manual and not self._request_busy)
        self.clear_button.setEnabled(writable)
        self.apply_saved_button.setText(
            "重试/对账未知应用" if unknown else "应用当前滑窗结果"
        )
        self.apply_saved_button.setEnabled(writable)
        self.tag_id_input.setEnabled(writable)
        self.window_size_input.setEnabled(writable)
        self.apply_checkbox.setEnabled(writable)
        self._refresh_ownership()
        if not manual:
            self.command_message.setText(f"自动校准独占中：{correction['automatic_owner']}；面板只读")

    def closeEvent(self, event: Any) -> None:
        """关闭本地面板连接，但不把 UI 生命周期当成 stop/clear。"""
        self._timer.stop()
        self.client.close()
        super().closeEvent(event)


def main(args: list[str] | None = None) -> int:
    """作为 ROS console script 启动独立 Qt 事件循环。"""
    import sys

    from PySide6.QtWidgets import QApplication

    application = QApplication(args if args is not None else sys.argv)
    application.setApplicationName(DESKTOP_APPLICATION_NAME)
    application.setApplicationDisplayName(DESKTOP_APPLICATION_NAME)
    application.setStyle("Fusion")
    application.setStyleSheet(PANEL_STYLE_SHEET)
    window = CorrectionPanelWindow()
    window.show()
    return application.exec()


if __name__ == "__main__":
    raise SystemExit(main())
