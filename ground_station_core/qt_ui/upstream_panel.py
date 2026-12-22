"""上位机 WebSocket 配置、映射、原始报文与 JSON 说明面板。"""

from __future__ import annotations

import json

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QCloseEvent, QHideEvent, QShowEvent
from PySide6.QtWidgets import (
    QAbstractItemView,
    QFormLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..upstream.mapping import UpstreamProtocolError
from ..upstream.protocol import command_topic, json_examples, status_topic
from ..upstream.service import UpstreamCommunicationService
from .raw_frame_panel import RawFramePanel, UpstreamStatusLabel
from .theme import COLORS
from .widgets import Card, set_text_if_changed
from .window_chrome import ShadowWindowChromeMixin


def _readout() -> QLineEdit:
    """在线值和预览值都可完整选取、复制，超长主题不会撑宽窗口。"""
    field = QLineEdit()
    field.setReadOnly(True)
    field.setStyleSheet(f"background: {COLORS['surface_alt']}; border: none;")
    return field


def _show_value(field: QLineEdit, value: str) -> None:
    if field.text() != value:
        field.setText(value)
        field.setToolTip(value)
        field.setCursorPosition(0)


class UpstreamCommunicationPanel(ShadowWindowChromeMixin, QWidget):
    """独立管理上位机通讯服务；关闭窗口不会关闭连接或地面站。"""

    def __init__(
        self,
        service: UpstreamCommunicationService,
    ) -> None:
        """从服务快照构建可最小化、无主窗口置顶关系的顶层面板。"""
        # QDialog(parent) 会成为主窗口的 transient child：窗口管理器通常强制
        # 它位于主窗口上方，而且默认不提供有效的最小化窗口提示。此处使用
        # 无父级的普通顶层窗口，让系统原生管理层级与最小化行为。
        super().__init__(None, Qt.WindowType.Window)
        self._service = service
        self.setWindowTitle("上位机通讯面板")
        self.setObjectName("upstreamCommunicationPanel")
        self._configure_window_chrome()
        self.resize(980, 720)
        self.setMinimumSize(760, 560)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addWidget(self._build_window_title_bar(self.windowTitle()))

        body = QWidget()
        body.setObjectName("subpanelWindowBody")
        body_layout = QVBoxLayout(body)
        body_layout.setContentsMargins(14, 12, 14, 14)
        body_layout.setSpacing(10)
        self.status = UpstreamStatusLabel(service)
        body_layout.addWidget(self.status)
        self.tabs = QTabWidget()
        self.tabs.setObjectName("upstreamCommunicationTabs")
        self.tabs.addTab(self._build_connection_tab(), "连接配置")
        self.tabs.addTab(self._build_mapping_tab(), "指令映射")
        self.tabs.addTab(self._build_raw_log_tab(), "原始报文")
        self.tabs.addTab(self._build_json_tab(), "JSON 格式")
        body_layout.addWidget(self.tabs, 1)
        root.addWidget(body, 1)

        self._render_json_examples()
        self._timer = QTimer(self)
        self._timer.setInterval(200)
        self._timer.timeout.connect(self._poll)
        self._poll()
        self._sync_window_chrome()

    def _build_connection_tab(self) -> QWidget:
        """创建 URL、无人机编号、主题和独立生命周期操作。"""
        tab = QScrollArea()
        tab.setWidgetResizable(True)
        body = QWidget()
        tab.setWidget(body)
        layout = QVBoxLayout(body)
        layout.setContentsMargins(0, 9, 0, 0)
        cards = QHBoxLayout()
        active = Card("当前连接")
        edit = Card("连接设置")
        cards.addWidget(active, 1)
        cards.addWidget(edit, 1)
        layout.addLayout(cards)

        self.connection_state = QLabel("--")
        self.connection_state.setObjectName("upstreamConnectionState")
        self.connection_state.setTextFormat(Qt.TextFormat.PlainText)
        active.title_row.addWidget(self.connection_state)
        self.connection_detail = QLabel()
        self.connection_detail.setTextFormat(Qt.TextFormat.PlainText)
        self.connection_detail.setWordWrap(True)
        self.connection_detail.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.active_url = _readout()
        self.active_client = _readout()
        self.active_command = _readout()
        self.active_status = _readout()
        details = QFormLayout()
        details.addRow("地址", self.active_url)
        details.addRow("编号", self.active_client)
        details.addRow("控制主题", self.active_command)
        details.addRow("状态主题", self.active_status)
        active.content_layout.addLayout(details)
        active.content_layout.addWidget(self.connection_detail)
        active.content_layout.addStretch()
        self.disconnect_button = QPushButton("断开")
        self.disconnect_button.setObjectName("upstreamDisconnectButton")
        self.disconnect_button.clicked.connect(self._service.disconnect)
        active.content_layout.addWidget(self.disconnect_button, 0, Qt.AlignmentFlag.AlignRight)

        snapshot = self._service.snapshot()
        self.url_input = QLineEdit(snapshot.url)
        self.url_input.setObjectName("upstreamUrlInput")
        self.url_input.setPlaceholderText("ws://192.168.80.84:8501/s12-websocket/ws")
        self.client_no_input = QLineEdit(snapshot.client_no)
        self.client_no_input.setObjectName("upstreamClientNoInput")
        self.client_no_input.setPlaceholderText("UAV01001")
        self.command_topic_label = _readout()
        self.status_topic_label = _readout()
        form = QFormLayout()
        form.addRow("WS 地址", self.url_input)
        form.addRow("无人机编号", self.client_no_input)
        form.addRow("控制预览", self.command_topic_label)
        form.addRow("状态预览", self.status_topic_label)
        edit.content_layout.addLayout(form)
        self.pending_label = QLabel()
        self.pending_label.setObjectName("mutedLabel")
        self.pending_label.setWordWrap(True)
        edit.content_layout.addWidget(self.pending_label)
        self.configuration_notice = QLabel()
        self.configuration_notice.setWordWrap(True)
        self.configuration_notice.setTextFormat(Qt.TextFormat.PlainText)
        self.configuration_notice.setStyleSheet(f"color: {COLORS['danger']};")
        self.configuration_notice.hide()
        edit.content_layout.addWidget(self.configuration_notice)
        edit.content_layout.addStretch()

        buttons = QHBoxLayout()
        self.connect_button = QPushButton("连接")
        self.connect_button.setObjectName("upstreamConnectButton")
        self.connect_button.setProperty("role", "primary")
        self.restart_button = QPushButton("重启连接")
        self.restart_button.setObjectName("upstreamRestartButton")
        self.connect_button.clicked.connect(self._connect)
        self.restart_button.clicked.connect(self._restart)
        buttons.addStretch()
        buttons.addWidget(self.restart_button)
        buttons.addWidget(self.connect_button)
        edit.content_layout.addLayout(buttons)

        note = QLabel(
            "此连接与仿真、实机会话相互独立。没有活动飞行环境时，地面站确认接收后会拒绝执行。"
            "关闭本面板会保存有效输入供下次启动使用，现有连接保持不变。"
        )
        note.setObjectName("mutedLabel")
        note.setWordWrap(True)
        layout.addWidget(note)
        layout.addStretch(1)
        self.url_input.textChanged.connect(self._draft_changed)
        self.client_no_input.textChanged.connect(self._draft_changed)
        self.client_no_input.textChanged.connect(self._render_json_examples)
        return tab

    def _draft_changed(self) -> None:
        """错误只随输入修改或再次提交消除，不受轮询覆盖。"""
        self.configuration_notice.hide()
        self._update_pending()

    def _update_pending(self) -> None:
        changed = (self.url_input.text().strip() != self.active_url.text()
                   or self.client_no_input.text().strip() != self.active_client.text())
        set_text_if_changed(
            self.pending_label,
            "输入尚未生效，连接或重启后应用。" if changed else "输入与当前配置一致。",
        )

    def _build_mapping_tab(self) -> QWidget:
        """直接展示独立映射文件，避免 UI 复制另一份业务关系。"""
        tab = QWidget()
        layout = QVBoxLayout(tab)
        self.mapping_table = QTableWidget(0, 4)
        self.mapping_table.setObjectName("upstreamCommandMappingTable")
        self.mapping_table.setHorizontalHeaderLabels(
            ("命令编号", "上位机命令", "本地动作", "实际效果")
        )
        self.mapping_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.mapping_table.setSelectionBehavior(
            QAbstractItemView.SelectionBehavior.SelectRows
        )
        mappings = self._service.command_mappings
        self.mapping_table.setRowCount(len(mappings))
        for row, mapping in enumerate(mappings):
            for column, text in enumerate(
                (
                    mapping.command_no,
                    mapping.label,
                    mapping.action.value,
                    mapping.local_effect,
                )
            ):
                self.mapping_table.setItem(row, column, QTableWidgetItem(text))
        header = self.mapping_table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        self.mapping_table.verticalHeader().hide()
        self.mapping_table.verticalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.mapping_table.verticalHeader().setMinimumSectionSize(42)
        self.mapping_table.setAlternatingRowColors(True)
        layout.addWidget(self.mapping_table)
        note = QLabel(
            "forwardAngle 使用度。cameraAngle 校验后忽略，photoNo 保留为生产环境照片标识。"
        )
        note.setObjectName("mutedLabel")
        note.setWordWrap(True)
        layout.addWidget(note)
        return tab

    def _build_raw_log_tab(self) -> QWidget:
        """创建与地面站维护日志完全分离的原始帧查看器。"""
        self.frames = RawFramePanel(self._service.journal, auto_poll=False)
        self.raw_log = self.frames.raw_log
        self.raw_search_input = self.frames.raw_search_input
        self.raw_search_button = self.frames.raw_search_button
        self.clear_raw_button = self.frames.clear_raw_button
        return self.frames

    def _build_json_tab(self) -> QWidget:
        """展示主题、单位、阈值、未实现项和可复制 JSON。"""
        tab = QWidget()
        layout = QVBoxLayout(tab)
        self.json_text = QPlainTextEdit()
        self.json_text.setObjectName("upstreamJsonExamples")
        self.json_text.setReadOnly(True)
        self.json_text.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        layout.addWidget(self.json_text)
        return tab

    def _connect(self) -> None:
        """校验当前输入并请求服务连接，不阻塞 Qt 事件循环。"""
        try:
            self._service.connect(
                self.url_input.text().strip(), self.client_no_input.text().strip()
            )
        except (TypeError, ValueError, UpstreamProtocolError) as exc:
            self.configuration_notice.setText(f"配置无效 · {exc}")
            self.configuration_notice.show()
        else:
            self.configuration_notice.hide()
            self._poll()

    def _restart(self) -> None:
        """校验当前输入并重建 WebSocket 会话。"""
        try:
            self._service.restart(
                self.url_input.text().strip(), self.client_no_input.text().strip()
            )
        except (TypeError, ValueError, UpstreamProtocolError) as exc:
            self.configuration_notice.setText(f"配置无效 · {exc}")
            self.configuration_notice.show()
        else:
            self.configuration_notice.hide()
            self._poll()

    def _poll(self) -> None:
        """增量刷新连接状态和原始帧，不跨线程共享 Qt 控件。"""
        snapshot = self._service.snapshot()
        set_text_if_changed(self.connection_state, snapshot.state)
        set_text_if_changed(self.connection_detail, snapshot.detail)
        self.disconnect_button.setEnabled(snapshot.desired_connected or snapshot.connected)
        _show_value(self.active_url, snapshot.url)
        _show_value(self.active_client, snapshot.client_no)
        try:
            control, report = command_topic(snapshot.client_no), status_topic(snapshot.client_no)
        except UpstreamProtocolError:
            control = report = "--"
        _show_value(self.active_command, control)
        _show_value(self.active_status, report)
        self._update_pending()
        self.frames.poll()

    def _render_json_examples(self) -> None:
        """随无人机编号更新主题和完整 JSON 示例。"""
        client_no = self.client_no_input.text().strip()
        try:
            control_topic = command_topic(client_no)
            report_topic = status_topic(client_no)
            examples = json_examples(client_no)
        except UpstreamProtocolError:
            _show_value(self.command_topic_label, "--")
            _show_value(self.status_topic_label, "--")
            self.json_text.setPlainText("请输入合法的非空无人机编号。")
            return
        _show_value(self.command_topic_label, control_topic)
        _show_value(self.status_topic_label, report_topic)
        sections = [
            "配置说明",
            f"控制主题: {control_topic}",
            f"状态主题: {report_topic}",
            "0A: 仿真发送 0~100 百分比；实机发送电压 V",
            "03: 起飞至设定高度 → 巡检航点 → 末点降落",
            *(f"命令 {item.command_no} · {item.label} → {item.local_effect}"
              for item in self._service.command_mappings),
            "命令 ACK 只确认收到。执行、拒绝、取消及终态见地面站事件日志。",
            "命令 05 与状态 05 含义不同。状态 05 是返航状态上报。",
            "02: XYZ 使用米，forwardAngle 使用度，cameraAngle 校验后忽略，保留 photoNo。",
            "09: 巡检图片就绪后上报原点号 pointNo 和图片路径 pointPic。",
            "08: 仅巡检航点全部完成时发送；返航航点不发送",
            (
                "0C: WebSocket 在线时上报低电量；在线仿真触发返航降落，"
                "在线实机当前只提示地面站（TODO），断线不触发动作"
            ),
            (
                "01: 可起飞或组合降落后，仅在 "
                f"|X|<{self._service.standby_policy.x_tolerance_meters:.2f} m、"
                f"|Y|<{self._service.standby_policy.y_tolerance_meters:.2f} m、"
                f"|Z|<{self._service.standby_policy.z_tolerance_meters:.2f} m 时发送"
            ),
            (
                "巡检降落后 01 延时: "
                f"{self._service.standby_policy.inspection_delay_seconds:.1f} s"
            ),
            (
                "无人机异常: WebSocket 在线仿真执行返航降落；在线实机当前只提示"
                "地面站（TODO），断线不触发动作"
            ),
            "巡检落地后，08 等待成品录像及点位回报。videoPath 为成品路径，JPGPath 为目录。",
            "交付失败或超时时路径可为空。08 冻结后不随重建更新。",
            "07、08、09 支持同地址、同编号重连后的内存补发，发出不等于业务确认。",
            "未实现通过这六个命令直接控制云台、FTP 或 RTSP。媒体交付由独立服务处理。",
        ]
        for title, payload in examples:
            sections.extend(
                ("", title, json.dumps(payload, ensure_ascii=False, indent=2))
            )
        self.json_text.setPlainText("\n".join(sections))

    def showEvent(self, event: QShowEvent) -> None:
        """恢复可见时补齐最新报文，后台连接始终由原服务维护。"""
        super().showEvent(event)
        self._poll()
        self._timer.start()

    def hideEvent(self, event: QHideEvent) -> None:
        """隐藏或最小化仅停止不可见的控件刷新，不停止通讯。"""
        self._timer.stop()
        super().hideEvent(event)

    def closeEvent(self, event: QCloseEvent) -> None:
        """关闭面板时保存最后有效输入，不断开现有会话。"""
        try:
            self._service.save_configuration(
                self.url_input.text().strip(),
                self.client_no_input.text().strip(),
            )
        except (TypeError, ValueError, UpstreamProtocolError):
            pass
        super().closeEvent(event)
