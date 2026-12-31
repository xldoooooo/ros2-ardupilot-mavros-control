"""嵌入式上位机工作区与独立窗口。使用同一通讯服务，界面只投影实际状态及编辑草稿。"""

from __future__ import annotations

import json

from PySide6.QtCore import QSize, Qt, QTimer
from PySide6.QtGui import QCloseEvent, QColor, QHideEvent, QShowEvent, QTextCursor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QPlainTextEdit,
    QScrollArea,
    QSizePolicy,
    QStackedWidget,
    QTabBar,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..upstream.mapping import UpstreamProtocolError
from ..upstream.models import UpstreamAction
from ..upstream.protocol import command_topic, json_examples, status_topic
from ..upstream.service import UpstreamCommunicationService
from .journal_view import compact_button
from .raw_frame_panel import RawFramePanel, UpstreamStatusLabel
from .theme import COLORS, CONTROL_HEIGHT, CONTROL_RADIUS
from .widgets import set_text_if_changed, set_tooltip_if_changed
from .window_chrome import ShadowWindowChromeMixin


def _readout(name: str) -> QLineEdit:
    """只读值可选择复制。长 URL 保留鼠标横向滚动及完整提示。"""
    field = QLineEdit()
    field.setReadOnly(True)
    field.setAccessibleName(name)
    field.setStyleSheet(f"background: {COLORS['surface_alt']}; border-color: transparent;")
    return field


def _show_value(field: QLineEdit, value: str) -> None:
    if field.text() != value:
        field.setText(value)
        field.setToolTip(value)
        field.setCursorPosition(0)


def _label(text: str, role: str = "mutedLabel") -> QLabel:
    label = QLabel(text)
    label.setObjectName(role)
    label.setTextFormat(Qt.TextFormat.PlainText)
    return label


def _surface() -> QFrame:
    frame = QFrame()
    frame.setObjectName("card")
    return frame


class UpstreamCommunicationPanel(ShadowWindowChromeMixin, QWidget):
    """主窗口嵌入及单独打开共用四个页面，离开页面不会断开通讯。"""

    def __init__(
        self, service: UpstreamCommunicationService, *, embedded: bool = False, simulation: bool = False,
    ) -> None:
        """嵌入时复用主窗装饰，独立运行时按当前屏幕的逻辑可用尺寸初始化。"""
        super().__init__(None, Qt.WindowType.Widget if embedded else Qt.WindowType.Window)
        self._embedded = embedded
        self._simulation = simulation
        self._service = service
        self.setObjectName("upstreamCommunicationPanel")
        self.setWindowTitle("上位机通讯")
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        if not embedded:
            self._configure_window_chrome()
            root.addWidget(self._build_window_title_bar(self.windowTitle()))
            available = self.screen().availableGeometry().size()
            self.resize(QSize(1040, 640).boundedTo(available))
            self.setMinimumSize(QSize(640, 360).boundedTo(available))

        body = QVBoxLayout()
        if not embedded:
            body.setContentsMargins(10, 8, 10, 10)
        body.setSpacing(6)
        root.addLayout(body, 1)
        navigation = QHBoxLayout()
        self.tabs = QTabBar()
        self.tabs.setObjectName("upstreamCommunicationTabs")
        self.tabs.setAccessibleName("上位机通讯页面")
        self.tabs.setExpanding(False)
        self.tabs.setDrawBase(False)
        self.tabs.setUsesScrollButtons(False)
        self.tabs.setElideMode(Qt.TextElideMode.ElideNone)
        navigation.addWidget(self.tabs, 1)
        # 主窗口上位机按钮提示已有当前编号和收发时间。
        if not embedded:
            self.status = UpstreamStatusLabel(service)
            self.status.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
            navigation.addWidget(self.status, 1)
        body.addLayout(navigation)
        self.pages = QStackedWidget()
        self.pages.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Ignored)
        # 两排工具栏下保留可点击的日志内容，矮屏由主窗既有滚动区承接。
        self.pages.setMinimumHeight(4 * CONTROL_HEIGHT)
        for title, page in (
            ("连接配置", self._connection_page()),
            ("指令映射", self._mapping_page()),
            ("原始报文", self._frames_page()),
            ("JSON 格式", self._examples_page()),
        ):
            self.tabs.addTab(title)
            self.pages.addWidget(page)
        self.tabs.currentChanged.connect(self.pages.setCurrentIndex)
        body.addWidget(self.pages, 1)

        self._timer = QTimer(self)
        self._timer.setInterval(200)
        self._timer.timeout.connect(self._poll)
        self._render_json_examples()
        self._poll()
        self._sync_window_chrome()

    def _connection_page(self) -> QWidget:
        """生效连接和编辑预览按字段并排，对照同一组主题和编号。"""
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        page = QWidget()
        scroll.setWidget(page)
        cards = QHBoxLayout(page)
        cards.setSpacing(8)
        cards.setContentsMargins(0, 0, 0, 0)
        settings = _surface()
        cards.addWidget(settings, 3)
        box = QVBoxLayout(settings)
        box.setContentsMargins(12, 8, 12, 8)
        box.setSpacing(5)
        head = QHBoxLayout()
        head.addWidget(_label("WebSocket", "cardTitle"))
        self.connection_state = _label("", "upstreamConnectionState")
        self._state_tone = ""
        head.addWidget(self.connection_state)
        self.connection_detail = _label("")
        self.connection_detail.setWordWrap(True)
        self.connection_detail.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        head.addWidget(self.connection_detail, 1)
        self.disconnect_button = compact_button("断开")
        self.disconnect_button.setObjectName("upstreamDisconnectButton")
        self.disconnect_button.clicked.connect(self._service.disconnect)
        self.restart_button = compact_button("重启连接")
        self.restart_button.setObjectName("upstreamRestartButton")
        self.restart_button.clicked.connect(lambda: self._apply_connection(restart=True))
        self.connect_button = compact_button("连接")
        self.connect_button.setObjectName("upstreamConnectButton")
        self.connect_button.setProperty("role", "primary")
        self.connect_button.clicked.connect(lambda: self._apply_connection(restart=False))
        if self._simulation:
            self.disconnect_button.clicked.connect(self._poll)
            self.temporary_button = compact_button("临时连接")
            self.temporary_button.setObjectName("upstreamTemporaryButton")
            self.temporary_button.setToolTip(
                "仅连接本机回环测试站一次，不保存输入。断开后恢复原站点。"
                "临时站待发结果仅在本进程内保留，再次临时连接同址同编号可补发。"
            )
            self.temporary_button.clicked.connect(lambda: self._apply_connection(restart=False, temporary=True))
            head.addWidget(self.temporary_button)
        for button in (self.disconnect_button, self.restart_button, self.connect_button):
            head.addWidget(button)
        box.addLayout(head)
        self.configuration_notice = _label("")
        self.configuration_notice.setWordWrap(True)
        self.configuration_notice.setStyleSheet(f"color: {COLORS['danger']};")
        self.configuration_notice.hide()
        box.addWidget(self.configuration_notice)
        if self._simulation:
            url, client_no = self._service.station_inputs()
        else:
            snapshot = self._service.snapshot()
            url, client_no = snapshot.url, snapshot.client_no
        self.url_input = QLineEdit(url)
        self.url_input.setObjectName("upstreamUrlInput")
        self.url_input.setAccessibleName("待应用的 WebSocket 地址")
        self.url_input.setPlaceholderText("ws://主机:端口/路径")
        self.client_no_input = QLineEdit(client_no)
        self.client_no_input.setObjectName("upstreamClientNoInput")
        self.client_no_input.setAccessibleName("待应用的无人机编号")
        self.client_no_input.setPlaceholderText("无人机编号")
        # 运行时快照可能来自环境变量或上一会话，不能因关闭面板写回偏好。
        self._draft_baseline = self._connection_draft()
        self.active_url = _readout("生效地址")
        self.active_client = _readout("生效编号")
        self.active_command = _readout("生效控制主题")
        self.active_status = _readout("生效状态主题")
        self.command_topic_label = _readout("预览控制主题")
        self.status_topic_label = _readout("预览状态主题")
        grid = QGridLayout()
        grid.setVerticalSpacing(7)
        grid.setHorizontalSpacing(10)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 1)
        grid.addWidget(_label("当前生效", "cardTitle"), 0, 1)
        self.pending_label = _label("", "cardTitle")
        grid.addWidget(self.pending_label, 0, 2)
        for row, (title, applied, draft) in enumerate((
            ("地址", self.active_url, self.url_input),
            ("无人机编号", self.active_client, self.client_no_input),
            ("控制主题", self.active_command, self.command_topic_label),
            ("状态主题", self.active_status, self.status_topic_label),
        ), start=1):
            grid.addWidget(_label(title), row, 0)
            grid.addWidget(applied, row, 1)
            grid.addWidget(draft, row, 2)
        box.addLayout(grid)
        exit_hint = ("切页保持通讯，关闭面板时保存修改过的有效输入。"
                     if self._embedded else "关闭本窗保持通讯，并保存修改过的有效输入。")
        help_text = _label(f"点击「连接」或「重启连接」应用输入。{exit_hint}")
        help_text.setWordWrap(True)
        box.addWidget(help_text)
        box.addStretch()
        self.url_input.textChanged.connect(self._draft_changed)
        self.client_no_input.textChanged.connect(self._draft_changed)
        self.client_no_input.textChanged.connect(self._render_json_examples)
        self.summary = self._mapping_summary()
        cards.addWidget(self.summary, 1)
        return scroll

    def _mapping_summary(self) -> QFrame:
        """速查卡按实际动作标明紧急降落，完整语义从相同映射表读取。"""
        labels = {
            UpstreamAction.TAKEOFF: "起飞",
            UpstreamAction.STAGE_WAYPOINTS: "替换活动航点",
            UpstreamAction.EXECUTE_WAYPOINTS: "起飞 · 巡检 · 降落",
            UpstreamAction.LAND: "降落",
            UpstreamAction.EMERGENCY_LAND: "原地降落",
        }
        card = _surface()
        layout = QVBoxLayout(card)
        layout.setContentsMargins(12, 8, 12, 8)
        layout.setSpacing(5)
        top = QHBoxLayout()
        top.addWidget(_label("指令速查", "cardTitle"))
        top.addStretch()
        details = compact_button("查看映射  ›")
        details.clicked.connect(lambda: self.tabs.setCurrentIndex(1))
        top.addWidget(details)
        layout.addLayout(top)
        rows = QGridLayout()
        rows.setVerticalSpacing(10)
        rows.setHorizontalSpacing(12)
        rows.setColumnStretch(1, 1)
        for row, item in enumerate(self._service.command_mappings):
            rows.addWidget(_label(item.command_no), row, 0)
            rows.addWidget(_label(item.label, "commandName"), row, 1)
            action = _label(labels.get(item.action, item.action.value), "commandEffect")
            action.setToolTip(item.local_effect)
            if item.action == UpstreamAction.EMERGENCY_LAND:
                action.setStyleSheet(f"color: {COLORS['warning']}; font-weight: 600;")
            rows.addWidget(action, row, 2, Qt.AlignmentFlag.AlignRight)
        layout.addLayout(rows)
        note = _label("ACK 仅确认收到。未启动仿真且未连接实机时，地面站拒绝执行。")
        note.setWordWrap(True)
        layout.addWidget(note)
        layout.addStretch()
        return card

    def _connection_draft(self) -> tuple[str, str]:
        return self.url_input.text().strip(), self.client_no_input.text().strip()

    def _draft_changed(self) -> None:
        """错误只随输入修改或再次提交消除，不受轮询覆盖。"""
        self.configuration_notice.hide()
        self._update_pending()

    def _update_pending(self) -> None:
        changed = self._connection_draft() != (self.active_url.text(), self.active_client.text())
        if set_text_if_changed(self.pending_label, "编辑预览 · 未生效" if changed else "编辑预览"):
            self.pending_label.setStyleSheet(f"color: {COLORS['warning']};" if changed else "")

    def _mapping_page(self) -> QWidget:
        """逐行展示业务名称、本地动作和实际效果。"""
        tab = _surface()
        layout = QVBoxLayout(tab)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(6)
        self.mapping_table = QTableWidget(0, 4)
        self.mapping_table.setObjectName("upstreamCommandMappingTable")
        self.mapping_table.setStyleSheet("QTableWidget::item { padding: 0 6px; }")
        self.mapping_table.setHorizontalHeaderLabels(("编号", "上位机命令", "本地动作", "实际效果"))
        self.mapping_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.mapping_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.mapping_table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.mapping_table.setRowCount(len(self._service.command_mappings))
        self.mapping_table.verticalHeader().hide()
        self.mapping_table.verticalHeader().setMinimumSectionSize(30)
        self.mapping_table.verticalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.mapping_table.setShowGrid(False)
        self.mapping_table.setAlternatingRowColors(True)
        for row, item in enumerate(self._service.command_mappings):
            values = (item.command_no, item.label, item.action.value, item.local_effect)
            for col, value in enumerate(values):
                cell = QTableWidgetItem(value)
                cell.setToolTip(value)
                if col == 0:
                    cell.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    cell.setForeground(QColor(COLORS["accent"]))
                elif col == 3 and item.action == UpstreamAction.EMERGENCY_LAND:
                    cell.setForeground(QColor(COLORS["warning"]))
                self.mapping_table.setItem(row, col, cell)
        header = self.mapping_table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.mapping_table, 1)
        note = _label("forwardAngle 使用度。cameraAngle 校验后忽略，photoNo 保留为生产环境照片标识。")
        note.setWordWrap(True)
        layout.addWidget(note)
        return tab

    def _frames_page(self) -> QWidget:
        """原始帧视图独立于底部日志，二者只共享有界帧缓冲。"""
        self.frames = RawFramePanel(self._service.journal, auto_poll=False)
        self.raw_log = self.frames.raw_log
        self.raw_search_input = self.frames.raw_search_input
        self.raw_search_button = self.frames.raw_search_button
        self.clear_raw_button = self.frames.clear_raw_button
        return self.frames

    def _examples_page(self) -> QWidget:
        """按协议类型定位完整样例。保留连续全文，支持任意选区复制。"""
        tab = _surface()
        layout = QHBoxLayout(tab)
        layout.setContentsMargins(8, 8, 8, 8)
        self.example_index = QListWidget()
        self.example_index.setAccessibleName("JSON 示例目录")
        self.example_index.setFixedWidth(210)
        self.example_index.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.example_index.setSpacing(3)
        self.example_index.setFrameShape(QFrame.Shape.NoFrame)
        self.example_index.setStyleSheet(
            f"QListWidget::item {{ min-height: {CONTROL_HEIGHT}px; padding: 0 6px;"
            f" border-radius: {CONTROL_RADIUS}px; }}"
            f"QListWidget::item:hover {{ background: {COLORS['surface_alt']}; }}"
            f"QListWidget::item:selected {{ color: {COLORS['accent']}; background: {COLORS['accent_soft']}; }}"
        )
        self.example_index.currentRowChanged.connect(self._jump_example)
        layout.addWidget(self.example_index)
        self.json_text = QPlainTextEdit()
        self.json_text.setObjectName("upstreamJsonExamples")
        self.json_text.setStyleSheet(
            f"QPlainTextEdit {{ background: {COLORS['surface_alt']}; border: 1px solid {COLORS['border']};"
            f" border-radius: {CONTROL_RADIUS}px; padding: 4px; }}"
        )
        self.json_text.setReadOnly(True)
        self.json_text.setAccessibleName("协议说明与完整 JSON 示例")
        layout.addWidget(self.json_text, 1)
        return tab

    def _jump_example(self, row: int) -> None:
        if row < 0:
            return
        block = self.json_text.document().findBlockByNumber(self._example_blocks[row])
        self.json_text.setTextCursor(QTextCursor(block))
        self.json_text.verticalScrollBar().setValue(block.firstLineNumber())

    def _apply_connection(self, *, restart: bool, temporary: bool = False) -> None:
        """原服务负责参数校验和连接生命周期，草稿不改变生效标识。"""
        draft = self._connection_draft()
        if temporary:
            apply = self._service.connect_temporary
            # 被拒绝的临时地址也不能在关闭面板时自动保存。
            self.url_input.setText(self._draft_baseline[0])
            self.client_no_input.setText(self._draft_baseline[1])
        else:
            apply = self._service.restart if restart else self._service.connect
        try:
            apply(*draft)
        except (TypeError, ValueError) as exc:
            self.configuration_notice.setText(f"配置无效 · {exc}")
            self.configuration_notice.show()
        else:
            if not temporary:
                self._draft_baseline = draft
            self.configuration_notice.hide()
            self._poll()

    def resizeEvent(self, event) -> None:
        """窄屏仍可在指令映射页看完整六项，避免速查卡挤压输入。"""
        super().resizeEvent(event)
        if hasattr(self, "summary"):
            self.summary.setVisible(self.width() >= 900)
        if not self._embedded and hasattr(self, "status"):
            self.status.setVisible(self.width() >= 735)

    def _poll(self) -> None:
        """增量刷新连接状态和原始帧，不跨线程共享 Qt 控件。"""
        snapshot = self._service.snapshot()
        tone = "success" if snapshot.connected else "warning" if snapshot.desired_connected else "muted"
        if self._state_tone != tone:
            self._state_tone = tone
            bg = COLORS["inactive"] if tone == "muted" else COLORS[tone + "_soft"]
            self.connection_state.setStyleSheet(
                f"background: {bg}; color: {COLORS[tone]}; border-radius: {CONTROL_RADIUS}px;"
                "padding: 2px 8px; font-weight: 600;"
            )
        set_text_if_changed(self.connection_state, snapshot.state)
        set_text_if_changed(self.connection_detail, snapshot.detail)
        set_tooltip_if_changed(self.connection_detail, snapshot.detail)
        self.disconnect_button.setEnabled(snapshot.desired_connected or snapshot.connected)
        if self._simulation:
            self.temporary_button.setEnabled(not (snapshot.desired_connected or snapshot.connected))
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
        self.example_index.clear()
        self._example_blocks = [0]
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
            "08: 仅巡检航点全部完成时发送，须已落地并完成录像交付。返航不发送。",
            "0D: 巡检任务未完成，data.reason 仅含简短原因。详情见地面站日志。",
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
            "巡检落地后，08 等待成品录像。videoPath 为成品路径，JPGPath 为目录。",
            "录像交付失败或超时发送 0D。每轮只产生一个终态，重试请重新下发 02。",
            "07、08、09、0D 支持同地址、同编号重连后补发，发出不等于业务确认。",
            "未实现通过这六个命令直接控制云台、FTP 或 RTSP。媒体交付由独立服务处理。",
        ]
        self.example_index.addItem("配置与状态说明")
        for title, payload in examples:
            self.example_index.addItem(title.replace("（BROADCAST）", "").replace("（PUBLISH）", ""))
            self.example_index.item(self.example_index.count() - 1).setToolTip(title)
            self._example_blocks.append(len(sections) + 1)
            sections.extend(("", title, *json.dumps(payload, ensure_ascii=False, indent=2).split("\n")))
        self.json_text.setPlainText("\n".join(sections))
        self.example_index.setCurrentRow(0)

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
        """只保存尚未应用的有效改动，不断开现有会话。"""
        draft = self._connection_draft()
        if draft != self._draft_baseline:
            try:
                self._service.save_configuration(*draft)
            except (TypeError, ValueError):
                pass
            else:
                self._draft_baseline = draft
        super().closeEvent(event)
