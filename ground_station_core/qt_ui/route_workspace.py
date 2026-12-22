"""主窗航线工作区。活动列表、业务快照和手动操纵共享一个只读预览。"""

from __future__ import annotations

from datetime import datetime

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QButtonGroup,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSplitter,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from ..models import FlightMode, VehicleSnapshot
from ..upstream.route_adapter import AdaptedRoute
from .route_preview import RoutePreview
from .route_table import RouteTable
from .waypoint_panel import WaypointPanel
from .widgets import Card, ElidedLabel, set_text_if_changed, set_tooltip_if_changed


class _Comparison(Card):
    """显示同一次 02 的原始或适配记录，不持有任何任务写入口。"""

    # 表头、三行数据、来源与两行业务说明的常规布局高度。
    _SHORT_HEIGHT = 260

    def __init__(self, title: str) -> None:
        super().__init__(title)
        self.setMinimumHeight(96)
        self._short = False
        self.route: AdaptedRoute | None = None
        self.origin = ElidedLabel()
        self.origin.setWordWrap(True)
        self.origin.setObjectName("mutedLabel")
        self.content_layout.addWidget(self.origin)
        self.table = RouteTable()
        self.table.setAccessibleName(title)
        self.content_layout.addWidget(self.table, 1)
        self.mapping = ElidedLabel()
        self.mapping.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.mapping.setWordWrap(True)
        self.content_layout.addWidget(self.mapping)
        self.table.itemSelectionChanged.connect(self._show_identity)

    def resizeEvent(self, event):
        """短屏保留接收来源和选中点业务映射，把滚动范围限定在表格内。"""
        super().resizeEvent(event)
        short = event.size().height() < self._SHORT_HEIGHT
        if self._short == short:
            return
        self._short = short
        self.title_label.setVisible(not short)
        margins = (5, 1, 5, 1) if short else (16, 14, 16, 16)
        self.layout().setContentsMargins(*margins)
        self.layout().setSpacing(0 if short else 10)
        self.content_layout.setSpacing(2 if short else 9)
        self.table.setMinimumHeight(60 if short else 112)
        self.table.set_dense(short)
        self.origin.setWordWrap(not short)
        self.mapping.setWordWrap(not short)
        self._show_identity()

    def load(self, route: AdaptedRoute, received: str) -> None:
        self.route = route
        self.origin.setText(f"{received} 接收  ·  {route.name}  ·  只读核对，上传与导出使用活动列表")
        self.origin.setToolTip(self.origin.text())
        self.table.populate(route.waypoints)
        self._show_identity()

    def identity(self, row: int) -> str:
        """区分表序、业务编号和适配插入的纯校准点。"""
        if self.route is None or not 0 <= row < len(self.route.waypoints):
            return ""
        index = self.route.point_indexes[row]
        if index == 0:
            return "本地插入 · 无业务点号及照片映射"
        return f"业务 index {index}  ·  photoNo {self.route.photo_nos[row] or '未知'}"

    def _show_identity(self) -> None:
        row = self.table.currentRow()
        if row >= 0:
            identity = f"点 {row + 1}  ·  {self.identity(row)}"
            detail = f"{identity}\n{self.table.item(row, 9).toolTip()}"
            self.mapping.setText(identity if self._short else detail)
            self.mapping.setToolTip(detail)


def _scroll(widget: QWidget, name: str) -> QScrollArea:
    """小窗口保留所有控件的滚动入口，不通过重新挂接改变焦点。"""
    scroll = QScrollArea()
    scroll.setObjectName(name)
    scroll.setFrameShape(QFrame.Shape.NoFrame)
    scroll.setWidgetResizable(True)
    scroll.setWidget(widget)
    return scroll


class RouteWorkspace(QWidget):
    """工作区切页仅改变显示，业务适配、策略和执行仍由原入口管理。"""

    def __init__(self, panel: WaypointPanel, manual: QWidget, manual_card: Card) -> None:
        super().__init__()
        self.panel = panel
        self.manual_card = manual_card
        self.preview = RoutePreview()
        self.original = _Comparison("02 原始航点 · 只读")
        self.execution = _Comparison("03 执行副本 · 只读")
        self._active_source = 0
        self._fit_execution = False
        self._sent: int | None = None
        self._stacked = False
        self.setMinimumHeight(165)
        self._progress = (0, -1)
        self._tables = (panel.table, self.original.table, self.execution.table)
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(5)
        self.header = QHBoxLayout()
        self.header.setSpacing(4)
        self.summary = ElidedLabel()
        self.summary.setObjectName("missionSummary")
        self.summary.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.summary.setTextFormat(Qt.TextFormat.PlainText)
        self.summary.hide()
        self.header.addWidget(self.summary, 1)
        self.tab_strip = QWidget()
        strip = QHBoxLayout(self.tab_strip)
        strip.setContentsMargins(0, 0, 0, 0)
        strip.setSpacing(3)
        self.tabs = QButtonGroup(self)
        for index, name in enumerate(("航点", "02 原始点", "03 执行点", "手动操纵")):
            button = QPushButton(name)
            button.setCheckable(True)
            button.setProperty("compact", True)
            button.setProperty("viewTab", True)
            button.setChecked(index == 0)
            if index in (1, 2):
                button.setEnabled(False)
                button.hide()
            self.tabs.addButton(button, index)
            strip.addWidget(button)
        self.header.addWidget(self.tab_strip, 0, Qt.AlignmentFlag.AlignRight)
        root.addLayout(self.header)
        self.notice = QLabel()
        self.notice.setObjectName("routeWarning")
        self.notice.setWordWrap(True)
        self.notice.setTextFormat(Qt.TextFormat.PlainText)
        self.notice.hide()
        root.addWidget(self.notice)
        self.splitter = QSplitter(Qt.Orientation.Horizontal)
        self.splitter.setObjectName("workspaceSplitter")
        self.splitter.setChildrenCollapsible(False)
        self.splitter.addWidget(_scroll(self.preview, "previewScroll"))
        self.pages = QStackedWidget()
        self.pages.addWidget(_scroll(panel, "waypointsScroll"))
        self.pages.addWidget(_scroll(self.original, "originalScroll"))
        self.pages.addWidget(_scroll(self.execution, "executionScroll"))
        self.pages.addWidget(_scroll(manual, "operationsScroll"))
        self.splitter.addWidget(self.pages)
        self.reset_sizes()
        root.addWidget(self.splitter, 1)
        self.tabs.idClicked.connect(self.show_page)
        self.preview.row_selected.connect(self._select_row)
        for table in self._tables:
            table.itemSelectionChanged.connect(self._refresh_selection)
        panel.waypoints_changed.connect(self._edited)
        panel.expand_button.clicked.connect(self._expand_table)
        self._refresh_route()

    def reset_sizes(self) -> None:
        if self._stacked:
            self.splitter.setSizes((400, 600))
        elif self.width() < 1030:
            self.splitter.setSizes((380, 620))
        else:
            # 默认宽度仍能在手动页并排显示五个状态块。
            self.splitter.setSizes((550, 450))

    def _arrange_tabs(self, *, restore_focus: bool = False) -> None:
        """普通任务只在右侧标题行提供切换入口。短屏或有业务副本时始终独立显示。"""
        manual = self.pages.currentIndex() == 3
        # 按整个工作区判断，给执行信息预留一行，避免收起标题行后反复切换布局。
        inline = self.original.route is None and self.height() >= 390 and not self._stacked
        target = (self.manual_card if manual else self.panel.editor_card) if inline else self
        if self.tab_strip.parentWidget() is target:
            return
        restore_focus = restore_focus or any(button.hasFocus() for button in self.tabs.buttons())
        self.tabs.button(0).setVisible(not inline or manual)
        self.tabs.button(3).setVisible(not inline or not manual)
        if self.original.route is None:
            self.tabs.button(0).setText("返回航点" if inline else "航点")
        if inline:
            target.title_row.addWidget(self.tab_strip)
        else:
            self.header.addWidget(self.tab_strip, 0, Qt.AlignmentFlag.AlignRight)
        self.tab_strip.show()
        # Qt 隐藏有焦点的按钮会把焦点交给父卡片。继续让按钮持有焦点，避免启用飞行快捷键。
        if restore_focus:
            button = self.tabs.button(0 if manual else 3) if inline else self.tabs.checkedButton()
            button.setFocus()

    def resizeEvent(self, event):
        """只切换同一分隔条的方向，保留正在编辑的文本及滚动位置。"""
        super().resizeEvent(event)
        # 分数缩放桌面通常又窄又矮。此时保留双栏，让画布和表格各自滚动。
        was_narrow = event.oldSize().width() < 1030
        width = event.size().width()
        stacked = width < 720 or (width < 960 and self.window().height() >= 800)
        if stacked != self._stacked:
            self._stacked = stacked
            self.setMinimumHeight(410 if stacked else 165)
            self.splitter.setOrientation(Qt.Orientation.Vertical if stacked else Qt.Orientation.Horizontal)
            self.reset_sizes()
        elif was_narrow != (width < 1030):
            self.reset_sizes()
        self._arrange_tabs()

    def _expand_table(self) -> None:
        width = self.splitter.width()
        desired = min(width - 300, max(640, self.panel.table.full_width() + 48))
        self.splitter.setSizes((width - desired, desired))

    def show_page(self, index: int) -> None:
        """查看业务页不替换活动列表，手动页继续显示活动计划。"""
        if not self.tabs.button(index).isEnabled():
            return
        button = self.tabs.button(index)
        focused = button.hasFocus()
        button.setChecked(True)
        self.pages.setCurrentIndex(index)
        self._arrange_tabs(restore_focus=focused)
        self.preview.set_manual(index == 3)
        self._refresh_route()

    def _view(self) -> int:
        page = self.pages.currentIndex()
        return 0 if page == 3 else page

    def _select_row(self, row: int) -> None:
        table = self._tables[self._view()]
        if 0 <= row < table.rowCount():
            table.selectRow(row)
            table.scrollToItem(table.item(row, 0))

    def _refresh_selection(self) -> None:
        self.preview.set_selected(self._tables[self._view()].currentRow())

    def _refresh_route(self) -> None:
        index = self._view()
        route = (None, self.original.route, self.execution.route)[index]
        self.preview.set_waypoints(route.waypoints if route else self.panel.waypoints)
        # 03 可插入远离原始航线的校准点。若还在核对 02，等首次显示执行副本再取景。
        if self._fit_execution and (index == 2 or (index == 0 and self._active_source == 2)):
            self._fit_execution = False
            self.preview.canvas.fit_new_route()
        self._refresh_selection()
        self._draw_progress()

    def _edited(self, _message: str) -> None:
        self._active_source = 0
        self._fit_execution = False
        self.panel.set_source("本地")
        if self._sent is not None:
            self.panel.reset_progress()
        self._sent = None
        self._progress = (0, -1)
        self._refresh_route()

    def receive(self, command, route: AdaptedRoute) -> None:
        """只记录已经通过原流程的结果，绝不在切页时重跑适配。"""
        received = datetime.now().astimezone().strftime("%H:%M:%S")
        self.notice.hide()
        self.original.load(AdaptedRoute(
            "上位机 02", self.panel.waypoints, command.point_indexes, command.photo_nos
        ), received)
        self.execution.load(route, received)
        for index, label, view in ((1, "02 原始点", self.original), (2, "03 执行点", self.execution)):
            button = self.tabs.button(index)
            button.setText(f"{label} · {view.table.rowCount()}")
            button.setEnabled(True)
            button.show()
            button.setToolTip(view.origin.text())
        self.tabs.button(0).setText("活动列表")
        self._arrange_tabs()
        self.use_source(1)
        if self._view() != 2:
            self.preview.canvas.fit_new_route()

    def use_source(self, source: int) -> None:
        self._active_source = source
        self._fit_execution = True
        self.panel.set_source("02 原始点" if source == 1 else "03 执行副本")
        self._refresh_route()

    def invalidate(self, message: str) -> None:
        """历史快照可继续核对，不能用作新一轮执行依据。"""
        stamp = datetime.now().astimezone().strftime("%H:%M:%S")
        self.notice.setText(f"{stamp}  ·  {message}，请重发 02。")
        self.notice.show()
        for index, view in ((1, self.original), (2, self.execution)):
            if view.route is not None:
                self.tabs.button(index).setText(f"{index + 1:02d} 历史 · {view.table.rowCount()}")
        self._active_source = 0
        self._fit_execution = False
        self._sent = None
        self.panel.set_source("本地")
        self._draw_progress()

    def submitted(self, values, local_coordinates: bool, *, upstream: bool = False) -> None:
        """返航不映射列表，手动上传也不带 03 的业务点号与照片映射。"""
        self._sent = None
        if not local_coordinates and tuple(values) == self.panel.waypoints:
            self._sent = self._active_source if upstream else 0
        self._progress = (0, -1)
        self._draw_progress()

    def _draw_progress(self) -> None:
        for index, table in enumerate(self._tables):
            active = self._sent is not None and index in (0, self._sent)
            progress = self._progress if active else (0, -1)
            table.set_progress(*progress)
            if index == self._view():
                self.preview.set_progress(*progress)

    def update_status(self, snapshot: VehicleSnapshot, running: bool, sequence) -> None:
        """实际目标与选中点相互独立，已完成数复用可靠终态更新后的进度条。"""
        completed = self.panel.progress.value()
        current = -1
        phase = ""
        if sequence:
            phases = {"takeoff": "等待起飞回执", "waypoints": "执行航点", "land": "降落",
                      "waypoints_pending": "等待航点就绪", "waypoints_submitting": "提交航点",
                      "land_pending": "等待降落", "land_submitting": "提交降落",
                      "standby": "等待入库", "clear_abnormal": "等待清除异常"}
            phase = phases.get(sequence.phase, sequence.phase)
        status = self.panel.progress.format()
        if self._sent is None and not running and not self.panel.waypoints:
            status = "等待航点"
        available = snapshot.onboard_available and not snapshot.endpoint_conflict
        in_flight = available and snapshot.active_mode is FlightMode.WAYPOINT
        linked = self.panel.matches_task(snapshot)
        reason = ""
        if self.panel.progress_failure:
            reason = self.panel.progress_failure
        elif available and snapshot.calibration_active:
            reason = "校准中 · " + (snapshot.calibration_detail or "等待校准服务")
        elif available and snapshot.avoidance_state in (1, 3, 4):
            reason = {1: "避障等待", 3: "避障制动", 4: "避障超时降落"}[snapshot.avoidance_state]
        if running:
            label = "任务执行中…" if linked else "等待机载确认…"
            set_text_if_changed(self.panel.send_button, label if available else "等待机载状态…")
        if (running or sequence) and not available:
            phase = "机载状态不可用 · 上次进度"
        elif in_flight and not linked and snapshot.waypoint_count:
            status = f"机载目标 {snapshot.waypoint_index}/{snapshot.waypoint_count} · 本地未关联"
            if running:
                status += " · 等待本轮确认"
        elif running and linked:
            # 已有明确目标时省去“执行航点”，给短屏保留完成数与业务点号。
            if sequence and sequence.phase == "waypoints":
                phase = ""
            current = snapshot.waypoint_index - 1
            if 0 <= current < snapshot.waypoint_count:
                status = f"目标 {current + 1}/{snapshot.waypoint_count}  ·  已完成 {completed}"
                if self._sent == 2:
                    status += "  ·  " + self.execution.identity(current)
            else:
                current = -1
        if (completed, current) != self._progress:
            self._progress = (completed, current)
            self._draw_progress()
        if reason and running and linked:
            reason = self.summary.fontMetrics().elidedText(reason, Qt.TextElideMode.ElideRight, 210)
        text = "  ·  ".join(filter(None, (reason, phase, status)))
        set_text_if_changed(self.summary, text)
        # 正常等待和完成数已在执行区，执行目标、接管、异常与旁观状态仍常显。
        self.summary.setVisible(bool(reason or phase or running or in_flight))
        detail = "" if self.panel.status_label.isHidden() else self.panel.status_label.text()
        set_tooltip_if_changed(self.summary, "\n".join(filter(None, (text, detail))))
