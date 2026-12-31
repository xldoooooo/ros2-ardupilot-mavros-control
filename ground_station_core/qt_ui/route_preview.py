"""主窗内嵌的航线预览。三个视角、只读标记表与活动航点共用行号，不持有控制接口。"""

from __future__ import annotations

import math
from collections.abc import Callable

from PySide6.QtCore import QSettings, QSignalBlocker, QSize, Qt, Signal
from PySide6.QtWidgets import (
    QAbstractItemView,
    QButtonGroup,
    QComboBox,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMenu,
    QPushButton,
    QSizePolicy,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
    QWidgetAction,
)

from ..config import HARDWARE_DOMAIN_ID, SIMULATION_DOMAIN_ID
from ..models import VehicleSnapshot
from ..waypoint_io import Waypoint
from .odin_readout import OdinReading
from .preview_scene import PreviewScene, SceneFrame, task_attitude
from .preview_tags import PreviewTags
from .route_canvas import RouteCanvas
from .theme import CONTROL_HEIGHT
from .widgets import ElidedLabel

PoseSource = Callable[[float], tuple[tuple[float, int, VehicleSnapshot], ...]]


class _TagTable(QTableWidget):
    """使用可滚动表格自身的最小可读高度，避免外层工作区按默认 192 px 撑开。"""

    def sizeHint(self) -> QSize:
        hint = super().sizeHint()
        hint.setHeight(self.minimumHeight())
        return hint

    def resizeEvent(self, event) -> None:
        """表格收起时也会跟随任务选点，展开或缩小时把关联行滚入视口。"""
        super().resizeEvent(event)
        if self.currentItem() is not None:
            self.scrollToItem(self.currentItem())


class RoutePreview(QFrame):
    """向主窗发送主动选点，刷新时一并返回未转换的 Odin 诊断读数。"""

    row_selected = Signal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Expanding)
        self.tags = PreviewTags()
        self._session = None
        self.pose_source: PoseSource | None = None
        self._isolated = False
        self._last_received = 0.0
        self._manual = False
        self._short = False
        self._compact_details = False
        self._closed = False
        self._links: dict[int, list[int]] = {}
        self._tag_ids = []
        layout = QVBoxLayout(self)
        layout.setContentsMargins(9, 7, 9, 7)
        layout.setSpacing(4)
        header = QHBoxLayout()
        header.setSpacing(3)
        self._scene = PreviewScene()
        self.canvas = RouteCanvas()
        self._layer_defaults = self.canvas.layers.copy()
        self.canvas.before_frame.connect(self._read_poses)
        self.title = QLabel("航线预览")
        self.title.setObjectName("cardTitle")
        self.title.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        header.addWidget(self.title)
        self.summary = ElidedLabel()
        self.summary.setObjectName("mutedLabel")
        self.summary.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.summary.setMargin(2)
        self.summary.hide()
        self._tag_summary = ""
        header.addWidget(self.summary, 1)
        self.view_group = QButtonGroup(self)
        for mode in ("3D", "俯视"):
            button = self._button(mode)
            button.setProperty("viewTab", True)
            button.setCheckable(True)
            button.setChecked(mode == "3D")
            button.setToolTip(f"切换至{mode}，保留上次视角")
            button.setAccessibleName(f"航线{mode}视图")
            self.view_group.addButton(button)
            header.addWidget(button)
        self.view_group.buttonClicked.connect(lambda button: self._set_view(button.text()))
        self.fit_button = self._button("全航线")
        self.fit_button.setToolTip("适配全航线 · 保持当前观察方向")
        self.fit_button.setAccessibleName("适配全航线")
        self.fit_button.clicked.connect(self.canvas.fit_route)
        header.addWidget(self.fit_button)
        self.more_button = self._button("更多 ▾")
        self.more_button.setAccessibleName("更多预览选项")
        self.more_button.setToolTip("视角、图层、标记表与操作说明")
        self.menu = self._build_menu()
        self._load_layers()
        self.more_button.clicked.connect(self._show_menu)
        header.addWidget(self.more_button)
        layout.addLayout(header)
        layout.addWidget(self.canvas, 1)
        self.manual_coords = self._label()
        self.manual_coords.hide()
        layout.addWidget(self.manual_coords)
        self.details = self._build_details()
        layout.addWidget(self.details)
        self.details.hide()
        self.details_action.toggled.connect(self._toggle_details)
        self.tag_layer.toggled.connect(self._refresh_text)
        self.canvas.point_clicked.connect(self._pick_point)
        self.canvas.tag_clicked.connect(self._pick_tag)
        self._refresh_tags()
        self._update_controls()

    def bind_source(self, pose_source: PoseSource | None, *, scene=None, tags: PreviewTags | None = None) -> None:
        """替换整组只读来源。相同通信域和地图也可能是新会话，不能复用上一次游标或订阅。"""
        if (scene is None) != (tags is None):
            raise ValueError("隔离预览需要同时绑定本地场景和标记表")
        if self._closed:
            return
        self.menu.close()
        self._session = None
        self._last_received = 0.0
        self.canvas.set_pose(None)
        self._scene.close()
        self.tags.close()
        self.pose_source = pose_source
        self._isolated = scene is not None
        self._scene = scene if self._isolated else PreviewScene()
        self.tags = tags if tags is not None else PreviewTags()
        self._show_scene(None)
        self._load_layers()
        # 展开详情会请求标记表，不能用旧来源的展开状态触发新连接。
        self.details_action.setChecked(False)
        # 航点草稿归编辑器所有，任务进度和单独点选的标记只属于旧来源。
        self.set_progress(0, -1)
        self._select(self.canvas.selected)
        self._refresh_tags()
        self._update_controls()

    def _build_menu(self) -> QMenu:
        """把低频操作放在同一处。图层偏好独立于飞机自动连接设置。"""
        menu = QMenu(self)
        self.locate_action = menu.addAction("定位飞机")
        self.locate_action.triggered.connect(self.canvas.locate_vehicle)
        self.follow_action = menu.addAction("跟随飞机")
        self.follow_action.setCheckable(True)
        self.follow_action.toggled.connect(self.canvas.set_follow)
        self.canvas.follow_changed.connect(self._on_follow_changed)
        self.reset_action = menu.addAction("复位视角")
        self.reset_action.triggered.connect(self.canvas.reset_view)
        self.profile_action = menu.addAction("高度剖面")
        self.profile_action.setCheckable(True)
        self.profile_action.triggered.connect(
            lambda checked: self._set_view("高度剖面" if checked else "3D")
        )
        menu.addSeparator()
        self.layer_menu = menu.addMenu("图层")
        self.layer_actions = {}
        for key, label in (
            ("grid", "地面网格"), ("plan", "计划连线"), ("history", "实测航迹"),
            ("avoidance", "避障执行路径"), ("obstacles", "仿真障碍物"),
            ("tags", "地面 Tag"), ("cloud", "感知点云"),
        ):
            action = self.layer_menu.addAction(label)
            action.setCheckable(True)
            action.toggled.connect(lambda value, name=key: self._set_layer(name, value))
            self.layer_actions[key] = action
        self.tag_layer = self.layer_actions["tags"]
        self.details_action = menu.addAction("图例与只读标记表")
        self.details_action.setCheckable(True)
        help_menu = menu.addMenu("操作说明")
        instructions = QLabel(
            "左键拖动    360° 旋转 3D 视角\n"
            "空格    画布聚焦时复位当前视角，飞行快捷键停用\n"
            "中键或 Shift + 左键    平移并退出跟随\n"
            "滚轮    以指针为中心缩放\n"
            "右键上下拖动    缩放\n"
            "单击航点    在表格中选中\n"
            "双击航点或地面    设置旋转中心\n"
            "全航线    按当前角度查看所有航点"
        )
        instructions.setMargin(10)
        help_action = QWidgetAction(help_menu)
        help_action.setDefaultWidget(instructions)
        help_menu.addAction(help_action)
        return menu

    def _show_menu(self) -> None:
        pos = self.more_button.rect().bottomRight()
        pos.setX(pos.x() - self.menu.sizeHint().width() + 1)
        self.menu.popup(self.more_button.mapToGlobal(pos))

    def _load_layers(self) -> None:
        """隔离仿真独立保存。只有默认预览兼容原 v5 图层，切换本身不写设置。"""
        name = "preview-simulation" if self._isolated else "preview"
        self._settings = QSettings("ros2-ardupilot-ground-station", name)
        previous = None if self._isolated else QSettings("ros2-ardupilot-ground-station", "preview-v5")
        for key, action in self.layer_actions.items():
            field = f"layers/{key}"
            saved = previous if previous is not None and not self._settings.contains(field) else self._settings
            enabled = saved.value(field, self._layer_defaults[key], type=bool)
            with QSignalBlocker(action):
                action.setChecked(enabled)
            if key != "tags":
                self.canvas.set_layer(key, enabled)

    def _set_layer(self, key: str, enabled: bool) -> None:
        if key != "tags":
            self.canvas.set_layer(key, enabled)
        self._settings.setValue(f"layers/{key}", enabled)

    def _on_follow_changed(self, following: bool) -> None:
        with QSignalBlocker(self.follow_action):
            self.follow_action.setChecked(following)
        self._update_title()

    def _update_title(self) -> None:
        if self.canvas.mode == "高度剖面":
            name = "高度剖面"
        elif self.canvas.following:
            name = "跟随飞机"
        else:
            name = "航线预览"
        # 窄栏为未对齐告警和选中标记留出位置。完整关联与间距仍可悬停查看。
        text = self._tag_summary
        if self.width() < 440 and text.startswith("Tag 坐标系未对齐"):
            text = "未对齐" if self.width() < 320 else "Tag 未对齐"
        if self.width() < 350 and not self.summary.isHidden():
            name = {"航线预览": "预览", "跟随飞机": "跟随", "高度剖面": "剖面"}[name]
        self.fit_button.setText("适配" if self.width() < 315 else "全航线")
        self.title.setText(name)
        self.summary.setText(text)

    def _update_controls(self) -> None:
        world = self.canvas.mode != "高度剖面"
        can_locate = world and self.canvas.pose is not None
        self.locate_action.setEnabled(can_locate)
        self.follow_action.setEnabled(can_locate or self.canvas.following)
        self.fit_button.setEnabled(bool(self.canvas.points))

    @staticmethod
    def _label() -> QLabel:
        label = QLabel()
        label.setTextFormat(Qt.TextFormat.PlainText)
        label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        label.setWordWrap(True)
        return label

    @staticmethod
    def _button(text: str) -> QPushButton:
        button = QPushButton(text)
        button.setProperty("compact", True)
        return button

    def _build_details(self) -> QWidget:
        """只读标记表支持键盘反查。同一 ID 对应多个校准点时可逐项定位。"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        self.legend = self._label()
        self.legend.setObjectName("mutedLabel")
        self.legend.setText(
            "蓝虚线 计划  ·  橙线 避障执行路径  ·  绿线 实测  ·  橙色机头\n"
            "○ 航点  ·  ◇ 校准  ·  绿点 完成  ·  蓝点 目标  ·  紫色 Tag（虚线未对齐）  ·  灰柱 仿真障碍"
        )
        self.details_action.setToolTip(self.legend.text())
        layout.addWidget(self.legend)
        self.scene_status = self._label()
        self.scene_status.setObjectName("mutedLabel")
        self.scene_status.hide()
        layout.addWidget(self.scene_status)
        strip = QHBoxLayout()
        strip.setSpacing(4)
        strip.addWidget(QLabel("标记表 · 只读"))
        strip.addStretch()
        self.linked_rows = QComboBox()
        self.linked_rows.setProperty("compact", True)
        self.linked_rows.setMinimumWidth(114)
        self.linked_rows.setAccessibleName("与此 Tag 关联的校准点")
        self.linked_rows.activated.connect(self._locate_row)
        strip.addWidget(self.linked_rows)
        self.reload_button = self._button("刷新")
        self.reload_button.setAccessibleName("重新读取当前会话的标记表")
        self.reload_button.clicked.connect(self._reload)
        strip.addWidget(self.reload_button)
        self.close_details = self._button("收起")
        self.close_details.clicked.connect(lambda: self.details_action.setChecked(False))
        strip.addWidget(self.close_details)
        layout.addLayout(strip)
        self.table = _TagTable(0, 6)
        self.table.setObjectName("routeTagTable")
        self.table.setAlternatingRowColors(True)
        self.table.setAccessibleName("当前会话标记表，只读。选择 Tag 定位对应校准点")
        self.table.setHorizontalHeaderLabels(("Tag ID", "X/m", "Y/m", "Z/m", "Yaw°", "边长/m"))
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setHorizontalScrollMode(QAbstractItemView.ScrollMode.ScrollPerPixel)
        self.table.setVerticalScrollMode(QAbstractItemView.ScrollMode.ScrollPerItem)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(CONTROL_HEIGHT)
        header = self.table.horizontalHeader()
        header.setFixedHeight(CONTROL_HEIGHT)
        # 缩小窗口后，Qt 对最后一列保留默认宽度；按实际表头宽度初始化。
        header.setDefaultSectionSize(header.sectionSizeHint(self.table.columnCount() - 1))
        header.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        header.setStretchLastSection(True)
        # 标题行、两条关联记录和边框。避免选中第二条时把第一条裁成半行。
        self.table.setMinimumHeight(3 * CONTROL_HEIGHT + 2)
        self.table.setMaximumHeight(108)
        self.table.currentCellChanged.connect(self._select_tag_row)
        layout.addWidget(self.table)
        self.basis = self._label()
        self.basis.setObjectName("mutedLabel")
        layout.addWidget(self.basis)
        return widget

    def _set_view(self, mode: str) -> None:
        if self._compact_details:
            self.details_action.setChecked(False)
        profile = mode == "高度剖面"
        self.canvas.set_view(mode)
        self.view_group.setExclusive(False)
        for button in self.view_group.buttons():
            button.setChecked(button.text() == mode)
        self.view_group.setExclusive(True)
        self.profile_action.setChecked(profile)
        self._update_title()
        self._update_controls()

    def _arrange_details(self) -> None:
        """高度不足以并看时原位切到只读表，返回保留选点、相机和飞行状态。"""
        # 极矮的日志并排布局仅在「详情」提示中提供图例，保留表格、状态及返回入口。
        self.legend.setVisible(self.height() >= 250)
        height = self.details.minimumSizeHint().height() + 210
        compact = self.details_action.isChecked() and self.height() < height
        if compact == self._compact_details:
            return
        self._compact_details = compact
        self.canvas.setVisible(not compact)
        self.manual_coords.setVisible(self._manual and not compact and bool(self.manual_coords.text()))
        # 收起按钮始终在表格上方，避免较矮的工作区必须滚到底部才可返回。
        self.layout().setStretchFactor(self.details, int(compact))
        self.table.setMaximumHeight(self.maximumHeight() if compact else 108)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._update_title()
        short = event.size().height() < 180
        if short != self._short:
            self._short = short
            margin = 2 if short else 7
            self.layout().setContentsMargins(9, margin, 9, margin)
            self.layout().setSpacing(2 if short else 4)
        self._arrange_details()

    def _toggle_details(self, checked: bool) -> None:
        # 保持切换时只有一块内容占位，避免短窗被 Qt 瞬时撑到两块的合计高度。
        if not checked:
            self.details.hide()
        self._arrange_details()
        if checked:
            self.details.show()
        self._refresh_text()

    def _reload(self) -> None:
        self.tags.close()
        self.tags.reason = "等待读取"
        self._refresh_tags()

    def _refresh_tags(self) -> None:
        """只在航点或标记配置发生变化时填表。没有坐标也可按任务 ID 反查。"""
        self._tag_ids = sorted(self._links.keys() | self.tags.table.keys())
        if self.canvas.selected_tag is not None and self.canvas.selected_tag not in self._tag_ids:
            self._select(self.canvas.selected)
        with QSignalBlocker(self.table):
            self.table.setRowCount(len(self._tag_ids))
            for row, tag_id in enumerate(self._tag_ids):
                tag = self.tags.table.get(tag_id)
                cells = [str(tag_id)] + ([
                    f"{v:.10g}" for v in (tag.x, tag.y, tag.z, math.degrees(tag.yaw_rad), tag.size_m)
                ] if tag else ["—"] * 5)
                for col, value in enumerate(cells):
                    item = QTableWidgetItem(value)
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    self.table.setItem(row, col, item)
        self.table.setVisible(bool(self._tag_ids))
        self._arrange_details()
        self._refresh_text()

    def _select_tag_row(self, row: int, _column: int, previous: int, _old_column: int) -> None:
        if row >= 0 and row != previous:
            self._pick_tag(self._tag_ids[row])

    def _pick_tag(self, tag_id: int) -> None:
        """不关联的 Tag 保留表内航点选择，只改变只读图层的高亮。"""
        rows = self._links.get(tag_id, [])
        if rows:
            self._pick_point(rows[0])
        else:
            self.canvas.selected_tag = tag_id
            self._refresh_text()
            self.canvas.invalidate()

    def _locate_row(self, index: int) -> None:
        row = self.linked_rows.itemData(index)
        if row is not None:
            self._pick_point(row)

    def _pick_point(self, row: int) -> None:
        if 0 <= row < len(self.canvas.points):
            self.set_selected(row)
            self.row_selected.emit(row)

    def set_waypoints(self, points) -> None:
        """接收只读副本，保留旧四元组兼容性，不做上传或本地校验。"""
        points = tuple(p if isinstance(p, Waypoint) else Waypoint(*p) for p in points)
        if points == self.canvas.points:
            return
        self.canvas.set_route(points)
        self._update_controls()
        previous_ids = self._links.keys()
        self._links = {}
        for i, point in enumerate(points):
            if point.is_calibration:
                self._links.setdefault(point.calibration_tag_id, []).append(i)
        self.set_progress(0, -1)
        self._select(self.canvas.selected)
        if previous_ids != self._links.keys():
            self._refresh_tags()
        else:
            self._refresh_text()

    def _select(self, row: int) -> None:
        if not 0 <= row < len(self.canvas.points):
            row = -1
        self.canvas.selected = row
        point = self.canvas.points[row] if row >= 0 else None
        self.canvas.selected_tag = point.calibration_tag_id if point and point.is_calibration else None

    def set_selected(self, row: int) -> None:
        """同步来自表格的选择，不回发选中信号。"""
        previous = self.canvas.selected, self.canvas.selected_tag
        self._select(row)
        if previous == (self.canvas.selected, self.canvas.selected_tag):
            return
        self.canvas.invalidate()
        self._refresh_text()

    def set_progress(self, completed: int, current_row: int) -> None:
        """只使用任务既有进度，查看其他点不改当前目标。"""
        if (self.canvas.completed, self.canvas.current) != (completed, current_row):
            self.canvas.completed = completed
            self.canvas.current = current_row
            self.canvas.invalidate()

    def set_manual(self, manual: bool) -> None:
        if manual == self._manual:
            return
        self._manual = manual
        self._refresh_text()

    def _refresh_text(self) -> None:
        """标题旁显示当前关联和未对齐原因，手动页在图下额外展示航点坐标。"""
        row = self.canvas.selected
        point = self.canvas.points[row] if row >= 0 else None
        tag_id = self.canvas.selected_tag
        tag = self.tags.table.get(tag_id)
        links = self._links.get(tag_id, [])
        overlay = self.tag_layer.isChecked()
        self.canvas.set_tags(self.tags.table if overlay else {}, aligned=overlay and self.tags.aligned)
        if point:
            coords = (
                f"点 {row + 1}    X {point.x:.2f}    Y {point.y:.2f}    "
                f"Z {point.z:.2f} m    {math.degrees(point.yaw):.1f}°"
            )
            label = f"点 {row + 1} · " + ("巡检" if point.is_inspection else "普通航点")
        else:
            coords = ""
            label = f"{len(self.canvas.points)} 个航点 · 计划连线" if self.canvas.points else "等候航点"
        if tag_id is not None:
            if not links:
                label = f"Tag {tag_id} · 未关联"
            else:
                label = f"点 {row + 1} ↔ Tag {tag_id}"
                if not tag and self.tags.table:
                    label += " · 标记表缺少此 ID"
                elif tag and self.tags.aligned:
                    distance = math.hypot(tag.x - point.x, tag.y - point.y)
                    label += f" · 水平间距 {distance:.2f} m"
                elif len(links) > 1:
                    label += f" · 关联 {len(links)} 点"
        reason = self.tags.reason
        if overlay and self.tags.table and reason:
            status = "Tag 坐标系未对齐 · " + reason.removeprefix("未对齐 · ")
            label = status + " · " + label if tag_id is not None else status
        elif reason and (overlay or tag_id is not None):
            label += " · " + reason
        self.manual_coords.setText(coords)
        self.manual_coords.setVisible(self._manual and not self._compact_details and bool(coords))
        # 未进入会话时，连接入口已在飞行条。保留选中的校准关联和实际图层告警。
        session_active = self._session and self._session[0] != "none"
        self.summary.setVisible(tag_id is not None or bool(overlay and reason and session_active))
        self._tag_summary = label
        self._update_title()
        self.summary.setToolTip(label + "\n间距是航点与标记的平面几何距离，不代表定位误差。")
        basis = reason or "同任务 extnav XY · 地面 Z 仅示意"
        if len(basis) > 60:
            basis = basis[:58] + "…"
        self.basis.setText(("Tag 世界坐标 · " if self.tags.table else "仅按航线 ID 关联 · ") + basis)
        self.basis.setToolTip(self.tags.source or reason)
        with QSignalBlocker(self.table):
            if tag_id in self._tag_ids:
                index = self._tag_ids.index(tag_id)
                if self.table.currentRow() != index:
                    self.table.setCurrentCell(index, 0)
            else:
                self.table.setCurrentCell(-1, -1)
        with QSignalBlocker(self.linked_rows):
            self.linked_rows.clear()
            for i in links:
                self.linked_rows.addItem(f"关联点 {i + 1}", i)
            if links:
                self.linked_rows.setCurrentIndex(links.index(row))
            else:
                self.linked_rows.addItem("未关联" if tag_id is not None else "选择标记")
            self.linked_rows.setEnabled(bool(links))

    @staticmethod
    def _pose(snapshot: VehicleSnapshot) -> tuple | None:
        """绘制帧与主窗快照共用同一套定位有效性检查。"""
        valid = (
            snapshot.onboard_available
            and snapshot.connected and not snapshot.endpoint_conflict and snapshot.local_position_valid
            and snapshot.navigation_ready and all(math.isfinite(v) for v in snapshot.task_pose)
            and (snapshot.navigation_frame == "odom" or (
                snapshot.navigation_frame == "map" and snapshot.task_position is not None
                and snapshot.task_yaw is not None
            ))
        )
        if not valid or (attitude := task_attitude(snapshot)) is None:
            return None
        roll, pitch, yaw = attitude
        return (*snapshot.task_pose[:3], yaw), roll, pitch

    def _read_poses(self) -> None:
        """按渲染节奏读取，不跨会话、坐标系或失效区间补画。"""
        session = self._session
        if not self.pose_source or self._closed or not session or session[0] == "none":
            return
        samples = self.pose_source(self._last_received)
        if session is not self._session:
            return
        if not self._last_received:
            samples = samples[-1:]
        for received, stamp_ns, sample in samples:
            self._last_received = received
            if (sample.navigation_frame, sample.navigation_map) != session[2:]:
                self.canvas.set_pose(None)
                continue
            pose = self._pose(sample)
            if pose is None:
                self.canvas.set_pose(None)
            else:
                self.canvas.set_pose(*pose, smooth=sample.armed, received=received, stamp_ns=stamp_ns)

    def _show_scene(self, frame: SceneFrame | None) -> None:
        """场景和对应告警同步更新，切换来源时一并清除。"""
        self.canvas.set_scene(frame)
        reason = frame.reason if frame is not None else ""
        if reason != self.scene_status.text():
            self.title.setToolTip(reason)
            self.more_button.setText("更多 ! ▾" if reason else "更多 ▾")
            self.more_button.setToolTip(reason or "视角、图层、标记表与操作说明")
            self.scene_status.setText(reason)
            self.scene_status.setVisible(bool(reason))
            self._arrange_details()

    def update_snapshot(
        self, snapshot: VehicleSnapshot, connection_mode: str = "none", domain_id: int | None = None,
        *, odin: bool = False,
    ) -> OdinReading | None:
        """只画当前连续会话的有效任务位姿；地图切换、失联和端点冲突断开轨迹。"""
        if self._closed:
            return
        # 切换期间界面模式可能晚一帧。来源、模式和域必须同时匹配，禁止跨域回退。
        expected = ("simulation", SIMULATION_DOMAIN_ID) if self._isolated else ("hardware", HARDWARE_DOMAIN_ID)
        if type(domain_id) is not int or (connection_mode, domain_id) != expected:
            connection_mode, domain_id = "none", None
        table, reason = self.tags.table, self.tags.reason
        session = (connection_mode, domain_id, snapshot.navigation_frame, snapshot.navigation_map)
        if self._session != session:
            if self._session is not None and self.tags.reason != "未读取":
                self.tags.close()
            self._session = session
            self.canvas.set_pose(None)
            self._last_received = 0.0
        pose = self._pose(snapshot) if connection_mode != "none" else None
        if pose is None:
            self._last_received = 0.0
            self.canvas.set_pose(None)
        elif not snapshot.armed or self.pose_source is None:
            self._last_received = 0.0
            self.canvas.set_pose(*pose, smooth=snapshot.armed)
        else:
            current = self._session
            self._read_poses()
            if current is not self._session:
                return
            if not self._last_received:
                self.canvas.set_pose(*pose)
        if connection_mode == "none":
            self._scene.close()
            frame = None
        else:
            frame = self._scene.refresh(
                snapshot, connection_mode, domain_id, cloud=self.layer_actions["cloud"].isChecked(), odin=odin,
            )
        self._show_scene(frame)
        self._update_controls()
        if self.tag_layer.isChecked() or self.details_action.isChecked():
            self.tags.refresh(snapshot, connection_mode, domain_id)
        elif reason != "未读取":
            self.tags.close()
            self.tags.reason = "未读取"
        if table is not self.tags.table:
            self._refresh_tags()
        elif reason != self.tags.reason:
            self._refresh_text()
        return self._scene.odin if frame is not None else None

    def shutdown(self) -> None:
        """仅释放本地只读客户端，不影响独立校准服务或正在执行的校准。"""
        self._closed = True
        self._session = self.pose_source = None
        self.canvas.set_pose(None)
        self._scene.close()
        self.tags.close()
