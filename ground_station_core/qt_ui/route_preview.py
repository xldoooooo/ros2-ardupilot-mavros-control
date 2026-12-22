"""主窗内嵌的航线预览。三个视角、只读标记表与活动航点共用行号，不持有控制接口。"""

from __future__ import annotations

import math

from PySide6.QtCore import QSignalBlocker, Qt, Signal
from PySide6.QtWidgets import (
    QAbstractItemView,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSizePolicy,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..models import VehicleSnapshot
from ..waypoint_io import Waypoint
from .preview_tags import PreviewTags
from .route_canvas import RouteCanvas


class RoutePreview(QFrame):
    """给主窗的唯一输出是用户主动选择的行号。"""

    row_selected = Signal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("card")
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Expanding)
        self.tags = PreviewTags()
        self._session = None
        self._manual = False
        self._closed = False
        self._links: dict[int, list[int]] = {}
        self._tag_ids = []
        layout = QVBoxLayout(self)
        layout.setContentsMargins(11, 9, 11, 8)
        layout.setSpacing(6)
        header = QHBoxLayout()
        header.setSpacing(3)
        title = QLabel("航线预览")
        title.setObjectName("cardTitle")
        header.addWidget(title)
        header.addStretch()
        self.tag_layer = QCheckBox("地面 Tag")
        self.tag_layer.setToolTip("只读飞机标记表 · 仅在水平参考可核对时叠加，Z 为示意高度")
        self.tag_layer.setStyleSheet("color:#7351ae; spacing:4px;")
        header.addWidget(self.tag_layer)
        header.addStretch()
        self.canvas = RouteCanvas()
        self.view_group = QButtonGroup(self)
        for mode in ("3D", "俯视", "高度剖面"):
            button = self._button(mode)
            button.setCheckable(True)
            button.setChecked(mode == "3D")
            button.setToolTip(f"切换至{mode}，再次点击复位")
            button.setAccessibleName(f"航线{mode}视图与复位")
            self.view_group.addButton(button)
            header.addWidget(button)
        self.view_group.buttonClicked.connect(lambda button: self.canvas.set_view(button.text()))
        layout.addLayout(header)
        layout.addWidget(self.canvas, 1)
        footer = QHBoxLayout()
        footer.setSpacing(4)
        self.summary = self._label()
        self.manual_coords = self._label()
        self.manual_coords.hide()
        layout.addWidget(self.manual_coords)
        self.details_button = self._button("详情 ▸")
        self.details_button.setCheckable(True)
        self.details_button.setAccessibleName("预览图例与只读标记表")
        footer.addWidget(self.summary, 1)
        footer.addWidget(self.details_button)
        layout.addLayout(footer)
        self.details = self._build_details()
        layout.addWidget(self.details)
        self.details.hide()
        self.details_button.toggled.connect(self._toggle_details)
        self.tag_layer.toggled.connect(self._refresh_text)
        self.canvas.point_clicked.connect(self._pick_point)
        self.canvas.tag_clicked.connect(self._pick_tag)
        self._refresh_tags()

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
        button.setStyleSheet("""
            QPushButton { padding: 2px 6px; min-height: 21px; color: #355878; background: #f3f6fa;
                          border: 1px solid transparent; border-radius: 4px; font-weight: 500; }
            QPushButton:hover, QPushButton:focus { border-color: #81accf; }
            QPushButton:checked { color: #095e99; background: #e4f1fb; border-color: #abd0ec;
                                  font-weight: 700; }
        """)
        return button

    def _build_details(self) -> QWidget:
        """只读标记表支持键盘反查。同一 ID 对应多个校准点时可逐项定位。"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        legend = self._label()
        legend.setObjectName("mutedLabel")
        legend.setText("○ 航点   ◇ 校准   虚线 计划连线   绿线 实测轨迹   绿点 完成   蓝点 目标")
        layout.addWidget(legend)
        strip = QHBoxLayout()
        strip.setSpacing(4)
        strip.addWidget(QLabel("标记表 · 只读"))
        strip.addStretch()
        self.linked_rows = QComboBox()
        self.linked_rows.setMinimumWidth(114)
        self.linked_rows.setAccessibleName("与此 Tag 关联的校准点")
        self.linked_rows.activated.connect(self._locate_row)
        strip.addWidget(self.linked_rows)
        self.reload_button = self._button("刷新")
        self.reload_button.setAccessibleName("重新读取飞机上的标记表")
        self.reload_button.clicked.connect(self._reload)
        strip.addWidget(self.reload_button)
        layout.addLayout(strip)
        self.table = QTableWidget(0, 6)
        self.table.setObjectName("routeTagTable")
        self.table.setAccessibleName("飞机标记表，只读。选择 Tag 定位对应校准点")
        self.table.setHorizontalHeaderLabels(("Tag ID", "X / m", "Y / m", "Z / m", "Yaw / °", "边长 / m"))
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setHorizontalScrollMode(QAbstractItemView.ScrollMode.ScrollPerPixel)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(25)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMinimumHeight(66)
        self.table.setMaximumHeight(108)
        self.table.currentCellChanged.connect(self._select_tag_row)
        layout.addWidget(self.table)
        self.basis = self._label()
        self.basis.setObjectName("mutedLabel")
        layout.addWidget(self.basis)
        return widget

    def _toggle_details(self, checked: bool) -> None:
        self.details_button.setText("详情 ▾" if checked else "详情 ▸")
        self.details.setVisible(checked)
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
        """图下只显示当前关联和未对齐原因，手动页额外展示航点坐标。"""
        row = self.canvas.selected
        point = self.canvas.points[row] if row >= 0 else None
        tag_id = self.canvas.selected_tag
        tag = self.tags.table.get(tag_id)
        links = self._links.get(tag_id, [])
        overlay = self.tag_layer.isChecked()
        self.canvas.set_tags(self.tags.table if overlay and self.tags.aligned else {})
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
        if reason and (overlay or tag_id is not None):
            label += " · " + reason
        self.manual_coords.setText(coords)
        self.manual_coords.setVisible(self._manual and bool(coords))
        self.summary.setText(label if len(label) <= 60 else label[:58] + "…")
        self.summary.setToolTip(label + "\n间距是航点与标记的平面几何距离，不代表定位误差。")
        basis = reason or "同任务 extnav 世界 XY · 地面 Z 为示意高度"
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

    def update_snapshot(
        self, snapshot: VehicleSnapshot, connection_mode: str = "none", domain_id: int | None = None,
    ) -> None:
        """只画当前连续会话的有效任务位姿；地图切换、失联和端点冲突断开轨迹。"""
        if self._closed:
            return
        table, reason = self.tags.table, self.tags.reason
        session = (connection_mode, domain_id, snapshot.navigation_frame, snapshot.navigation_map)
        if self._session != session:
            if self._session is not None and self.tags.reason != "未读取":
                self.tags.close()
            self._session = session
            self.canvas.set_pose(None)
        valid = (
            connection_mode in ("hardware", "simulation") and snapshot.onboard_available
            and snapshot.connected and not snapshot.endpoint_conflict and snapshot.local_position_valid
            and snapshot.navigation_ready and all(math.isfinite(v) for v in snapshot.task_pose)
            and (snapshot.navigation_frame == "odom" or (
                snapshot.navigation_frame == "map" and snapshot.task_position is not None
                and snapshot.task_yaw is not None
            ))
        )
        self.canvas.set_pose(snapshot.task_pose if valid else None)
        if self.tag_layer.isChecked() or self.details_button.isChecked():
            self.tags.refresh(snapshot, connection_mode, domain_id)
        elif reason != "未读取":
            self.tags.close()
            self.tags.reason = "未读取"
        if table is not self.tags.table:
            self._refresh_tags()
        elif reason != self.tags.reason:
            self._refresh_text()

    def shutdown(self) -> None:
        """仅释放本地只读客户端，不影响独立校准服务或正在执行的校准。"""
        self._closed = True
        self.tags.close()
