"""odom/map 航点坐标、巡检/校准属性编辑、排序、进度与上传面板。"""

from __future__ import annotations

import math
from pathlib import Path

from PySide6.QtCore import QEvent, QSignalBlocker, QSize, Qt, QTimer, Signal
from PySide6.QtGui import (
    QIntValidator,
    QDragEnterEvent,
    QDragMoveEvent,
    QDropEvent,
    QIcon,
)
from PySide6.QtWidgets import (
    QCheckBox,
    QAbstractSpinBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QStyle,
    QStyleOptionViewItem,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..config import (
    INTERFACE_VERSION,
    MAX_WAYPOINT_COUNT,
    WAYPOINT_HORIZONTAL_LIMIT_METERS,
    WAYPOINT_YAW_LIMIT_DEGREES,
    WAYPOINT_Z_MAX_METERS,
    WAYPOINT_Z_MIN_METERS,
)
from ..models import (
    AvoidanceBackendSnapshot,
    FlightMode,
    MotionGuardMode,
    MotionGuardState,
    VehicleSnapshot,
    WaypointFlightStrategy,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ..waypoint_io import MAX_CALIBRATION_TAG_ID, Route, RouteTag, Waypoint, WaypointCollection
from .module_status import ModuleButton
from .route_table import BOOLEAN_FIELDS, RouteCell
from .route_tag_table import RouteTagTable
from .state import UiAvailability
from .tag_search import tag_search_checkbox, tag_search_status
from .theme import CONTROL_HEIGHT
from .widgets import (
    Card,
    DownwardComboBox,
    ElidedLabel,
    NoWheelDoubleSpinBox,
    set_text_if_changed,
    set_tooltip_if_changed,
)


class WaypointDropTable(RouteTagTable):
    """接收一个或多个本地文件路径，由主窗口统一校验并导入。"""

    files_dropped = Signal(object)

    def __init__(self) -> None:
        """启用只接收外部文件的拖放模式，不允许表格内部移动。"""
        super().__init__()
        self.setAcceptDrops(True)
        self.setDragDropMode(self.DragDropMode.DropOnly)

    @staticmethod
    def _has_local_files(event: QDragEnterEvent | QDragMoveEvent) -> bool:
        """仅接受带至少一个本地文件 URL 的拖放载荷。"""
        urls = event.mimeData().urls()
        return bool(urls) and all(url.isLocalFile() for url in urls)

    def dragEnterEvent(self, event: QDragEnterEvent) -> None:  # noqa: N802
        """允许资源管理器中的本地文件进入航点列表。"""
        if self._has_local_files(event):
            event.acceptProposedAction()
            return
        event.ignore()

    def dragMoveEvent(self, event: QDragMoveEvent) -> None:  # noqa: N802
        """拖动期间持续显示当前载荷可放置。"""
        if self._has_local_files(event):
            event.acceptProposedAction()
            return
        event.ignore()

    def dropEvent(self, event: QDropEvent) -> None:  # noqa: N802
        """把全部本地路径交给主窗口，以便明确拒绝多文件导入。"""
        paths = tuple(
            url.toLocalFile()
            for url in event.mimeData().urls()
            if url.isLocalFile()
        )
        if not paths:
            event.ignore()
            return
        self.files_dropped.emit(paths)
        event.acceptProposedAction()


class WaypointCoordinateDelegate(RouteCell):
    """复用顶部输入约束，在单元格编辑期间即时更新本地航点。"""

    def __init__(self, panel: WaypointPanel) -> None:
        """将数值编辑器绑定到面板唯一的航点列表。"""
        super().__init__(panel.table)
        self._panel = panel

    def createEditor(self, parent, option, index):  # noqa: N802
        """为坐标或角度创建支持键入即时更新的数值输入框。"""
        if not self._panel._editing_enabled:
            return None
        source = (
            self._panel.x_input, self._panel.y_input,
            self._panel.z_input, self._panel.yaw_input,
        )[index.column() - 1]
        editor = NoWheelDoubleSpinBox(parent)
        editor.setDecimals(source.decimals())
        editor.setRange(source.minimum(), source.maximum())
        editor.setSingleStep(source.singleStep())
        editor.setAlignment(Qt.AlignmentFlag.AlignCenter)
        editor.setFrame(False)
        editor.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        # 普通输入框主题的最小高度、内边距和焦点边框会撑大表格编辑器。
        editor.setStyleSheet(
            "QDoubleSpinBox, QDoubleSpinBox:focus, QLineEdit, QLineEdit:focus {"
            " min-height: 0; max-height: 16777215px; padding: 0; border: none; border-radius: 0; }"
        )
        editor.setKeyboardTracking(True)
        editor.valueChanged.connect(
            lambda value: self._panel._edit_waypoint(index.row(), index.column(), value)
        )
        return editor

    def updateEditorGeometry(self, editor, option, index):  # noqa: N802
        """编辑器覆盖单元格底部分隔线，避免数字框随主题偏移。"""
        rect = option.rect
        rect.setHeight(self.parent().verticalHeader().defaultSectionSize() - 1)
        editor.setGeometry(rect)

    def setEditorData(self, editor, index) -> None:  # noqa: N802
        """载入原始值；实时刷新同值时保留用户正在键入的文本与光标。"""
        value = self._panel.waypoints[index.row()][index.column() - 1]
        if index.column() == 4:
            value = math.degrees(value)
        value = round(value, editor.decimals())
        if editor.value() != value:
            with QSignalBlocker(editor):
                editor.setValue(value)

    def setModelData(self, editor, model, index) -> None:  # noqa: N802
        """数值变化已即时写回；退出编辑时不再提交，避免未修改值被取整。"""
        pass


class TagValidator(QIntValidator):
    """只接受无符号十进制 int32，空串仅作为编辑中间态。"""

    def validate(self, text, pos):
        if not text or (text.isascii() and text.isdigit() and len(text) > 10):
            state = self.State.Intermediate
        elif text.isascii() and text.isdigit() and len(text) <= 10 and int(text) <= MAX_CALIBRATION_TAG_ID:
            state = self.State.Acceptable
        else:
            state = self.State.Invalid
        return state, text, pos


class WaypointTagDelegate(RouteCell):
    """用非负整数文本编辑 Tag ID，避免数值控件的上限截断导入值。"""

    def __init__(self, panel: WaypointPanel) -> None:
        """绑定面板，沿用实时编辑与预览通知链。"""
        super().__init__(panel.table)
        self._panel = panel

    def paint(self, painter, option, index):
        table = self._panel.table
        if table.item(index.row(), 6).checkState() != Qt.CheckState.Checked:
            return super().paint(painter, option, index)
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        opt.text = ""
        opt.widget.style().drawControl(QStyle.ControlElement.CE_ItemViewItem, opt, painter, opt.widget)
        table.draw_id(painter, opt.rect, index.row())

    def updateEditorGeometry(self, editor, option, index):
        rect = option.rect
        rect.setHeight(self.parent().verticalHeader().defaultSectionSize() - 1)
        editor.setGeometry(rect)

    def createEditor(self, parent, option, index):
        """只接受十进制数字；清空输入时先保留原 ID，等待继续键入。"""
        if not self._panel._editing_enabled:
            return None
        editor = QLineEdit(parent)
        editor.setValidator(TagValidator(editor))
        editor.setAlignment(Qt.AlignmentFlag.AlignCenter)
        editor.setFrame(False)
        editor.setStyleSheet(
            "QLineEdit, QLineEdit:focus { min-height: 0; max-height: 16777215px; padding: 0;"
            " border: none; border-radius: 0; }"
        )
        editor.textEdited.connect(
            lambda text: self._panel._edit_waypoint_attribute(
                index.row(), "calibration_tag_id", int(text)
            ) if editor.hasAcceptableInput() else None
        )
        return editor

    def setEditorData(self, editor, index) -> None:
        """读取完整整数，不用显示宽度或控件范围截断原值。"""
        value = self._panel.waypoints[index.row()].calibration_tag_id
        if not editor.hasAcceptableInput() or int(editor.text()) != value:
            with QSignalBlocker(editor):
                editor.setText(str(value))

    def setModelData(self, editor, model, index) -> None:
        """实时信号已写回；未完成的空输入不覆盖原有效值。"""
        return None


class WaypointPanel(QWidget):
    """维护尚未上传的本地航点副本，并把最终列表作为单一信号发出。"""

    # 排队仅表示进入本地发送队列，匹配到机载任务后不再展示该提示。
    QUEUE_MESSAGE = "航点已排队，等待机载服务接收…"

    # 地面站结果未区分取消和失败。只收起已知的人工接管回执，保护、超时和未知错误仍常显。
    _OPERATOR_RESULTS = {
        "当前任务已被悬停命令覆盖", "当前任务已被降落命令覆盖",
        "航点任务已被新的键盘运动意图覆盖", "任务已由地面站取消",
    }

    # 顶部输入和工具按钮沿用主题控件高度。
    _ROW_HEIGHT = CONTROL_HEIGHT
    # 常规编辑卡、两行执行详情和操作栏共需约 340 个逻辑像素。
    _SHORT_HEIGHT = 340
    # 表头、三行航点和常驻执行区按常规行高至少需要 175 个逻辑像素。
    _DENSE_HEIGHT = 175

    # 参数依次为航点、飞行策略、命令生成、跟踪控制和运动保护。
    send_requested = Signal(object, object, object, object, object)
    clear_requested = Signal()
    import_file_requested = Signal()
    export_file_requested = Signal()
    files_dropped = Signal(object)
    waypoints_changed = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        """构建数值输入、航点表、排序按钮和执行进度。"""
        super().__init__(parent)
        self.setMinimumWidth(480)
        self.setMinimumHeight(96)
        self._short = False
        self._waypoints: list[Waypoint] = []
        self._result_message = ""
        self._result_failed = False
        self._result_note = ""
        self._progress_context = ""
        self._progress_detail = ""
        self._progress_completed = False
        self.completed_count = 0
        self.progress_summary = "尚未执行"
        self._progress_ticket: int | None = None
        self._progress_owner = ("", 0)
        self._submitted_count = 0
        self._editing_enabled = True
        self._inspection_locked = False
        self._configuration_enabled = False
        self._locked_configuration = False
        self._path_error = ""
        self._guard_readback = ""
        self.guard_alert = ""
        self._locked_guard: MotionGuardMode | int | None = None
        self._current_pose: tuple[float, float, float, float] | None = None
        self._progress_tracking = False
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(6)
        self.tools_button = QPushButton()
        self.tools_button.setObjectName("waypointToolsButton")
        self.tools_button.setProperty("compact", True)
        self.tools_button.setProperty("viewTab", True)
        self.tools_button.setCheckable(True)
        self.tools_button.hide()
        # 编辑工具和参数需要滚动时，状态与发送仍留在视口内。
        self.editor_scroll = QScrollArea()
        self.editor_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.editor_scroll.setWidgetResizable(True)
        self.editor_scroll.setWidget(self._build_editor_card())
        root.addWidget(self.editor_scroll, 1)
        self.execution_card = self._build_execution_card()
        root.addWidget(self.execution_card)
        self.tools_button.toggled.connect(self._arrange_editor)
        self.parameters_button.toggled.connect(self._arrange_editor)

    def resizeEvent(self, event) -> None:  # noqa: N802
        """按工作区实际分配的高度折叠，拖动日志分隔条也可恢复完整编辑器。"""
        super().resizeEvent(event)
        self.table.set_dense(event.size().height() < self._DENSE_HEIGHT)
        short = event.size().height() < self._SHORT_HEIGHT
        if self._short == short:
            return
        self._short = short
        # 缩小时保留正在输入的工具或表格，避免切走焦点提交半截数值。
        if short:
            editing_tools = any(control.hasFocus() for control in (
                self.x_input, self.y_input, self.z_input, self.yaw_input, self.property_tag
            ))
            with QSignalBlocker(self.tools_button), QSignalBlocker(self.parameters_button):
                self.tools_button.setChecked(editing_tools)
                if editing_tools or self.table.state() == self.table.State.EditingState:
                    self.parameters_button.setChecked(False)
        self._arrange_editor()
        # 紧凑模式会改变执行卡的上下边距，立即让父布局按新的高度分配操作行。
        self.execution_card.updateGeometry()

    def _arrange_editor(self) -> None:
        """短屏默认只显示可独立滚动的航点表，复用原有工具和参数控件。"""
        short = self._short
        if short and self.tools_button.isChecked() and self.parameters_button.isChecked():
            other = self.parameters_button if self.sender() is self.tools_button else self.tools_button
            with QSignalBlocker(other):
                other.setChecked(False)
        parameters = self.parameters_button.isChecked()
        self._tools_visible = not short or self.tools_button.isChecked()
        self.tools_button.setVisible(short)
        self.strategy_label.setVisible(not short)
        self.set_source(self._source)
        self._summarize_parameters()
        self.parameters.setVisible(parameters)
        # 重复 show 会让 Qt 的数值编辑器按旧值重绘，丢失尚未输完的负号。
        hide_table = short and (parameters or self._tools_visible)
        if self.table.isHidden() != hide_table:
            self.table.setHidden(hide_table)
        for control in (self.editor_card.title_label, self.editor_card.help_icon, self.free_flight_button,
                        self.coordinates_row, self.controls_row):
            if control.isHidden() == self._tools_visible:
                control.setVisible(self._tools_visible)
        self._sync_properties()
        self.layout().setSpacing(2 if short else 6)
        margins = (5, 0, 5, 0) if short else (10, 6, 10, 6)
        self.editor_card.layout().setContentsMargins(*margins)
        self.editor_card.layout().setSpacing(0 if short else 6)
        self.editor_card.content_layout.setSpacing(2 if short else 6)
        # 参数展开时优先保留可操作的完整控件，表格仍可独立滚动。
        self.table.setMinimumHeight(60 if short or parameters else 112)
        self.action_row.setSpacing(3 if short else 6)
        self.execution_card.layout().setContentsMargins(*margins)
        self.execution_card.content_layout.setSpacing(1 if short else 5)
        self.status_label.setWordWrap(parameters and not short)
        max_height = self.status_label.fontMetrics().height() if short else self.maximumHeight()
        self.status_label.setMaximumHeight(max_height)
        if parameters:
            # 等滚动区应用展开后的尺寸，再将参数区滚入视口。
            QTimer.singleShot(0, self, self._reveal_parameters)
        else:
            self.editor_scroll.verticalScrollBar().setValue(0)

    def _reveal_parameters(self) -> None:
        if self.parameters.isVisible():
            self.editor_scroll.ensureWidgetVisible(self.parameters, 0, 0)

    def _open_free_flight(self) -> None:
        """只传坐标副本。缺少本机扩展时保留原航点编辑和执行功能。"""
        try:
            from .free_flight_preview import FreeFlightPreview
        except ImportError as exc:
            QMessageBox.warning(
                self, "自由飞行预览不可用",
                f"请在项目根目录运行 bash scripts/ground/build_free_flight.sh\n{exc}",
            )
            return
        window = self.findChild(FreeFlightPreview)
        if window is None:
            window = FreeFlightPreview(self.waypoints, self)
        window.showNormal()
        window.raise_()
        window.activateWindow()

    def _build_editor_card(self) -> Card:
        """创建航点输入与可伸缩表格：仅中间列表随面板高度变长。"""
        card = Card(
            "航点任务",
            "坐标按当前 odom/map 任务系解释；新点默认普通。\n"
            "巡检与校准可同时勾选；沿窗仅校准点使用，首个校准点忽略。",
        )
        self.editor_card = card
        self._tools_visible = True
        card.layout().setContentsMargins(10, 6, 10, 6)
        card.layout().setSpacing(6)
        card.content_layout.setSpacing(6)
        self.source_label = QLabel()
        self.source_label.setObjectName("mutedLabel")
        card.title_row.addWidget(self.source_label)
        self._source = "本地"
        self.free_flight_button = self._button("自由飞行预览", "neutral", "freeFlightPreview")
        self.free_flight_button.setProperty("compact", True)
        self.free_flight_button.setToolTip("在独立窗口预览当前航点的副本，不下发任务")
        self.free_flight_button.clicked.connect(self._open_free_flight)
        card.title_row.addWidget(self.free_flight_button)
        self.expand_button = self._button("展开全表", "neutral", "expandRoute")
        self.expand_button.setProperty("compact", True)
        self.expand_button.hide()
        card.title_row.addWidget(self.expand_button)
        card.setSizePolicy(
            QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Expanding
        )
        # 标签与输入同排：X [框] Y [框] Z [框] Yaw [框]，压缩顶部高度留给列表。
        self.coordinates_row = QWidget()
        coords = QHBoxLayout(self.coordinates_row)
        coords.setContentsMargins(0, 0, 0, 0)
        coords.setSpacing(3)
        self.x_input = self._coordinate_input(
            -WAYPOINT_HORIZONTAL_LIMIT_METERS,
            WAYPOINT_HORIZONTAL_LIMIT_METERS,
            2,
            " m",
        )
        self.y_input = self._coordinate_input(
            -WAYPOINT_HORIZONTAL_LIMIT_METERS,
            WAYPOINT_HORIZONTAL_LIMIT_METERS,
            2,
            " m",
        )
        self.z_input = self._coordinate_input(
            WAYPOINT_Z_MIN_METERS, WAYPOINT_Z_MAX_METERS, 2, " m"
        )
        self.yaw_input = self._coordinate_input(
            -WAYPOINT_YAW_LIMIT_DEGREES,
            WAYPOINT_YAW_LIMIT_DEGREES,
            1,
            " °",
        )
        self.z_input.setValue(1.0)
        for text, control in (
            ("X", self.x_input),
            ("Y", self.y_input),
            ("Z", self.z_input),
            ("Yaw", self.yaw_input),
        ):
            label = QLabel(text)
            label.setObjectName("mutedLabel")
            label.setSizePolicy(
                QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed
            )
            coords.addWidget(label, 0)
            coords.addWidget(control, 1)
        self.add_button = self._button("+", "neutral", "addWaypointButton")
        self.add_button.setProperty("compact", True)
        self.add_button.setFixedSize(self._ROW_HEIGHT, self._ROW_HEIGHT)
        self.add_button.setSizePolicy(
            QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed
        )
        self.add_button.setAccessibleName("新增航点")
        self.add_button.setToolTip("将当前 X、Y、Z、Yaw 追加到航点列表")
        self.add_button.setProperty("baseToolTip", self.add_button.toolTip())
        self.add_button.clicked.connect(self._add_waypoint)
        coords.addWidget(self.add_button, 0)
        self.add_current_button = self._icon_button(
            QIcon(str(Path(__file__).resolve().parent / "assets" / "current-location.svg")),
            "添加飞机当前实际位姿到航点列表末尾",
            "addCurrentWaypointButton",
        )
        self._current_pose_tip = self.add_current_button.toolTip()
        self.add_current_button.setProperty("compact", True)
        self.add_current_button.setFixedSize(self._ROW_HEIGHT, self._ROW_HEIGHT)
        self.add_current_button.clicked.connect(self._add_current_waypoint)
        coords.addWidget(self.add_current_button, 0)
        # stretch=0：坐标与添加操作固定为单行，把纵向空间留给表格。
        card.content_layout.addWidget(self.coordinates_row)

        self.table = WaypointDropTable()
        self.table.set_editable(True)
        coordinate_delegate = WaypointCoordinateDelegate(self)
        for column in range(1, 5):
            self.table.setItemDelegateForColumn(column, coordinate_delegate)
        self.table.setItemDelegateForColumn(7, WaypointTagDelegate(self))
        self.table.setToolTip(
            "单击校准点 Tag ID展开航线标记，双击数值编辑；"
            "巡检抓拍上报、校准执行 Tag 修正，两者可同时勾选；支持拖入 CSV 文件"
        )
        self.table.setProperty("baseToolTip", self.table.toolTip())
        self.table.setAccessibleDescription(
            "当前 odom/map 航点列表；可独立勾选巡检、校准和沿窗；"
            "双击数值即时修改；支持拖入一个 CSV 文件并在确认后替换列表"
        )
        # 取消固定最大高度，使中间列表成为唯一纵向伸缩区。
        self.table.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding
        )
        self.table.itemChanged.connect(self._waypoint_item_changed)
        self.table.tag_changed.connect(
            lambda tag_id: self._draft_changed(f"已修改航线 Tag {tag_id}，未写入机载标记表")
        )
        self.table.itemSelectionChanged.connect(self._update_local_controls)
        self.table.files_dropped.connect(self.files_dropped.emit)
        card.content_layout.addWidget(self.table, 1)
        self.properties_row = QWidget()
        compact = QHBoxLayout(self.properties_row)
        compact.setContentsMargins(0, 0, 0, 0)
        self.properties_label = QLabel()
        compact.addWidget(self.properties_label)
        self.property_checks = {}
        for field, title in zip(BOOLEAN_FIELDS.values(), ("巡检", "校准", "沿窗")):
            check = QCheckBox(title)
            check.clicked.connect(lambda checked, key=field: self._edit_waypoint_attribute(
                self.table.currentRow(), key, checked
            ))
            self.property_checks[field] = check
            compact.addWidget(check)
        compact.addWidget(QLabel("Tag ID"))
        self.property_tag = QLineEdit()
        self._property_row = -1
        self.property_tag.installEventFilter(self)
        self.property_tag.setAccessibleName("选中航点的 Tag ID")
        self.property_tag.setValidator(TagValidator(self.property_tag))
        self.property_tag.setMaximumWidth(132)
        self.property_tag.textEdited.connect(lambda text: self._edit_waypoint_attribute(
            self.table.currentRow(), "calibration_tag_id", int(text)
        ) if self.property_tag.hasAcceptableInput() else None)
        compact.addWidget(self.property_tag)
        card.content_layout.addWidget(self.properties_row)
        self.table.compact_changed.connect(self._sync_properties)

        self.controls_row = QWidget()
        controls = QHBoxLayout(self.controls_row)
        controls.setContentsMargins(0, 0, 0, 0)
        # 七个紧凑操作在面板最小宽度下也需完整显示文字；多余宽度仍由中间 stretch 吸收。
        controls.setSpacing(4)
        assets = Path(__file__).resolve().parent / "assets"
        self.up_button = self._icon_button(
            QIcon(str(assets / "chevron-up.svg")),
            "上移选中航点",
            "moveWaypointUpButton",
        )
        self.down_button = self._icon_button(
            QIcon(str(assets / "chevron-down.svg")),
            "下移选中航点",
            "moveWaypointDownButton",
        )
        self.remove_button = self._icon_button(
            QIcon(str(assets / "minus-red.svg")),
            "删除选中航点",
            "removeWaypointButton",
        )
        self.clear_button = self._button("清空", "danger", "clearWaypointButton")
        self.clear_button.setToolTip("清空全部本地航点")
        self.clear_button.setProperty("baseToolTip", self.clear_button.toolTip())
        self.remove_button.clicked.connect(self._remove_selected)
        self.up_button.clicked.connect(lambda: self._move_selected(-1))
        self.down_button.clicked.connect(lambda: self._move_selected(1))
        self.clear_button.clicked.connect(self.clear_requested)
        for button in (
            self.up_button,
            self.down_button,
            self.remove_button,
            self.clear_button,
        ):
            button.setProperty("compact", True)
            controls.addWidget(button)
        controls.addStretch(1)
        self.import_button = self._button(
            "导入 CSV", "neutral", "importWaypointButton"
        )
        self.import_button.setProperty("compact", True)
        self.import_button.setToolTip(
            "从一个 CSV 文件导入航点和 Tag 参数，替换当前航线。兼容旧航点 CSV，不写入机载标记表"
        )
        self.import_button.setProperty("baseToolTip", self.import_button.toolTip())
        self.import_button.setAccessibleName("从文件导入航点")
        self.import_button.clicked.connect(self.import_file_requested)
        controls.addWidget(self.import_button)
        self.export_button = self._button(
            "导出 CSV", "neutral", "exportWaypointButton"
        )
        self.export_button.setProperty("compact", True)
        self.export_button.setToolTip(
            "将当前航点、巡检、校准、沿窗属性和引用的 Tag 参数一并导出为 CSV 文件"
        )
        self.export_button.setProperty("baseToolTip", self.export_button.toolTip())
        self.export_button.setAccessibleName("导出当前航点列表到文件")
        self.export_button.clicked.connect(self.export_file_requested)
        controls.addWidget(self.export_button)
        # stretch=0：排序/清空条贴在表格下方、随卡片但不抢高度。
        card.content_layout.addWidget(self.controls_row)

        # Card 外层默认不给 content 伸缩；仅本卡让 content 吃掉多余高度。
        card_root = card.layout()
        if isinstance(card_root, QVBoxLayout):
            for index in range(card_root.count()):
                item = card_root.itemAt(index)
                if item is not None and item.layout() is card.content_layout:
                    card_root.setStretch(index, 1)
                    break

        self._update_local_controls()
        return card

    def _build_execution_card(self) -> Card:
        """策略与参数靠左，发送入口固定在右侧。"""
        card = Card("")
        card.setSizePolicy(
            QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Maximum
        )
        card.layout().setContentsMargins(10, 6, 10, 6)
        card.content_layout.setSpacing(5)
        action_row = self.action_row = QHBoxLayout()
        action_row.setSpacing(6)
        self.send_button = self._button(
            "发送并执行航点", "primary", "sendWaypointButton"
        )
        self.send_button.setProperty("compact", True)
        self.send_button.clicked.connect(self._emit_send_requested)
        card.content_layout.addLayout(action_row)
        # 平时隐藏说明行；校准进度与可靠拒绝/失败结果必须在执行卡内可见。
        self.status_label = ElidedLabel()
        self.status_label.setTextFormat(Qt.TextFormat.PlainText)
        self.status_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.status_label.setObjectName("mutedLabel")
        self.status_label.setWordWrap(False)
        card.content_layout.addWidget(self.status_label)
        self.status_label.hide()

        self.parameters_button = ModuleButton("轨迹跟踪 ▸")
        self.parameters_button.setAccessibleName("航点参数")
        self.parameters_button.setProperty("compact", True)
        self.parameters_button.setCheckable(True)
        self.parameters_button.setObjectName("parametersButton")
        self.parameters = QWidget()
        self.parameters.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Maximum)
        fields = QVBoxLayout(self.parameters)
        fields.setContentsMargins(0, 0, 0, 0)
        self.editor_card.content_layout.addWidget(self.parameters)
        self.parameters.hide()
        # 策略保持直接可选。收起时只需一行，完整组合由提示和展开区提供。
        self.strategy_combo = DownwardComboBox()
        self.strategy_combo.setObjectName("waypointStrategyCombo")
        self.strategy_combo.setToolTip(
            "起飞前锁定策略。巡线仅在可靠黑线或其延长线上横向修正，"
            "无可靠参考时按直线飞行，不提供避障。避障制动等待超时后原地降落。"
        )
        self.strategy_combo.setProperty("baseToolTip", self.strategy_combo.toolTip())
        for strategy in WaypointFlightStrategy:
            self.strategy_combo.addItem(strategy.label, strategy)
        self.strategy_combo.setCurrentIndex(0)
        self.strategy_combo.setAccessibleName("飞行策略")
        self.strategy_combo.setMinimumWidth(113)
        action_row.addWidget(self.tools_button)
        self.strategy_label = QLabel("飞行策略")
        action_row.addWidget(self.strategy_label)
        action_row.addWidget(self.strategy_combo)
        action_row.addWidget(self.parameters_button)
        action_row.addStretch(1)
        self.tag_search = tag_search_checkbox()
        action_row.addWidget(self.tag_search)
        action_row.addWidget(self.send_button)

        self.mode_combo = DownwardComboBox()
        self.mode_combo.setObjectName("waypointTrackingModeCombo")
        self.mode_combo.setAccessibleName("跟踪模式")
        self.mode_combo.setToolTip(
            "轨迹跟踪按时间生成参考。直线和巡线也可选择路径跟随，按当前位置沿路径前进。"
        )
        self.mode_combo.setProperty("baseToolTip", self.mode_combo.toolTip())
        self.mode_combo.addItem("轨迹跟踪")
        self.mode_combo.addItem(
            WaypointReferenceGenerator.PATH_FOLLOW.label, WaypointReferenceGenerator.PATH_FOLLOW
        )
        self._path_mode_index = self.mode_combo.findData(WaypointReferenceGenerator.PATH_FOLLOW)

        self.reference_combo = DownwardComboBox()
        self.reference_combo.setObjectName("waypointReferenceGeneratorCombo")
        self.reference_combo.setToolTip(
            "选择航点到连续位置/速度/加速度参考的生成方式；参数位于 control.yaml。"
        )
        self.reference_combo.setProperty("baseToolTip", self.reference_combo.toolTip())
        # 规划器轨迹只读，路径跟随由跟踪模式选择，均不属于轨迹生成参数。
        for generator in (
            WaypointReferenceGenerator.STEP_POSITION,
            WaypointReferenceGenerator.SECOND_ORDER_FILTER,
            WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE,
            WaypointReferenceGenerator.JERK_LIMITED_S_CURVE,
        ):
            self.reference_combo.addItem(generator.label, generator)
        # GUI 默认使用当前推荐的连续梯形速度参考；协议的未知值回退仍保留基线。
        self.reference_combo.setCurrentIndex(
            WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE.value
        )

        self.tracking_combo = DownwardComboBox()
        self.tracking_combo.setObjectName("waypointTrackingControllerCombo")
        self.tracking_combo.setToolTip(
            "位置 PD+DOB 保留基线；轨迹 PD+DOB 使用独立低带宽增益和加速度前馈。"
        )
        self.tracking_combo.setProperty("baseToolTip", self.tracking_combo.toolTip())
        for controller in WaypointTrackingController:
            self.tracking_combo.addItem(controller.label, controller)
        self.tracking_combo.setCurrentIndex(
            WaypointTrackingController.TRAJECTORY_PD_DOB.value
        )

        selection_row = QHBoxLayout()
        selection_row.setSpacing(8)
        self._trajectory_fields = []
        for label_text, combo, stretch in (
            ("跟踪模式", self.mode_combo, 3),
            ("命令生成", self.reference_combo, 4),
            ("跟踪控制", self.tracking_combo, 5),
        ):
            field = QWidget()
            column = QVBoxLayout(field)
            column.setContentsMargins(0, 0, 0, 0)
            column.setSpacing(4)
            label = QLabel(label_text)
            label.setObjectName("waypointMethodLabel")
            label.setBuddy(combo)
            combo.setSizePolicy(
                QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed
            )
            combo.setMinimumWidth(0)
            column.addWidget(label)
            column.addWidget(combo)
            selection_row.addWidget(field, stretch)
            if combo is not self.mode_combo:
                self._trajectory_fields.append(field)
        self.path_description = QLabel("沿程按设定速度前进，横向按位置纠偏。\n不追赶时间进度。")
        self.path_description.setObjectName("mutedLabel")
        self.path_description.setWordWrap(True)
        selection_row.addWidget(self.path_description, 9)
        self.path_description.hide()
        fields.addLayout(selection_row)
        self.guard_fields = self._build_motion_guard()
        fields.addWidget(self.guard_fields)
        backend_fields = QWidget()
        self._trajectory_fields.append(backend_fields)
        backend_row = QHBoxLayout(backend_fields)
        backend_row.setContentsMargins(0, 0, 0, 0)
        backend_row.setSpacing(8)
        backend_row.addWidget(QLabel("规划后端"))
        self.backend_combo = DownwardComboBox()
        self.backend_combo.setObjectName("avoidanceBackendCombo")
        self.backend_combo.addItem("CPU", "cpu")
        self.backend_combo.addItem("FPGA 加速", "fpga")
        self.backend_combo.model().item(1).setEnabled(False)
        self.backend_combo.setEnabled(False)
        backend_row.addWidget(self.backend_combo)
        self.backend_status_label = QLabel("CPU 默认 · 可选模块未连接")
        self.backend_status_label.setObjectName("mutedLabel")
        self.backend_status_label.setWordWrap(True)
        backend_row.addWidget(self.backend_status_label, 1)
        fields.addWidget(backend_fields)
        self.strategy_combo.currentIndexChanged.connect(self._apply_strategy_constraints)
        self.mode_combo.currentIndexChanged.connect(self._apply_strategy_constraints)
        for combo in (
            self.strategy_combo, self.mode_combo, self.tracking_combo, self.reference_combo, self.motion_guard_combo,
        ):
            combo.currentTextChanged.connect(self._summarize_parameters)
        self._summarize_parameters()
        return card

    def _build_motion_guard(self) -> QWidget:
        """直线和巡线共用保护选择，独立于轨迹生成和跟踪参数。"""
        fields = QWidget()
        row = QHBoxLayout(fields)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        combo = self.motion_guard_combo = DownwardComboBox()
        combo.setObjectName("waypointMotionGuardCombo")
        combo.setAccessibleName("运动保护")
        combo.setPlaceholderText("未知")
        combo.setToolTip(
            "直线和巡线可用，起飞后锁定。仅监测时只报告异常，正式启用后可限制追赶和制动。"
            "三种设置都保留路径跟随原有的限速与停滞制动。"
        )
        combo.setProperty("baseToolTip", combo.toolTip())
        for mode in (MotionGuardMode.OFF, MotionGuardMode.MONITOR, MotionGuardMode.ENFORCE):
            combo.addItem(mode.label, mode)
        combo.setCurrentIndex(combo.findData(MotionGuardMode.MONITOR))
        label = QLabel("运动保护")
        label.setBuddy(combo)
        row.addWidget(label)
        row.addWidget(combo)
        self.motion_guard_summary = ElidedLabel()
        self.motion_guard_summary.setObjectName("mutedLabel")
        row.addWidget(self.motion_guard_summary, 1)
        return fields

    def _summarize_parameters(self) -> None:
        """收起参数时仍显示实际选择及飞行锁。"""
        mode = self.mode_combo.currentText()
        arrow = "▾" if self.parameters_button.isChecked() else "▸"
        set_text_if_changed(self.parameters_button, f"{mode} {arrow}")
        labels = [self.strategy_combo.currentText(), mode]
        if self._path_selected():
            labels.append("沿程速度 + 横向位置控制")
        else:
            labels.extend((self.reference_combo.currentText(), self.tracking_combo.currentText()))
        if not self.selected_strategy().requires_avoidance:
            guard = self.selected_motion_guard()
            summary = self._guard_readback or {
                MotionGuardMode.MONITOR: "只报告异常，不干预飞行",
                MotionGuardMode.OFF: "不监测运动异常",
                MotionGuardMode.ENFORCE: "检测到异常时可制动",
            }[guard]
            if self._path_selected() and guard in (MotionGuardMode.MONITOR, MotionGuardMode.OFF):
                summary += " · 保留路径自身制动"
            labels.append(f"运动保护 · {self._guard_readback or guard.description}")
            set_text_if_changed(self.motion_guard_summary, summary)
            set_tooltip_if_changed(self.motion_guard_summary, summary)
        if self._locked_configuration:
            labels.append("已锁定")
        self.parameters_button.set_hint("  ·  ".join(labels) + "\n点击查看航点参数")

    def update_backend(
        self, backend: AvoidanceBackendSnapshot, *, can_switch: bool, switching: str | None,
    ) -> None:
        """只投影管理器实际后端，独立展示硬件、CPU 回退和 MOCK 来源。"""
        self.backend_combo.blockSignals(True)
        self.backend_combo.setCurrentIndex(1 if backend.backend == "fpga" else 0)
        self.backend_combo.blockSignals(False)
        self.backend_combo.model().item(1).setEnabled(
            backend.manager_available and backend.available
        )
        self.backend_combo.setEnabled(can_switch)
        if not backend.manager_available:
            detail = (
                f"{backend.backend.upper()} 最后选择 · 状态未知"
                if backend.backend == "fpga" or math.isfinite(backend.age_seconds)
                else "CPU 默认 · 可选管理器不可用"
            )
        else:
            source = backend.source.strip() or "尚无求解结果"
            if "mock" in source.lower():
                source = f"MOCK 模拟 ({source})"
            elif backend.backend == "fpga" and ("cpu" in source.lower() or source.lower() in {"direct", "deterministic"}):
                source = f"CPU 回退 ({source})"
            detail = f"{backend.backend.upper()} 模式 · {'就绪' if backend.ready else '未就绪'} · 来源 {source}"
        if backend.error and (backend.manager_available or math.isfinite(backend.age_seconds)):
            detail += f" · {backend.error}"
        if switching:
            detail = f"正在切换 {switching.upper()}… · 当前 {backend.backend.upper()}"
        set_text_if_changed(self.backend_status_label, detail)
        tip = backend.error
        if backend.manager_available:
            tip = (f"机载实际后端：{backend.backend.upper()}；实际求解来源：{backend.source or '尚无结果'}。\n"
                   "仅落地、未解锁且无任务时可切换；FPGA 板卡在主动切换时检测。\n" + tip)
        set_tooltip_if_changed(self.backend_combo, tip)
        set_tooltip_if_changed(self.backend_status_label, tip)

    def _apply_strategy_constraints(self) -> None:
        """避障保留原轨迹约束，路径模式保留但隐藏上次的轨迹参数。"""
        strategy = self.selected_strategy()
        automatic = strategy is WaypointFlightStrategy.AVOID
        obstacle = strategy.requires_avoidance
        if obstacle and not self._locked_configuration:
            with QSignalBlocker(self.mode_combo):
                self.mode_combo.setCurrentIndex(0)
        path = self._path_selected()
        self.mode_combo.model().item(self._path_mode_index).setEnabled(not obstacle and not self._path_error)
        self.mode_combo.setEnabled(self._configuration_enabled and not obstacle)
        self.guard_fields.setHidden(obstacle)
        self.motion_guard_combo.setEnabled(self._configuration_enabled and not obstacle)
        if obstacle:
            with QSignalBlocker(self.motion_guard_combo):
                self.motion_guard_combo.setCurrentIndex(self.motion_guard_combo.findData(MotionGuardMode.MONITOR))
            set_tooltip_if_changed(self.mode_combo, "避障策略固定使用轨迹跟踪。")
        elif self._configuration_enabled:
            set_tooltip_if_changed(self.mode_combo, self._path_error or self.mode_combo.property("baseToolTip"))
        self.path_description.setVisible(path)
        for field in self._trajectory_fields:
            field.setHidden(path)
        if not self._locked_configuration and (
                automatic or (obstacle and self.selected_reference_generator()
                              is WaypointReferenceGenerator.STEP_POSITION)):
            # 自动避障的输入值 2 仍供机载原有 yaw 管理；实际 xyz 由规划器接管。
            self.reference_combo.setCurrentIndex(
                WaypointReferenceGenerator.TRAPEZOIDAL_PROFILE.value
            )
        if obstacle and not self._locked_configuration:
            self.tracking_combo.setCurrentIndex(
                WaypointTrackingController.TRAJECTORY_PD_DOB.value
            )
        for index in range(self.reference_combo.count()):
            generator = self.reference_combo.itemData(index)
            self.reference_combo.setItemText(index, (
                WaypointReferenceGenerator.PLANNER_TRAJECTORY.label
                if automatic and generator == self.selected_reference_generator()
                else generator.label
            ))
        step_item = self.reference_combo.model().item(0)
        step_item.setEnabled(not obstacle)
        self.reference_combo.setEnabled(self._configuration_enabled and not automatic and not path)
        self.tracking_combo.setEnabled(self._configuration_enabled and not obstacle and not path)
        if obstacle:
            set_tooltip_if_changed(self.tracking_combo, "避障固定使用轨迹 PD+DOB，起飞后锁定配置。")
        if automatic:
            set_tooltip_if_changed(self.reference_combo, "直接执行规划器带时间轨迹；保留梯形参考参数管理偏航。")

    def selected_strategy(self) -> WaypointFlightStrategy:
        """返回当前下拉框选中的航点飞行策略。"""
        data = self.strategy_combo.currentData()
        if isinstance(data, WaypointFlightStrategy):
            return data
        return WaypointFlightStrategy.from_value(data)

    def _path_selected(self) -> bool:
        """路径模式在原三项协议中占用独立的参考类型。"""
        return self.mode_combo.currentData() == WaypointReferenceGenerator.PATH_FOLLOW

    def selected_reference_generator(self) -> WaypointReferenceGenerator:
        """返回解除武装阶段选定的航点命令生成方式。"""
        if self._path_selected():
            return WaypointReferenceGenerator.PATH_FOLLOW
        data = self.reference_combo.currentData()
        if isinstance(data, WaypointReferenceGenerator):
            return data
        return WaypointReferenceGenerator.from_value(data)

    def selected_tracking_controller(self) -> WaypointTrackingController:
        """返回解除武装阶段选定的航点跟踪控制方式。"""
        if self._path_selected():
            return WaypointTrackingController.TRAJECTORY_PD_DOB
        data = self.tracking_combo.currentData()
        if isinstance(data, WaypointTrackingController):
            return data
        return WaypointTrackingController.from_value(data)

    def selected_motion_guard(self) -> MotionGuardMode | int:
        """避障沿用协议零值。未知锁值必须交给提交检查，禁止静默改成监测。"""
        if self.selected_strategy().requires_avoidance:
            return MotionGuardMode.MONITOR
        if self._locked_guard is not None:
            return self._locked_guard
        return self.motion_guard_combo.currentData()

    def _emit_send_requested(self) -> None:
        """原子发出航点和飞行前锁定的四项选择。"""
        self.send_requested.emit(
            tuple(self._waypoints),
            self.selected_strategy(),
            self.selected_reference_generator(),
            self.selected_tracking_controller(),
            self.selected_motion_guard(),
        )

    @staticmethod
    def _coordinate_input(
        minimum: float, maximum: float, decimals: int, suffix: str
    ) -> NoWheelDoubleSpinBox:
        """创建带窄型步进箭头和可见单位的紧凑航点输入。"""
        control = NoWheelDoubleSpinBox()
        control.setRange(minimum, maximum)
        control.setDecimals(decimals)
        control.setSingleStep(0.1)
        control.setProperty("compactValueInput", True)
        control.setSuffix(suffix.strip())
        control.setToolTip(f"输入值单位：{suffix.strip()}，范围 {minimum:g} 至 {maximum:g}")
        control.setProperty("baseToolTip", control.toolTip())
        control.setKeyboardTracking(False)
        control.setProperty("waypointCoordinate", True)
        control.setFixedHeight(WaypointPanel._ROW_HEIGHT)
        control.setMinimumWidth(58)
        control.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed
        )
        return control

    @staticmethod
    def _button(text: str, role: str, object_name: str) -> QPushButton:
        """创建带稳定对象名的航点操作按钮。"""
        button = QPushButton(text)
        button.setObjectName(object_name)
        button.setProperty("role", role)
        button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        button.setSizePolicy(
            QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed
        )
        return button

    @classmethod
    def _icon_button(
        cls, icon: QIcon, tooltip: str, object_name: str
    ) -> QPushButton:
        """创建只显示图标、但保留无障碍名称和明确提示的表格操作按钮。"""
        button = cls._button("", "neutral", object_name)
        button.setIcon(icon)
        button.setIconSize(QSize(16, 16))
        button.setFixedSize(32, cls._ROW_HEIGHT)
        button.setToolTip(tooltip)
        button.setProperty("baseToolTip", tooltip)
        button.setAccessibleName(tooltip)
        return button

    @property
    def waypoints(self) -> WaypointCollection:
        """返回待上传航点的不可变副本。"""
        return tuple(self._waypoints)

    @property
    def route(self) -> Route:
        """仅快照当前航线实际引用的标记，忽略临时取消校准或改号前的草稿。"""
        ids = {p.calibration_tag_id for p in self._waypoints if p.is_calibration}
        return Route(self.waypoints, {i: tag for i, tag in self.table.tags.items() if i in ids})

    def _add_waypoint(self) -> None:
        """读取已约束数值并追加一个弧度偏航航点。"""
        waypoint = Waypoint(
            self.x_input.value(),
            self.y_input.value(),
            self.z_input.value(),
            math.radians(self.yaw_input.value()),
        )
        self._append_waypoint(waypoint)

    def update_current_pose(self, snapshot: VehicleSnapshot) -> None:
        """缓存与主 GUI 实际位姿同一帧的原始 ENU 坐标和弧度偏航。"""
        set_text_if_changed(self.editor_card.title_label, f"航点任务 · {snapshot.navigation_frame}")
        pose = snapshot.task_pose
        self._current_pose = (
            pose if snapshot.onboard_available and snapshot.connected
            and not snapshot.endpoint_conflict
            and snapshot.local_position_valid and snapshot.navigation_ready
            and all(math.isfinite(v) for v in pose)
            else None
        )
        self._current_pose_tip = (
            f"采集 {snapshot.navigation_frame} 坐标系当前位置" if self._current_pose
            else "机载发布者冲突，位姿来源不唯一，已停用采点" if snapshot.endpoint_conflict
            else "当前任务系位姿无效，请检查机载链路和定位"
        )
        self._update_add_controls()

    def _update_add_controls(self) -> None:
        """位姿刷新和列表增删都会改变添加许可，两个入口共用单次任务上限。"""
        full = len(self._waypoints) >= MAX_WAYPOINT_COUNT
        enabled = self._editing_enabled and not full
        self.add_button.setEnabled(enabled)
        self.add_current_button.setEnabled(enabled and self._current_pose is not None)
        limit = f"已达 {MAX_WAYPOINT_COUNT} 个航点上限，请先删除航点" if full else ""
        if self._editing_enabled:
            set_tooltip_if_changed(self.add_button, limit or self.add_button.property("baseToolTip"))
        set_tooltip_if_changed(self.add_current_button, limit or self._current_pose_tip)

    def _add_current_waypoint(self) -> None:
        """只追加已显示的实际位姿，不经过输入框取整或限幅。"""
        if self._editing_enabled and self._current_pose is not None:
            self._append_waypoint(self._current_pose)

    def _draft_changed(self, message: str, status: str = "") -> None:
        """草稿变更解除旧进度（含无表格行的返航），编辑日志不能覆盖执行区诊断。"""
        self.reset_progress()
        if status and self.status_label.isHidden():
            self.status_label.setText(status)
        self.waypoints_changed.emit(message)

    def _append_waypoint(self, waypoint: Waypoint | tuple[float, float, float, float]) -> None:
        """统一追加、选中末行并通知日志与预览刷新。"""
        if not self._editing_enabled or len(self._waypoints) >= MAX_WAYPOINT_COUNT:
            return
        self._waypoints.append(Waypoint(*waypoint))
        self._refresh_table(len(self._waypoints) - 1)
        self._draft_changed(
            f"已添加航点 #{len(self._waypoints)}",
            f"本地列表包含 {len(self._waypoints)} 个航点，尚未上传。",
        )

    def _edit_waypoint(self, row: int, column: int, value: float) -> None:
        """只修改目标分量并复用现有通知，让预览与待上传副本即时一致。"""
        if (not self._editing_enabled or not 0 <= row < len(self._waypoints)
                or column not in range(1, 5)):
            return
        waypoint = self._waypoints[row]
        coordinate = math.radians(value) if column == 4 else value
        previous = math.degrees(waypoint[3]) if column == 4 else waypoint[column - 1]
        # Qt 在回车时也会发出同值信号；保留未实际修改的采点/导入精度。
        if round(previous, 1 if column == 4 else 2) == value:
            return
        # 用具名替换保留类型及巡检/校准属性，不能退回四元组或普通 tuple。
        self._waypoints[row] = waypoint._replace(**{Waypoint._fields[column - 1]: coordinate})
        self.table.item(row, column).setText(
            f"{value:+.1f}" if column == 4 else f"{value:+.2f}"
        )
        self.table.measure()
        self._draft_changed(
            f"已修改航点 #{row + 1} 的 {('X', 'Y', 'Z', 'Yaw')[column - 1]}",
            f"已修改本地航点 #{row + 1}，尚未上传。",
        )

    def _waypoint_item_changed(self, item: QTableWidgetItem) -> None:
        """复选框变化只修改对应布尔字段；刷新与数值编辑不走此分支。"""
        field = BOOLEAN_FIELDS.get(item.column())
        if field is not None:
            self._edit_waypoint_attribute(
                item.row(), field, item.checkState() == Qt.CheckState.Checked
            )

    def _edit_waypoint_attribute(self, row: int, field: str, value: bool | int) -> None:
        """修改单项属性并刷新类型色，复用原有日志及预览通知。"""
        if not self._editing_enabled or not 0 <= row < len(self._waypoints):
            return
        waypoint = self._waypoints[row]
        if getattr(waypoint, field) == value:
            return
        self._waypoints[row] = waypoint._replace(**{field: value})
        if field == "calibration_tag_id":
            self.table.item(row, 7).setText(str(value))
            self.table.measure()
        else:
            column = next(key for key, name in BOOLEAN_FIELDS.items() if name == field)
            with QSignalBlocker(self.table):
                self.table.item(row, column).setCheckState(
                    Qt.CheckState.Checked if value else Qt.CheckState.Unchecked
                )
        self.table.refresh_rules(self._waypoints)
        self._sync_properties()
        self._draft_changed(
            f"已修改航点 #{row + 1} 的 {field}",
            f"已修改本地航点 #{row + 1} 的属性，尚未上传。",
        )

    def eventFilter(self, watched, event):  # noqa: N802
        """空白等中间态不触发 editingFinished，离开编辑框时仍须回显最后有效值。"""
        if watched is self.property_tag and event.type() == QEvent.Type.FocusOut:
            self._sync_properties()
        return super().eventFilter(watched, event)

    def _sync_properties(self) -> None:
        """窄表用当前行下方的同一组字段编辑；切换布局只同步显示。"""
        row = self.table.currentRow()
        valid = 0 <= row < len(self._waypoints)
        compact = self.table.compact or self.property_tag.hasFocus()
        self.expand_button.setVisible(self._tools_visible and self.table.compact)
        self.properties_row.setVisible(self._tools_visible and compact and valid)
        self.properties_row.setEnabled(self._editing_enabled)
        if not valid:
            return
        point = self._waypoints[row]
        self.properties_label.setText(f"点 {row + 1}")
        for name, check in self.property_checks.items():
            check.setChecked(getattr(point, name))
        if not self.property_tag.hasFocus() or self._property_row != row:
            self.property_tag.setText(str(point.calibration_tag_id))
        self._property_row = row

    def set_source(self, source: str) -> None:
        """明确手动上传和导出的唯一对象。"""
        self._source = source
        lock = "可编辑" if self._editing_enabled else "只读"
        self.source_label.setText("" if self._editing_enabled else lock)
        self.source_label.setVisible(self._tools_visible and bool(self.source_label.text()))
        detail = f"{source} · {len(self._waypoints)} 点 · {lock}"
        self.source_label.setToolTip(detail)
        action = "编辑" if self._editing_enabled else "只读"
        opened = self.tools_button.isChecked()
        self.tools_button.setText("返回列表" if opened else f"{action} ▸")
        hint = "收起工具，返回活动列表" if opened else "展开航点工具、导入与导出"
        self.tools_button.setToolTip(detail + "\n" + hint)

    def _remove_selected(self) -> None:
        """删除当前选中行并保持邻近选择。"""
        row = self.table.currentRow()
        if not self._editing_enabled or row < 0 or row >= len(self._waypoints):
            return
        self._waypoints.pop(row)
        if not self._waypoints:
            self.table.tags.clear()
        next_row = min(row, len(self._waypoints) - 1) if self._waypoints else None
        self._refresh_table(next_row)
        self._draft_changed(f"已删除航点 #{row + 1}")

    def _move_selected(self, offset: int) -> None:
        """将选中航点上移或下移一行。"""
        row = self.table.currentRow()
        target = row + offset
        if not self._editing_enabled or row < 0 or target < 0 or target >= len(self._waypoints):
            return
        self._waypoints[row], self._waypoints[target] = (
            self._waypoints[target],
            self._waypoints[row],
        )
        self._refresh_table(target)
        self._draft_changed(f"航点 #{row + 1} 已移动至 #{target + 1}")

    def clear_waypoints(self) -> None:
        """在主窗口完成二次确认后清空本地航点。"""
        if self._inspection_locked:
            return
        count = len(self._waypoints)
        self.tag_search.setChecked(False)
        self._waypoints.clear()
        self.table.tags.clear()
        self._refresh_table()
        self._draft_changed(f"已清空 {count} 个航点", "航点列表已清空。")

    def replace_waypoints(
        self,
        waypoints: WaypointCollection | tuple[tuple[float, float, float, float], ...],
        source_label: str,
        *,
        tags: dict[int, RouteTag] | None = None,
    ) -> None:
        """在主窗口完成文件校验与确认后原子替换本地航点列表。"""
        self.tag_search.setChecked(False)
        self._waypoints[:] = [Waypoint(*waypoint) for waypoint in waypoints]
        self.table.tags = dict(tags or {})
        self._refresh_table(0)
        count = len(self._waypoints)
        self._draft_changed(
            f"已从 {source_label} 导入 {count} 个航点",
            f"已从 {source_label} 导入 {count} 个航点，尚未上传。",
        )

    def queue_progress(
        self, ticket: int, count: int, *, source_id: str = "", lease_generation: int | None = None,
    ) -> None:
        """每次新提交都重置上轮结果，仅按新请求的点数显示等待进度。"""
        self.reset_progress(ticket, count)
        if lease_generation:
            self._progress_owner = (source_id, lease_generation)
        self.set_result("", running=True)

    def reset_progress(self, ticket: int | None = None, count: int = 0) -> None:
        """草稿修改解除旧任务进度关联，失败原因保留到下一次提交。"""
        self._progress_ticket = ticket
        self._progress_owner = ("", 0)
        self._submitted_count = count
        self._progress_tracking = False
        self._progress_completed = False
        self.completed_count = 0
        self.progress_summary = "尚未执行"
        self._result_note = ""
        # 终态成功即使缺少最终计数，也不能在另一条航线上继续展示。
        if ticket is not None or (self._result_message and not self._result_failed):
            self._result_message = ""
            self._result_failed = False
            self._progress_detail = ""
            self.status_label.clear()
            self.status_label.setToolTip("")
            self.status_label.hide()
        self.set_progress_context("")

    def _refresh_table(self, selected_row: int | None = None) -> None:
        """重建坐标、独立复选框和 Tag ID；阻断刷新信号，保留全部属性。"""
        self._property_row = -1
        self.table.populate(self._waypoints, selected_row if selected_row is not None else -1)
        self._update_local_controls()

    def _update_local_controls(self) -> None:
        """按选择行、编辑锁和列表内容更新本地操作按钮。"""
        row = self.table.currentRow()
        valid = 0 <= row < len(self._waypoints)
        self._sync_properties()
        self.set_source(self._source)
        self._update_add_controls()
        self.remove_button.setEnabled(self._editing_enabled and valid)
        self.up_button.setEnabled(self._editing_enabled and valid and row > 0)
        self.down_button.setEnabled(
            self._editing_enabled and valid and row < len(self._waypoints) - 1
        )
        self.clear_button.setEnabled(self._editing_enabled and bool(self._waypoints))
        self.import_button.setEnabled(self._editing_enabled)
        self.export_button.setEnabled(bool(self._waypoints))
        if not self._waypoints:
            self.export_button.setToolTip("请先添加或导入至少一个航点")
        else:
            self.export_button.setToolTip(
                str(self.export_button.property("baseToolTip") or "")
            )

    def apply_availability(self, state: UiAvailability, *, inspection_locked: bool = False) -> None:
        """仅在已启动仿真/实机会话时可编辑；上传仍受完整飞行门控。"""
        if self._short and self._editing_enabled and not state.waypoint_edit:
            self.tools_button.setChecked(False)
            self.parameters_button.setChecked(False)
        self._inspection_locked = inspection_locked
        self.tag_search.setEnabled(state.waypoint_edit)
        self._editing_enabled = state.waypoint_edit
        self._configuration_enabled = state.waypoint_configuration
        for control in (
            self.x_input,
            self.y_input,
            self.z_input,
            self.yaw_input,
            self.import_button,
        ):
            control.setEnabled(state.waypoint_edit)
        method_combos = (
            self.strategy_combo,
            self.mode_combo,
            self.motion_guard_combo,
            self.reference_combo,
            self.tracking_combo,
        )
        for combo in method_combos:
            combo.setEnabled(state.waypoint_configuration)
        self.table.setEnabled(state.waypoint_edit or bool(self._waypoints))
        self.table.set_editable(state.waypoint_edit)
        self.send_button.setEnabled(state.waypoint_send and not inspection_locked)
        if not state.waypoint_edit:
            edit_tip = (
                state.flight_reason
                if state.flight_reason
                else "需先启动仿真或连接机载服务"
            )
            for control in (
                self.x_input,
                self.y_input,
                self.z_input,
                self.yaw_input,
                self.add_button,
                self.remove_button,
                self.up_button,
                self.down_button,
                self.clear_button,
                self.import_button,
                self.table,
                self.send_button,
            ):
                control.setToolTip(edit_tip)
        else:
            for control in (
                self.x_input,
                self.y_input,
                self.z_input,
                self.yaw_input,
                self.remove_button,
                self.up_button,
                self.down_button,
                self.clear_button,
                self.import_button,
                self.table,
            ):
                control.setToolTip(str(control.property("baseToolTip") or ""))
            self.send_button.setToolTip(state.flight_reason)
        if state.waypoint_configuration:
            for combo in method_combos:
                combo.setToolTip(str(combo.property("baseToolTip") or ""))
        else:
            configuration_tip = (
                "起飞请求发送后禁止修改航点策略、跟踪模式、运动保护和控制参数。"
                "请在降落并解除武装后选择下一组实验配置。"
                if state.waypoint_edit
                else state.flight_reason
            )
            for combo in method_combos:
                combo.setToolTip(configuration_tip)
        self._apply_strategy_constraints()
        self._update_local_controls()

    def matches_task(self, snapshot: VehicleSnapshot) -> bool:
        """按提交者、持权代次、票号及点数关联，不用后来的持权人替换任务身份。"""
        return self._progress_ticket is not None and (
            snapshot.onboard_available and snapshot.connected and not snapshot.endpoint_conflict
            and snapshot.control_authority
            and snapshot.active_mode is FlightMode.WAYPOINT
            and snapshot.active_command_identity == (*self._progress_owner, self._progress_ticket)
            and snapshot.waypoint_count == self._submitted_count
        )

    def fail_progress(self, message: str) -> None:
        """失败后保留本次进度，冻结后续遥测并展示可靠原因。"""
        self._progress_tracking = False
        self.progress_summary = "提交被拒绝" if "拒绝" in message else "任务未完成"

    def set_progress_context(self, context: str) -> None:
        """执行区及活动列表入口共用目标、诊断和历史回执，不额外占行。"""
        self._progress_context = context
        tip = "\n".join(filter(None, (context, self.progress_summary, self._progress_detail, self._result_note)))
        set_tooltip_if_changed(self.execution_card, tip)

    def _sync_motion_guard(self, snapshot: VehicleSnapshot) -> str:
        """回读起飞锁值和实际判据。仅监测也会上报制动阶段，不能显示成已执行制动。"""
        self._guard_readback = ""
        self._locked_guard = None
        combo = self.motion_guard_combo
        if not self._locked_configuration or self.selected_strategy().requires_avoidance:
            if combo.currentIndex() < 0:
                with QSignalBlocker(combo):
                    combo.setCurrentIndex(combo.findData(MotionGuardMode.MONITOR))
            return ""
        raw = snapshot.locked_motion_guard
        self._locked_guard = raw
        if snapshot.interface_version != INTERFACE_VERSION:
            self._guard_readback = "机载协议不兼容，保护模式未确认"
        elif raw not in tuple(MotionGuardMode):
            self._guard_readback = f"未知保护模式 {raw}，请核对接口版本"
        else:
            self._locked_guard = MotionGuardMode(raw)
        with QSignalBlocker(combo):
            combo.setCurrentIndex(-1 if self._guard_readback else combo.findData(self._locked_guard))
        if self._guard_readback:
            return f"运动保护 · {self._guard_readback}"

        mode = self._locked_guard
        state = snapshot.motion_guard_state
        enforcing = mode is MotionGuardMode.ENFORCE
        phase = {
            MotionGuardState.IDLE: "待机",
            MotionGuardState.NORMAL: "正常",
            MotionGuardState.SUSPECT: "疑似异常",
            MotionGuardState.BRAKING: "正在制动" if enforcing else "达到制动条件",
            MotionGuardState.RECOVERING: "正在恢复" if enforcing else "达到恢复条件",
        }.get(state, f"未知状态 {state}")
        if mode is MotionGuardMode.OFF:
            phase = "" if state == MotionGuardState.IDLE else "状态与关闭设置不符"
        self._guard_readback = " · ".join(filter(None, (mode.description, phase, snapshot.motion_guard_detail)))
        if state in (MotionGuardState.IDLE, MotionGuardState.NORMAL):
            return ""
        return f"运动保护 · {self._guard_readback}"

    def update_progress(self, snapshot: VehicleSnapshot) -> None:
        """同步机载锁定配置，按关联的目标索引推算已完成数量。"""
        available = snapshot.onboard_available and not snapshot.endpoint_conflict
        path_error = snapshot.path_follow_error() if snapshot.onboard_available else ""
        capability_changed = self._path_error != path_error
        self._path_error = path_error
        self._locked_configuration = available and snapshot.armed and snapshot.waypoint_configuration_locked
        if self._locked_configuration:
            # 重连时恢复服务端锁值；当前悬停参考可能为阶跃，不能据此推断飞行配置。
            # Qt 区分原始整数与枚举，未知策略不得映射为直线飞行。
            strategy = (WaypointFlightStrategy(snapshot.flight_strategy)
                        if snapshot.flight_strategy in tuple(WaypointFlightStrategy) else None)
            generator = WaypointReferenceGenerator.from_value(snapshot.locked_reference_generator)
            controller = WaypointTrackingController.from_value(snapshot.locked_tracking_controller)
            path = generator is WaypointReferenceGenerator.PATH_FOLLOW
            with QSignalBlocker(self.mode_combo):
                self.mode_combo.setCurrentIndex(self._path_mode_index if path else 0)
            for combo, value in (
                (self.strategy_combo, strategy),
                (self.reference_combo, None if path else generator),
                (self.tracking_combo, None if path else controller),
            ):
                if value is not None:
                    with QSignalBlocker(combo):
                        combo.setCurrentIndex(combo.findData(value))
        if self._locked_configuration or capability_changed:
            self._apply_strategy_constraints()
        self.guard_alert = self._sync_motion_guard(snapshot)
        self._summarize_parameters()
        details = []
        if self.guard_alert:
            details.append(self.guard_alert)
        if search := tag_search_status(snapshot, self.status_label):
            details.append(search)
        linked = self.matches_task(snapshot)
        # 恢复执行不一定另发 RUNNING 回执，只清除本次任务已解除的等待。
        if (linked and self._progress_tracking and not self._progress_completed
                and snapshot.avoidance_state == 2 and self._result_message.startswith("避障制动等待：")):
            self._result_message = ""
        if available and snapshot.active_mode is FlightMode.WAYPOINT and snapshot.waypoint_count and not linked:
            details.append(f"机载目标 {snapshot.waypoint_index}/{snapshot.waypoint_count} · 本地未关联")
        if snapshot.armed and snapshot.flight_strategy not in tuple(WaypointFlightStrategy):
            details.append(f"未知机载策略 {snapshot.flight_strategy}，请核对接口版本")
        if self._path_selected() and self._path_error:
            details.append(self._path_error)
        history = ""
        if snapshot.calibration_active or snapshot.calibration_detail:
            job = f"（job: {snapshot.calibration_job_id}）" if snapshot.calibration_job_id else ""
            if snapshot.calibration_active:
                target = f"航点 #{snapshot.waypoint_index} " if snapshot.waypoint_index > 0 else ""
                details.append(f"{target}校准中{job}：{snapshot.calibration_detail or '等待校准服务状态'}")
            else:
                history = f"最近校准{job}：{snapshot.calibration_detail}"
        if self.selected_strategy() is WaypointFlightStrategy.LINE_FOLLOW:
            # 无黑线时的回退规则在策略提示中，状态栏只列出实际反馈或阻塞原因。
            reason = snapshot.strategy_error(WaypointFlightStrategy.LINE_FOLLOW) or snapshot.line_follow_detail
            if reason:
                details.append(reason)
        elif (WaypointFlightStrategy.from_value(snapshot.flight_strategy).requires_avoidance
              and (snapshot.active_mode is FlightMode.WAYPOINT or snapshot.avoidance_state
                   or snapshot.avoidance_detail)):
            # 正常到点后避障回到空闲，不能把“未启用”拼到完成回执前面。
            state = {0: "避障未启用", 1: "等待可行路线", 2: "避障执行中", 3: "避障制动", 4: "避障超时降落"}
            detail = state.get(snapshot.avoidance_state, "未知状态")
            if snapshot.avoidance_state in (1, 3):
                detail += f"（剩余 {snapshot.avoidance_wait_remaining_seconds:.1f} s）"
            details.append("：".join(filter(None, (detail, snapshot.avoidance_detail))))
        # 任务失败后普通直线模式也保留可靠结果，不能被下一帧遥测隐藏。
        if self._result_message:
            details.append(self._result_message)
        # 中断或发布者冲突时保留历史数据，禁止用残留索引更新完成数。
        if details and not available:
            details.insert(0, "机载状态不可用，以下为最近记录")
        message = "\n".join(details)
        self._progress_detail = "\n".join(filter(None, (message, history)))
        set_tooltip_if_changed(self.status_label, message)
        set_text_if_changed(self.status_label, message)
        self.status_label.setVisible(bool(message))
        if (linked and self._progress_tracking and not self._progress_completed
                and 1 <= snapshot.waypoint_index <= snapshot.waypoint_count):
            # 到达末点仍可能等待校准；只有可靠终态能确认最后一个点。
            self.completed_count = snapshot.waypoint_index - 1
            self.progress_summary = f"已完成 {self.completed_count}/{snapshot.waypoint_count}"
        self.set_progress_context(self._progress_context)

    def complete_progress(self, waypoint_index: int, waypoint_count: int) -> None:
        """用可靠成功终态补齐可能被 LAND 状态覆盖的末点。"""
        if (waypoint_count <= 0 or waypoint_index != waypoint_count
                or (self._submitted_count and waypoint_count != self._submitted_count)):
            self._progress_tracking = False
            self.progress_summary = "已结束 · 未确认最终进度"
            return
        self._progress_tracking = True
        self._progress_completed = True
        self.completed_count = waypoint_count
        self.progress_summary = f"已完成 {waypoint_count}/{waypoint_count}"

    def set_result(self, message: str, running: bool, *, completed: bool = False) -> None:
        """展示可靠命令结果，并在运行期间明确锁定上传按钮文本。"""
        # 仅在任务首次进入运行态时初始化；后续每个机载 RUNNING 结果不得
        # 把已经推进的进度短暂重置成“等待”，否则界面会每到一个点闪烁。
        if running and not self._progress_tracking:
            self._progress_tracking = True
            self._progress_completed = False
            self.completed_count = 0
            self.progress_summary = "等待机载任务进度…"
        # 常规推进已有全局状态与表格目标，手动接管后仍保留未完成进度。
        routine = running and message.startswith(("前往航点 ", "航点任务已在机载端启动，共 "))
        quiet = routine or (completed and self._progress_completed) or message in self._OPERATOR_RESULTS
        self._result_note = message if quiet else ""
        self._result_message = "" if quiet else message
        self._result_failed = bool(self._result_message and not running and not completed)
        self.status_label.setText(self._result_message)
        self.status_label.setVisible(bool(self._result_message))
        self.send_button.setText("任务执行中…" if running else "发送并执行航点")
