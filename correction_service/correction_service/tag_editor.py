"""标记校准面板的远端 Tag 配置表格，显式保存后才写入飞机 CSV。"""

from __future__ import annotations

import csv
import io
from pathlib import Path
from typing import Any

from PySide6.QtCore import QSize, Qt, Signal
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import (
    QAbstractItemView,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QStyledItemDelegate,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ground_station_core.qt_ui import theme
from ground_station_core.qt_ui.widgets import NoWheelDoubleSpinBox

from .config import TAG_COLUMNS, format_tag_csv, parse_tag_csv

# 与主GUI航点表格使用相同的行高和紧凑图标尺寸。
ROW_HEIGHT = theme.CONTROL_HEIGHT
# 数值控件采用宽松范围，不套用飞行航点的空间限制。
INPUT_LIMIT = 1e9


class _ParameterInput(NoWheelDoubleSpinBox):
    """沿用航点输入行为，省略显示尾零以适配五个参数同排。"""

    def textFromValue(self, value: float) -> str:
        """只压缩显示，保留设定的小数输入精度。"""
        return super().textFromValue(value).rstrip("0").rstrip(self.locale().decimalPoint())


class _TagIdItem(QTableWidgetItem):
    """以整数顺序比较 ID，避免 Qt 将编辑后的数字当字符串排序。"""

    def __lt__(self, other: QTableWidgetItem) -> bool:
        """非法草稿排在末尾，交由保存校验提示。"""
        try:
            left = (0, int(self.text()))
        except ValueError:
            left = (1, self.text())
        try:
            right = (0, int(other.text()))
        except ValueError:
            right = (1, other.text())
        return left < right


class _TextDelegate(QStyledItemDelegate):
    """保留自由数值输入，由保存操作统一给出带行号的校验错误。"""

    def createEditor(self, parent, option, index):
        """避免默认整数编辑器限制可用 Tag ID。"""
        editor = QLineEdit(parent)
        editor.setAlignment(Qt.AlignmentFlag.AlignCenter)
        return editor


class TagConfigEditor(QWidget):
    """维护未保存草稿，并异步读写当前 correction_service 的配置。"""

    completed = Signal(object, str)

    def __init__(self, client: Any, parent: QWidget | None = None) -> None:
        """构建六列表格及新增、移动、末行删除、清空和读写操作。"""
        super().__init__(parent)
        self.client = client
        self._closed = False
        self._status: dict[str, Any] = {}
        self._loaded_instance = ""
        self._requested_instance = ""
        self._pending_instance = ""
        self._busy = False
        self._dirty = False
        self._saving = False
        self._error = ""
        self._size_initialized = False
        self.completed.connect(self._on_completed)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        header = QHBoxLayout()
        title = QLabel("Tag 世界坐标")
        title.setObjectName("cardTitle")
        header.addWidget(title)
        self.connection_notice = QLabel()
        self.connection_notice.setWordWrap(True)
        self.connection_notice.setTextFormat(Qt.TextFormat.PlainText)
        self.connection_notice.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.connection_notice.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        header.addWidget(self.connection_notice, 1)
        self.reload_button = QPushButton("重新读取")
        self.reload_button.clicked.connect(self._load)
        header.addWidget(self.reload_button)
        layout.addLayout(header)
        # 文件路径由诊断区承载，读写失败和实例变化仍显示在表格旁。
        self.path_label = QLabel("等待修正服务，连接后自动读取 tag_pose.csv")
        self.path_label.setTextFormat(Qt.TextFormat.PlainText)
        self.path_label.setWordWrap(True)
        self.path_label.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.path_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self._build_table()
        layout.addWidget(self.table, 1)
        layout.addLayout(self._build_inputs())
        layout.addLayout(self._build_actions())

        self.table.setToolTip("双击单元格编辑，保存前仅修改本地草稿。")
        self.message = QLabel()
        self.message.hide()
        self.message.setTextFormat(Qt.TextFormat.PlainText)
        self.message.setWordWrap(True)
        self.message.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.message.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.message)
        self.save_button.setToolTip("保存变更会清空滑窗、候选和次数，保留已生效的修正。")
        self.table.itemSelectionChanged.connect(self._update_row_controls)
        self.table.currentCellChanged.connect(self._update_row_controls)
        self.set_service_status({})

    def _build_inputs(self) -> QGridLayout:
        """新标记各参数独占一列，保留输入精度及自动续号行为。"""
        inputs = QGridLayout()
        inputs.setHorizontalSpacing(6)
        inputs.setVerticalSpacing(3)
        self.x_input = self._parameter_input(-INPUT_LIMIT, INPUT_LIMIT, 4, 0.1, "m")
        self.y_input = self._parameter_input(-INPUT_LIMIT, INPUT_LIMIT, 4, 0.1, "m")
        self.z_input = self._parameter_input(-INPUT_LIMIT, INPUT_LIMIT, 4, 0.1, "m")
        self.yaw_input = self._parameter_input(-INPUT_LIMIT, INPUT_LIMIT, 3, 0.1, "°")
        self.size_input = self._parameter_input(0.000001, INPUT_LIMIT, 6, 0.001, "m")
        self.size_input.setValue(0.1)
        self.size_input.valueChanged.connect(self._mark_size_initialized)
        self._parameter_inputs = (
            self.x_input, self.y_input, self.z_input, self.yaw_input, self.size_input,
        )
        names = ("X (m)", "Y (m)", "Z (m)", "航向 (°)", "边长 (m)")
        for column, (name, control) in enumerate(zip(names, self._parameter_inputs)):
            label = QLabel(name)
            label.setObjectName("mutedLabel")
            label.setBuddy(control)
            control.setAccessibleName(name)
            inputs.addWidget(label, 0, column)
            inputs.addWidget(control, 1, column)
            inputs.setColumnStretch(column, 1)
        self.add_button = QPushButton("+")
        self.add_button.setObjectName("addTagButton")
        self.add_button.setFixedSize(ROW_HEIGHT, ROW_HEIGHT)
        self.add_button.setToolTip("按左侧坐标、航向和边长追加标记，ID 自动接续")
        self.add_button.setAccessibleName("添加新 Tag")
        self.add_button.clicked.connect(self._add)
        inputs.addWidget(self.add_button, 1, len(names))
        return inputs

    def _build_table(self) -> None:
        """配置按 Tag ID 升序排列，双击单元格编辑。"""
        self.table = QTableWidget(0, len(TAG_COLUMNS))
        self.table.setObjectName("tagConfigTable")
        self.table.setHorizontalHeaderLabels(("ID", "X (m)", "Y (m)", "Z (m)", "航向 (°)", "边长 (m)"))
        self.table.setItemDelegate(_TextDelegate(self.table))
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.horizontalHeader().setMinimumSectionSize(48)
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.table.horizontalHeader().setFixedHeight(ROW_HEIGHT)
        self.table.verticalHeader().setVisible(False)
        self.table.verticalHeader().setMinimumSectionSize(ROW_HEIGHT)
        self.table.verticalHeader().setDefaultSectionSize(ROW_HEIGHT)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(
            QAbstractItemView.EditTrigger.DoubleClicked | QAbstractItemView.EditTrigger.EditKeyPressed
        )
        self.table.setToolTip("单击选中整行，双击编辑；上下移动仅交换参数，Tag ID 保持升序。")
        self.table.setMinimumHeight(ROW_HEIGHT * 4 + 2)
        self.table.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.table.setAlternatingRowColors(True)
        self.table.itemChanged.connect(self._on_item_changed)
        self.table.setSortingEnabled(True)
        self.table.sortItems(0, Qt.SortOrder.AscendingOrder)
        self.table.horizontalHeader().setSectionsClickable(False)

    def _build_actions(self) -> QHBoxLayout:
        """把草稿调整与写入服务的操作分开。"""
        actions = QHBoxLayout()
        actions.setSpacing(6)
        assets = Path(theme.__file__).with_name("assets")
        self.up_button = self._icon_button(assets / "chevron-up.svg", "上移选中 Tag 的配置参数（ID 保持不变）")
        self.up_button.clicked.connect(lambda: self._move_selected(-1))
        self.down_button = self._icon_button(assets / "chevron-down.svg", "下移选中 Tag 的配置参数（ID 保持不变）")
        self.down_button.clicked.connect(lambda: self._move_selected(1))
        self.delete_button = self._icon_button(assets / "minus-red.svg", "删除最下方一行 Tag")
        self.delete_button.clicked.connect(self._delete)
        self.clear_button = QPushButton("清空草稿")
        self.clear_button.setToolTip("清空全部 Tag 草稿，保存前需至少新增一个 Tag")
        self.clear_button.clicked.connect(self._clear)
        for button in (self.up_button, self.down_button, self.delete_button):
            actions.addWidget(button)
        delete_target = QLabel("删除末行")
        delete_target.setObjectName("mutedLabel")
        actions.addWidget(delete_target)
        actions.addSpacing(6)
        actions.addWidget(self.clear_button)
        actions.addStretch(1)
        self.draft_label = QLabel("未保存")
        self.draft_label.setStyleSheet(f"color: {theme.COLORS['warning']};")
        self.draft_label.hide()
        actions.addWidget(self.draft_label)
        self.save_button = QPushButton("保存并应用")
        self.save_button.setProperty("role", "primary")
        self.save_button.clicked.connect(self._save)
        actions.addWidget(self.save_button)
        for button in (self.add_button, self.up_button, self.down_button,
                       self.delete_button, self.clear_button, self.reload_button, self.save_button):
            button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        return actions

    def set_service_status(self, status: dict[str, Any]) -> None:
        """每个服务实例首次可用时读取一次，刷新状态不覆盖编辑草稿。"""
        self._status = status
        self.draft_label.setVisible(self._dirty)
        instance = str(status.get("service_instance_id", ""))
        ready = bool(status.get("fresh") and status.get("service_available") and instance)
        if status.get("client_error"):
            notice = f"修正客户端启动失败：{status['client_error']}"
        elif not ready:
            if status.get("aircraft_available"):
                notice = "已连接飞机，修正服务不可用。"
            else:
                notice = "尚未连接修正服务。"
            notice += "配置可能过期，无法读写。"
        elif self._error:
            notice = "配置尚未同步，请查看下方提示。"
        elif self._dirty and self._loaded_instance != instance:
            notice = "草稿与当前服务实例不匹配，请重新读取。"
        elif status.get("active"):
            notice = "采样期间不能保存"
        elif status.get("application_state") == "unknown":
            notice = "应用结果待确认，暂不能保存"
        elif self._loaded_instance == instance and self.table.rowCount() == 0:
            notice = "Tag 列表为空；请新增 Tag 后保存。"
        else:
            notice = (
                f"已连接 · {self.table.rowCount()} 个标记" if self._loaded_instance == instance
                else "修正服务已连接，等待读取 Tag 配置。"
            )
        self.connection_notice.setText(notice)
        warning = (
            not ready or bool(status.get("client_error")) or bool(self._error)
            or (self._dirty and self._loaded_instance != instance)
            or bool(status.get("active")) or status.get("application_state") == "unknown"
            or (self._loaded_instance == instance and self.table.rowCount() == 0)
        )
        color = theme.COLORS["warning" if warning else "success"]
        style = f"color: {color};"
        if self.connection_notice.styleSheet() != style:
            self.connection_notice.setStyleSheet(style)
        can_save = (ready and instance == self._loaded_instance
                    and self.table.rowCount() > 0
                    and not status.get("active") and status.get("application_state") != "unknown")
        self.save_button.setEnabled(can_save and not self._busy)
        self.reload_button.setEnabled(ready and not self._busy)
        for widget in (self.table, self.add_button, *self._parameter_inputs):
            widget.setEnabled(not self._busy)
        self._update_row_controls()
        if ready and instance != self._requested_instance and not self._busy:
            self._requested_instance = instance
            if self._dirty or self.table.state() == QAbstractItemView.State.EditingState:
                self._show_message("服务实例已改变。草稿已保留，请重新读取当前飞机配置后再保存。")
            else:
                self._request(save=False)

    def shutdown(self) -> None:
        """服务上下文即将关闭。丢弃待处理的读取回执，避免实例切换触发重读。"""
        self._closed = True
        self.setEnabled(False)

    def _load(self) -> None:
        """获得用户确认后再用服务端配置替换本地草稿。"""
        self.reload_button.setFocus()
        if self._dirty:
            answer = QMessageBox.warning(
                self,
                "重新读取 Tag 配置",
                "读取成功后将替换本地未保存的草稿。确定继续吗？",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
                QMessageBox.StandardButton.Cancel,
            )
            if answer != QMessageBox.StandardButton.Yes or not self.reload_button.isEnabled():
                return
        self._request(save=False)

    def _request(self, *, save: bool, text: str = "") -> None:
        """将文件操作交给 ROS 线程，Qt 主线程只维护编辑状态。"""
        if self._closed or (save and not self.save_button.isEnabled()):
            return
        self._busy = True
        self._saving = save
        self._pending_instance = str(self._status.get("service_instance_id", ""))
        self._error = ""
        self._show_message("正在保存并应用…" if save else "正在读取飞机 tag_pose.csv…")
        self.set_service_status(self._status)
        self.client.request_tags(
            save=save, csv=text,
            service_instance_id=self._loaded_instance,
            window_revision=int(self._status.get("window_revision", 0)),
            callback=lambda payload, error: self.completed.emit(payload, error),
        )

    def _on_completed(self, payload: dict[str, Any], error: str) -> None:
        """只在 ACK 成功后用服务端回读替换草稿并显示真实文件路径。"""
        if self._closed:
            return
        self._busy = False
        # 轮询期间服务可能已更换。旧实例回读不能覆盖新会话或草稿。
        if not error and (
            self._pending_instance != self._status.get("service_instance_id")
            or self._pending_instance != payload.get("service_instance_id")
        ):
            self._error = "服务实例已更换。旧回执不代表当前配置，请重新读取核对。"
            self._show_message(self._error)
            self.set_service_status(self._status)
            return
        if not error:
            self.path_label.setText(str(payload.get("config_path", "")))
            self.path_label.setToolTip(self.path_label.text())
            try:
                tags = parse_tag_csv(str(payload.get("csv", "")))
            except ValueError as exc:
                error = str(exc)
        if error:
            self._error = f"Tag 配置{'保存' if self._saving else '读取'}失败：{error}"
            self._show_message(self._error)
        else:
            self._error = ""
            self._populate(format_tag_csv(tags))
            if not self._size_initialized:
                self.size_input.setValue(next(iter(tags.values())).size_m)
                self._size_initialized = True
            self._loaded_instance = str(payload.get("service_instance_id", ""))
            # 读取成功已在表头显示标记数量，保存回执仍需说明窗口是否被重置。
            self._show_message(str(payload.get("message", "")) if self._saving else "")
            self._dirty = False
        self.set_service_status(self._status)

    def _populate(self, text: str) -> None:
        """将已验证的 CSV 按数值 ID 排序显示，保留浮点精度。"""
        rows = list(csv.reader(io.StringIO(text)))[1:]
        self.table.blockSignals(True)
        self.table.setSortingEnabled(False)
        self.table.setRowCount(len(rows))
        for row, values in enumerate(rows):
            for column, value in enumerate(values):
                item = _TagIdItem(value) if column == 0 else QTableWidgetItem(value)
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                item.setToolTip(value)
                self.table.setItem(row, column, item)
        self.table.setSortingEnabled(True)
        self.table.horizontalHeader().setSectionsClickable(False)
        self.table.sortItems(0, Qt.SortOrder.AscendingOrder)
        self.table.blockSignals(False)
        self._update_row_controls()

    def _show_message(self, text: str) -> None:
        """只在读写过程、回执或错误需要提示时占用表格下方一行。"""
        self.message.setText(text)
        self.message.setVisible(bool(text))

    def _mark_dirty(self) -> None:
        """在保存按钮旁提示草稿，避免每次编辑都挤占表格空间。"""
        self._dirty = True
        self.draft_label.show()
        if not self._error:
            self._show_message("")

    def _on_item_changed(self, item: QTableWidgetItem) -> None:
        """编辑结束后按数值 ID 重排，非法输入保留到保存时提示。"""
        if item.toolTip() != item.text():
            self.table.blockSignals(True)
            item.setToolTip(item.text())
            self.table.blockSignals(False)
        if item.column() == 0:
            self.table.sortItems(0, Qt.SortOrder.AscendingOrder)
        self._mark_dirty()

    def _csv(self) -> str:
        """收集所有行，交由与服务端相同的解析器检查。"""
        stream = io.StringIO(newline="")
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(TAG_COLUMNS)
        for row in range(self.table.rowCount()):
            writer.writerow([self.table.item(row, column).text()
                             if self.table.item(row, column) else ""
                             for column in range(len(TAG_COLUMNS))])
        return stream.getvalue()

    def _save(self) -> None:
        """拒绝重复 ID、非有限坐标及非正尺寸，错误不丢失草稿。"""
        # 先提交仍处于编辑状态的单元格，再读取其模型值。
        self.save_button.setFocus()
        try:
            text = format_tag_csv(parse_tag_csv(self._csv()))
        except ValueError as exc:
            self._error = f"未保存：{exc}"
            self._show_message(self._error)
            self.set_service_status(self._status)
            return
        self._request(save=True, text=text)

    @staticmethod
    def _parameter_input(
        minimum: float, maximum: float, decimals: int, step: float, unit: str,
    ) -> NoWheelDoubleSpinBox:
        """复用航点数值组件和紧凑样式，滚轮不改值且小窗口允许收缩。"""
        control = _ParameterInput()
        control.setRange(minimum, maximum)
        control.setDecimals(decimals)
        control.setSingleStep(step)
        # 单位由说明和表头展示，给五项同排的数值留出宽度。
        control.setToolTip(f"输入值单位：{unit}")
        control.setProperty("compactValueInput", True)
        control.setProperty("waypointCoordinate", True)
        control.setKeyboardTracking(False)
        control.setFixedHeight(ROW_HEIGHT)
        control.setMinimumWidth(58)
        control.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
        return control

    def _mark_size_initialized(self, _value: float) -> None:
        """用户改过边长后，首次连接也不再覆盖该输入。"""
        self._size_initialized = True

    @staticmethod
    def _icon_button(path: Path, tooltip: str) -> QPushButton:
        """使用主GUI相同的SVG、尺寸及反馈样式创建紧凑表格按钮。"""
        button = QPushButton()
        button.setProperty("tableIcon", True)
        button.setIcon(QIcon(str(path)))
        button.setIconSize(QSize(16, 16))
        button.setFixedSize(32, ROW_HEIGHT)
        button.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        button.setToolTip(tooltip)
        button.setAccessibleName(tooltip)
        return button

    def _update_row_controls(self, *_args: Any) -> None:
        """按选中行、列表数量及请求状态启用移动、末行删除和清空。"""
        row = self.table.currentRow()
        count = self.table.rowCount()
        selected = bool(self.table.selectionModel().selectedRows())
        self.up_button.setEnabled(not self._busy and selected and row > 0)
        self.down_button.setEnabled(not self._busy and selected and 0 <= row < count - 1)
        self.delete_button.setEnabled(not self._busy and count > 0)
        self.clear_button.setEnabled(not self._busy and count > 0)

    def _move_selected(self, offset: int) -> None:
        """仅交换两行的五项配置参数，ID作为行编号留在原位。"""
        self.table.setFocus()
        row = self.table.currentRow()
        target = row + offset
        if row < 0 or not 0 <= target < self.table.rowCount():
            return
        self.table.blockSignals(True)
        for column in range(1, len(TAG_COLUMNS)):
            current_item = self.table.takeItem(row, column)
            target_item = self.table.takeItem(target, column)
            self.table.setItem(row, column, target_item)
            self.table.setItem(target, column, current_item)
        self.table.blockSignals(False)
        self.table.setCurrentCell(target, 1)
        self.table.selectRow(target)
        self._mark_dirty()
        self._update_row_controls()

    def _add(self) -> None:
        """提交顶部输入后将五项参数作为新行追加，ID自动接续。"""
        self.table.setFocus()
        for control in self._parameter_inputs:
            control.interpretText()
        used = []
        for row in range(self.table.rowCount()):
            try:
                used.append(int(self.table.item(row, 0).text()))
            except ValueError:
                pass
        tag_id = max(used, default=-1) + 1
        values = ",".join(str(control.value()) for control in self._parameter_inputs)
        text = self._csv() + f"{tag_id},{values}\n"
        # 允许其他行暂存非法输入，新增操作不强制校验整个草稿。
        self._populate(text)
        self.table.setCurrentCell(self.table.rowCount() - 1, 1)
        self.table.selectRow(self.table.rowCount() - 1)
        self._mark_dirty()
        self.set_service_status(self._status)

    def _delete(self) -> None:
        """减号始终删除最下方一行，与当前选择无关。"""
        self.table.setFocus()
        if self.table.rowCount():
            self.table.removeRow(self.table.rowCount() - 1)
            self._mark_dirty()
        self.set_service_status(self._status)

    def _clear(self) -> None:
        """清空全部本地草稿，不立即写入飞机配置。"""
        self.table.setFocus()
        self.table.setRowCount(0)
        self._mark_dirty()
        self.set_service_status(self._status)
