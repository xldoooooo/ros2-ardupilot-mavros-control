"""Edit local tape/Tag damage as a draft, with the actual ground material generator."""

from copy import deepcopy

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtGui import QPixmap
from PySide6.QtWidgets import (
    QAbstractItemView,
    QDialog,
    QHeaderView,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

from ..defects import FULL, preset, tape_length, validate_defects
from ..ground import Ground
from ..scene import DEFAULT_WIDTH
from .ui import button, combo, image_bgr, label, panel, row

KINDS = {"dust": "灰尘", "wear": "磨损", "occlusion": "遮挡"}


class DefectDialog(QDialog):
    """Return a fresh defects list on acceptance. Keep the editor's current revision intact."""

    def __init__(self, parent, obj, layer):
        super().__init__(parent)
        self.obj = deepcopy(obj)
        self.target = "tag" if layer == "tags" else "line"
        paper = self.target == "tag"
        self.length = None if paper else tape_length(obj, getattr(parent, "scene", None))
        identity = ("Tag" if paper else "胶带") + f" {obj.get('id', '')}"
        self.setWindowTitle(f"{identity} · 外观退化")
        self.resize(834, 586 if paper else 470)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(10)
        layout.addLayout(
            row(
                label(identity + "  /  局部退化", "section"),
                None,
                button("干净", lambda: self.set_items([])),
                button("轻度", lambda: self.set_items(preset(self.target, False, length_m=self.length))),
                button("重度", lambda: self.set_items(preset(self.target, True, length_m=self.length))),
                button("还原本次编辑", self.reset),
            )
        )
        axes = (
            "相对编码黑框，U 从左到右，V 从上到下。"
            if paper
            else "U 沿起点到终点的弧长，V 从前进方向的左缘到右缘。"
        )
        layout.addWidget(label(axes + "  起止范围和强度为 0～1，种子为非负整数。"))
        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["类型", "U 起", "V 起", "U 止", "V 止", "强度", "种子"])
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setAlternatingRowColors(True)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.verticalHeader().setDefaultSectionSize(36)
        self.table.cellChanged.connect(self.refresh)
        layout.addWidget(self.table, 1)
        self.remove = button("删除所选", self.delete)
        layout.addLayout(
            row(
                button("＋ 添加区域", self.add),
                self.remove,
                None,
                label("从上到下依次叠加。强度为 1 的遮挡完全不透光。"),
            )
        )
        self.warning = label("", "warning")
        self.warning.setWordWrap(True)
        layout.addWidget(self.warning)
        preview, content = panel(horizontal=True, padding=12)
        self.image = label()
        content.addWidget(self.image)
        content.addSpacing(12)
        info = QVBoxLayout()
        self.weight = label("", "section")
        info.addWidget(self.weight)
        tip = "显示编码面和留白。" if paper else "沿胶带展开并聚焦退化区，宽度已放大。"
        note = label(
            tip + "局部预览只显示本表的材质变化。地面遮挡及镜头曝光请在下视预览核对。修改后需重新导出 UE 原生层。"
        )
        note.setWordWrap(True)
        info.addWidget(note)
        info.addStretch()
        content.addLayout(info, 1)
        layout.addWidget(preview)
        self.apply = button("应用", self.accept, name="primary")
        self.apply.setDefault(True)
        layout.addLayout(row(None, button("取消", self.reject), self.apply))
        self.reset()

    def reset(self):
        self.set_items(self.obj.get("defects", []))

    def set_items(self, items):
        """Replace the current draft without parsing half-populated rows."""
        with QSignalBlocker(self.table):
            self.table.setRowCount(0)
            for item in items:
                self._insert(item)
        self.refresh()

    def _insert(self, item):
        index = self.table.rowCount()
        self.table.insertRow(index)
        select = combo(KINDS.values())
        select.setCurrentText(KINDS[item["kind"]])
        select.currentIndexChanged.connect(self.refresh)
        self.table.setCellWidget(index, 0, select)
        values = (*item.get("rect", FULL), item.get("strength", 1), item.get("seed", 0))
        for column, value in enumerate(values, 1):
            cell = QTableWidgetItem(str(value))
            cell.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            self.table.setItem(index, column, cell)
        self.table.setCurrentCell(index, 1)

    def add(self):
        with QSignalBlocker(self.table):
            self._insert({"kind": "dust", "rect": [0.25, 0.25, 0.75, 0.75], "strength": 0.5, "seed": 42})
        self.refresh()

    def delete(self):
        self.table.removeRow(self.table.currentRow())
        self.refresh()

    def _read(self):
        """Retain the user's spelling of optional defaults on unchanged rows."""
        items = []
        original = self.obj.get("defects", [])
        for i in range(self.table.rowCount()):
            kind = tuple(KINDS)[self.table.cellWidget(i, 0).currentIndex()]
            try:
                values = [float(self.table.item(i, j).text()) for j in range(1, 6)]
                seed = int(self.table.item(i, 6).text())
            except ValueError as exc:
                raise ValueError(f"第 {i + 1} 行的坐标和强度须填数字，种子须填整数。") from exc
            item = {"kind": kind, "rect": values[:4], "strength": values[4], "seed": seed}
            if i < len(original):
                expanded = {"rect": list(FULL), "strength": 1, "seed": 0} | original[i]
                if expanded == item:
                    item = deepcopy(original[i])
            items.append(item)
        validate_defects({"id": self.obj.get("id", "标记"), "defects": items})
        return items

    def refresh(self, *_):
        """Show the isolated print and distinguish a missing preview from a bad edit."""
        self.remove.setEnabled(self.table.rowCount() > 0)
        self.warning.hide()
        try:
            self.value = self._read()
        except ValueError as exc:
            self.warning.setText(str(exc))
            self.warning.show()
            self.apply.setEnabled(False)
            self.image.clear()
            self.weight.setText("请修正后再预览")
            return
        self.apply.setEnabled(True)
        try:
            if self.target == "tag":
                tag = dict(self.obj, defects=self.value, occlusion=0)
                ground = Ground({"tags": [tag]})
                pixels = ground.papers[0][0]
                weight = ground.print_weight["tags"].get(0, 1.0)
            else:
                width = self.obj.get("width", DEFAULT_WIDTH)
                line = {
                    "start": [0.0, 0.0],
                    "end": [self.length, 0.0],
                    "width": width,
                    "defects": self.value,
                    "color": self.obj.get("color", [12, 12, 12]),
                }
                ground = Ground({"lines": [line]})
                regions = [item.get("rect", FULL) for item in self.value] or [FULL]
                left = self.length * min(rect[0] for rect in regions)
                right = self.length * max(rect[2] for rect in regions)
                margin = max(width, 0.06 * (right - left))
                bounds = (left - margin, -0.7 * width, right + margin, 0.7 * width)
                pixels = ground.map_image(bounds, 410, 84)
                weight = ground.print_weight["lines"].get(0, 1.0)
            self.weight.setText(f"原始图层保留权重  {weight:.1%}")
            pixmap = QPixmap.fromImage(image_bgr(pixels))
            self.image.setPixmap(
                pixmap.scaled(
                    410, 176, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation
                )
            )
        except (OSError, ValueError) as exc:
            self.image.clear()
            self.weight.setText("预览不可用")
            self.warning.setText(str(exc))
            self.warning.show()

    def accept(self):
        self.refresh()
        if self.apply.isEnabled():
            super().accept()
