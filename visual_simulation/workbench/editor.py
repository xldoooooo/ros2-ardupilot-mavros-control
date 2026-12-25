"""Scene tables, reversible geometry edits and manual FCU pose controls."""

from __future__ import annotations

import json
import math
from copy import deepcopy

import numpy as np
import yaml
from PySide6.QtCore import QSignalBlocker, Qt, Signal
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QDialog,
    QFormLayout,
    QGridLayout,
    QHeaderView,
    QPlainTextEdit,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..scene import editable_scene, generate_lines, load_scene, segment_paths
from .ui import button, combo, decimal, label, row

LAYERS = {
    "waypoints": "航点", "lines": "黑线", "tags": "Tag", "occluders": "遮挡",
    "segments": "航段", "configured_tags": "校准表", "boxes": "碰撞体", "targets": "巡检目标",
}
COLUMNS = {
    "waypoints": {"x": "X · m", "y": "Y · m", "z": "Z · m", "yaw_deg": "航向 °",
                  "tag_id": "校准 ID", "continue_window": "沿窗", "inspection": "巡检"},
    "lines": {"segment": "航段 #", "start": "起点 / 距离", "end": "终点 / 距离", "width": "宽 m",
              "offset": "左偏 m", "bend": "弯曲 m", "points": "折线坐标"},
    "tags": {"id": "ID", "x": "X · m", "y": "Y · m", "size": "边长 m", "yaw_deg": "朝向 °",
             "family": "家族", "occlusion": "遮挡率", "texture": "纹理"},
    "occluders": {"points": "顶点列表 [x, y] · m", "color": "颜色 [B, G, R]"},
    "segments": {0: "起点 #", 1: "终点 #"},
    "boxes": {"id": "ID", "kind": "种类", "center": "中心 [X,Y,Z]", "size": "尺寸 [X,Y,Z]",
              "active_s": "生效 [起,止) s", "velocity_m_s": "速度 m/s", "bays": "货架跨数", "levels": "层数"},
    "targets": {"id": "ID", "center": "中心 [X,Y,Z]", "size": "尺寸 [X,Y,Z]"},
}
COLUMNS["configured_tags"] = COLUMNS["tags"]
# Unspecified layer data stays implicit until the first edit.
HINTS = {
    "waypoints": "校准 ID 留空为普通航点。沿窗填 true / false。",
    "lines": "起终点可填 [x, y]，指定航段后填米数。空列表即无黑线。",
    "tags": "实物变动不改校准表。朝向是图案上方。遮挡率为 0 到 1。",
    "occluders": "地面多边形至少三个点。拖动顶点可改变大小。",
    "segments": "航点编号从 0 开始。缺省按相邻航点连线。",
    "configured_tags": "服务使用独立坐标。按实物更新只复制一次当前布置。",
    "boxes": "中心与尺寸用米，速度填 [vx,vy,vz]。修改厂房静态布置后需重新生成模型和地坪。",
    "targets": "合成目标中心和尺寸用米。移动目标不改变任务航点。",
}


class ConfigDialog(QDialog):
    """Edit complete YAML with validation before replacing the working copy."""

    def __init__(self, parent, title, value, validate, description):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.resize(760, 640)
        self.validate = validate
        layout = QVBoxLayout(self)
        hint = label(description)
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.editor = QPlainTextEdit(yaml.safe_dump(value, allow_unicode=True, sort_keys=False))
        self.editor.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.editor.setStyleSheet("font-family: 'DejaVu Sans Mono', 'Noto Sans CJK SC';")
        layout.addWidget(self.editor)
        self.error = label("", "warning")
        self.error.setWordWrap(True)
        layout.addWidget(self.error)
        layout.addLayout(row(None, button("取消", self.reject), button("应用", self.accept, name="primary")))

    def accept(self):
        try:
            self.value = self.validate(yaml.safe_load(self.editor.toPlainText()))
        except (ValueError, TypeError, AttributeError, KeyError, IndexError, OSError, yaml.YAMLError) as exc:
            self.error.setText(str(exc))
            return
        super().accept()


class GeneratorDialog(QDialog):
    """Sample intervals on one directed segment using the shared deterministic generator."""

    def __init__(self, parent, scene, seed):
        super().__init__(parent)
        self.setWindowTitle("生成断线")
        self.scene = scene
        self.resize(420, 350)
        layout = QFormLayout(self)
        self.segment = combo([f"#{i}     {math.dist(a, b):.3f} m"
                              for i, (a, b) in enumerate(segment_paths(scene))])
        self.coverage = decimal(50, 0, 100, 5)
        self.width = decimal(.015, .00001, 100, .001, 5)
        self.length = [decimal(v, .0001, 1000, .05, 4) for v in (.1, 1.5)]
        self.gap = [decimal(v, 0, 1000, .05, 4) for v in (.05, 1)]
        self.seed = QSpinBox()
        self.seed.setRange(0, 2**31 - 1)
        self.seed.setValue(seed)
        self.append = QCheckBox("保留已有黑线并追加")
        layout.addRow("航段", self.segment)
        layout.addRow("覆盖率 %", self.coverage)
        layout.addRow("线长范围 m", row(*self.length))
        layout.addRow("间隔范围 m", row(*self.gap))
        layout.addRow("宽度 m", self.width)
        layout.addRow("随机种子", self.seed)
        layout.addRow(self.append)
        self.error = label("", "warning")
        self.error.setWordWrap(True)
        layout.addRow(self.error)
        layout.addRow(row(button("取消", self.reject), button("生成", self.accept, name="primary")))

    def accept(self):
        try:
            self.options = {
                "segment": self.segment.currentIndex(), "seed": self.seed.value(),
                "coverage": self.coverage.value() / 100, "width": self.width.value(),
                "length_range": [v.value() for v in self.length],
                "gap_range": [v.value() for v in self.gap],
            }
            self.lines = generate_lines(self.scene, **self.options)
        except ValueError as exc:
            self.error.setText(str(exc))
            return
        super().accept()


class PosePanel(QWidget):
    """Display angles in degrees but only send ENU poses with radians to the camera."""

    moved = Signal(object)

    def __init__(self):
        super().__init__()
        grid = QGridLayout(self)
        grid.setContentsMargins(0, 0, 0, 0)
        self.controls = []
        for i, name in enumerate(("X · m", "Y · m", "Z · m", "滚转 °", "俯仰 °", "航向 °")):
            limit = 10000 if i < 3 else 360
            field = decimal(0, -limit, limit, .02 if i < 3 else 1, 3 if i < 3 else 2)
            field.valueChanged.connect(lambda: self.moved.emit(self.pose()))
            self.controls.append(field)
            grid.addWidget(label(name), i % 3, i // 3 * 2)
            grid.addWidget(field, i % 3, i // 3 * 2 + 1)
        self.level = button("水平", lambda: self.move([*self.pose()[:3], 0, 0, self.pose()[5]]))
        self.home = button("回首点")
        grid.addLayout(row(self.home, self.level), 3, 0, 1, 4)

    def pose(self):
        xyz, rpy = self.controls[:3], self.controls[3:]
        return [v.value() for v in xyz] + [math.radians(v.value()) for v in rpy]

    def move(self, pose):
        for index, (control, value) in enumerate(zip(self.controls, pose)):
            with QSignalBlocker(control):
                control.setValue(float(value) if index < 3 else math.degrees(value))
        self.moved.emit(self.pose())


def _shift_interval(scene, item, endpoint, xy):
    """Snap a dragged endpoint to a route, including a continuous chain of legs."""
    legs = segment_paths(scene)
    indices = item["segment"]
    if not isinstance(indices, list):
        indices = [indices]
    offset = 0.
    nearest = (float("inf"), 0)
    for leg in indices:
        a, b = legs[leg]
        delta = b - a
        length = np.linalg.norm(delta)
        fraction = np.clip((xy - a) @ delta / length**2, 0., 1.)
        nearest = min(nearest, (math.dist(xy, a + delta * fraction), offset + length * fraction))
        offset += length
    item[endpoint] = round(float(nearest[1]), 10)


class SceneTable(QWidget):
    """All UI mutations pass through load_scene so invalid geometry cannot leak into a run."""

    changed = Signal(object)
    selection = Signal(str, int)
    warning = Signal(str)
    go_to = Signal(object)

    def __init__(self):
        super().__init__()
        self.scene = load_scene()
        self.saved = self.scene
        self.undo_stack, self.redo_stack = [], []
        self.seed = 42
        self.cursor = [0., 0.]
        self.layers = combo(LAYERS.values())
        self.layers.currentIndexChanged.connect(self.refresh)
        self.add_button = button("新增", self.add)
        self.add_along = button("沿航段添加", lambda: self.add(along=True))
        self.generate = button("生成断线", self.generate_lines)
        self.copy = button("复制", self.duplicate)
        self.remove = button("删除", self.delete)
        self.reset = button("恢复跟随", self.restore_default)
        self.locate = button("移至此点", self.go_to_row, tip="把预览相机移到所选航点或 Tag 上方")
        self.full = button("场景 YAML", self.edit_yaml)
        self.undo = button("撤销", lambda: self.history(back=True), tip="Ctrl+Z")
        self.redo = button("重做", lambda: self.history(back=False), tip="Ctrl+Shift+Z")
        self.table = QTableWidget()
        self.table.setAlternatingRowColors(True)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.verticalHeader().setDefaultSectionSize(28)
        self.table.cellChanged.connect(self.cell_changed)
        self.table.currentCellChanged.connect(self._emit_selection)
        self.hint = label()
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        layout.addLayout(row(self.layers, self.add_button, self.add_along, self.generate, self.copy,
                             self.remove, self.reset, self.locate, None, self.undo, self.redo, self.full))
        layout.addWidget(self.table)
        layout.addWidget(self.hint)

    @property
    def layer(self):
        return tuple(LAYERS)[self.layers.currentIndex()]

    @property
    def dirty(self):
        return self.saved != self.scene

    def _items(self, scene):
        if self.layer == "configured_tags":
            return scene.get(self.layer, deepcopy(scene["tags"]))
        if self.layer == "segments":
            return scene.get("segments", [[i, i+1] for i in range(len(scene["waypoints"])-1)])
        if self.layer in ("boxes", "targets"):
            return scene.get("world", {}).get(self.layer, [])
        return scene[self.layer]

    def _store(self, scene, items):
        owner = scene.setdefault("world", {}) if self.layer in ("boxes", "targets") else scene
        owner[self.layer] = items

    def set_scene(self, scene):
        self.scene = self.saved = scene
        self.undo_stack.clear()
        self.redo_stack.clear()
        self.refresh()
        self.changed.emit(scene)

    def commit(self, proposal, *, select=None):
        """Validate and publish one atomic edit, preserving the prior valid revision on failure."""
        try:
            valid = load_scene(proposal)
        except (ValueError, KeyError, TypeError, AttributeError, IndexError, OSError) as exc:
            self.warning.emit(str(exc))
            self.refresh()
            return False
        if valid["tags"] != self.scene["tags"] and "configured_tags" not in valid:
            # Legacy scenes default to their initial layout. A physical edit
            # must not silently teach the service the new true coordinates.
            valid["configured_tags"] = deepcopy(self.scene.get("configured_tags", self.scene["tags"]))
        if valid == self.scene:
            if self.layer == "boxes" and proposal != self.scene and self.scene.get("world", {}).get("crop"):
                self.warning.emit("生成的栽培架和植株由场景 YAML 的 world.crop 控制")
            self.refresh()
            return True
        self.undo_stack.append(self.scene)
        self.undo_stack = self.undo_stack[-100:]
        self.redo_stack.clear()
        self.scene = valid
        self.refresh(select=select)
        self.changed.emit(valid)
        return True

    def history(self, back):
        source, dest = (self.undo_stack, self.redo_stack) if back else (self.redo_stack, self.undo_stack)
        if source:
            dest.append(self.scene)
            self.scene = source.pop()
            self.refresh()
            self.changed.emit(self.scene)

    def _emit_selection(self):
        index = self.table.currentRow()
        self.selection.emit(self.layer, index)
        generated = (index >= 0 and self.layer == "boxes"
                     and self._items(self.scene)[index].get("generated") == "crop")
        for widget in (self.copy, self.remove, self.locate):
            widget.setEnabled(index >= 0 and not generated)
        if self.layer == "boxes":
            self.hint.setText("栽培架和植株由「场景 YAML」中的 world.crop 生成。" if generated else HINTS["boxes"])

    def refresh(self, *_args, select=None):
        """Rebuild a small editable table from the current scene layer."""
        layer = self.layer
        items = self._items(self.scene)
        fields = COLUMNS[layer]
        self.add_along.setVisible(layer == "lines")
        self.generate.setVisible(layer == "lines")
        self.locate.setVisible(layer in ("waypoints", "tags", "configured_tags"))
        self.reset.setVisible(layer in ("segments", "configured_tags"))
        self.reset.setText("按实物更新" if layer == "configured_tags" else "恢复跟随")
        self.reset.setEnabled(layer in self.scene)
        self.undo.setEnabled(bool(self.undo_stack))
        self.redo.setEnabled(bool(self.redo_stack))
        prefix = "自动跟随  ·  " if layer == "segments" and layer not in self.scene else ""
        self.hint.setText(prefix + HINTS[layer])
        index = self.table.currentRow() if select is None else select
        with QSignalBlocker(self.table):
            table = self.table
            table.clear()
            table.setColumnCount(len(fields))
            table.setRowCount(len(items))
            table.setHorizontalHeaderLabels(list(fields.values()))
            table.setVerticalHeaderLabels([str(i) for i in range(len(items))])
            for i, item in enumerate(items):
                for j, key in enumerate(fields):
                    value = item[key] if layer == "segments" else item.get(key)
                    text = "" if value is None else (value if isinstance(value, str) else json.dumps(value))
                    cell = QTableWidgetItem(text)
                    if layer == "boxes" and item.get("generated") == "crop":
                        cell.setFlags(cell.flags() & ~Qt.ItemFlag.ItemIsEditable)
                    cell.setToolTip(f"{key}   {text}")
                    table.setItem(i, j, cell)
            table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
            if items and index >= 0:
                table.setCurrentCell(min(index, len(items)-1), 0)
        self._emit_selection()

    def select(self, layer, index):
        self.layers.setCurrentIndex(tuple(LAYERS).index(layer))
        self.table.setCurrentCell(index, 0)

    def cell_changed(self, index, col):
        layer = self.layer
        key = list(COLUMNS[layer])[col]
        value = self.table.item(index, col).text().strip()
        result = deepcopy(self.scene)
        items = self._items(result)
        self._store(result, items)
        item = items[index]
        try:
            if not value and layer != "segments":
                item.pop(key, None)
            else:
                item[key] = value if key in ("texture", "family") else yaml.safe_load(value)
        except yaml.YAMLError as exc:
            self.warning.emit(str(exc))
            self.refresh()
            return
        self.commit(result, select=index)

    def add(self, *, along=False):
        """Create ordinary objects around the map centre. All units here are metres."""
        x, y = self.cursor
        result = deepcopy(self.scene)
        layer = self.layer
        objects = self._items(result)
        if layer == "waypoints":
            item = {"x": x, "y": y, "z": 1.5, "yaw_deg": 0}
        elif layer == "lines":
            if along:
                legs = segment_paths(result)
                if not legs:
                    self.warning.emit("请先添加至少两处航点")
                    return
                item = {"segment": 0, "start": 0., "end": min(1., math.dist(*legs[0])), "width": .015}
            else:
                item = {"start": [x-.5, y], "end": [x+.5, y], "width": .015}
        elif layer in ("tags", "configured_tags"):
            used = {tag["id"] for tag in objects}
            tag_id = next(i for i in range(len(used)+1) if i not in used)
            item = {"id": tag_id, "x": x, "y": y, "size": .15, "family": "tag36h11", "yaw_deg": 0}
        elif layer in ("boxes", "targets"):
            ids = {obj["id"] for obj in objects}
            number = next(k for k in range(1, len(ids)+2) if k not in ids)
            item = {"id": number, "center": [x, y, 1.], "size": [.35, .02, .3]}
            if layer == "boxes":
                item.update(kind="column", size=[.25, .25, 2.])
        elif layer == "occluders":
            item = {"points": [[x-.1,y-.1], [x+.1,y-.1], [x+.1,y+.1], [x-.1,y+.1]],
                        "color": [150, 150, 150]}
        else:
            item = [0, 1]
        self._append_item(result, objects, item)

    def _append_item(self, result, items, item):
        # Derived planting objects always follow editable obstacles when load_scene expands a recipe.
        index = len(items)
        if self.layer == "boxes":
            index = next((i for i, obj in enumerate(items) if obj.get("generated") == "crop"), index)
        items.insert(index, item)
        self._store(result, items)
        self.commit(result, select=index)

    def duplicate(self):
        index = self.table.currentRow()
        if index >= 0:
            result = deepcopy(self.scene)
            items = self._items(result)
            obj = deepcopy(items[index])
            if self.layer in ("boxes", "targets"):
                ids = {item["id"] for item in items}
                obj["id"] = next(k for k in range(1, len(ids)+2) if k not in ids)
            self._append_item(result, items, obj)

    def delete(self):
        index = self.table.currentRow()
        if index >= 0:
            result = deepcopy(self.scene)
            items = self._items(result)
            del items[index]
            self._store(result, items)
            self.commit(result)

    def restore_default(self):
        result = deepcopy(self.scene)
        result.pop(self.layer, None)
        self.commit(result)

    def move_object(self, layer, index, vertex, xy):
        """Move a handle while retaining the original waypoint/distance representation."""
        result = deepcopy(self.scene)
        owner = result["world"] if layer in ("boxes", "targets") else result
        item = owner[layer][index]
        xy = [round(float(value), 5) for value in xy]
        if layer in ("tags", "waypoints"):
            item["x"], item["y"] = xy
        elif layer in ("boxes", "targets"):
            item["center"][:2] = xy
        elif "points" in item:
            item["points"][vertex] = xy
        else:
            endpoint = "start" if vertex == 0 else "end"
            if "segment" in item:
                _shift_interval(result, item, endpoint, xy)
            else:
                item[endpoint] = xy
        self.select(layer, index)
        self.commit(result, select=index)

    def go_to_row(self):
        index = self.table.currentRow()
        if index >= 0:
            self.go_to.emit(self._items(self.scene)[index])

    def edit_yaml(self):
        dialog = ConfigDialog(self, "场景配置 · YAML", editable_scene(self.scene), load_scene,
                              "距离用米，角度用度。外部纹理建议使用绝对路径。保存副本时会重算纹理相对路径。")
        if dialog.exec():
            self.commit(dialog.value)

    def generate_lines(self):
        dialog = GeneratorDialog(self, self.scene, self.seed)
        if dialog.exec():
            result = deepcopy(self.scene)
            result["lines"] = (result["lines"] if dialog.append.isChecked() else []) + dialog.lines
            result["generator"] = dialog.options
            self.commit(result)
