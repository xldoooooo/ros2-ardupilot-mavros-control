"""数字孪生现场配准。在当前定位段内编辑和检查，只交给观察工作进程。
不加载飞行客户端，也不写回地图、标定、Tag 表或航线。
"""

import json
import math
from datetime import UTC, datetime
from pathlib import Path

from PySide6.QtCore import QIODevice, QSaveFile, Qt
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

from visual_simulation.twin.registration import (
    COORDINATE_LIMIT_M,
    MAX_ANCHORS,
    VERSION,
    solve,
)


class RegistrationDialog(QDialog):
    """仅在显式操作后应用，载入文件和计算残差不会改变观察画面。"""

    def __init__(self, twin, context):
        super().__init__(twin.window)
        self.twin, self.context = twin, context
        self.setWindowTitle("数字孪生 · 相对配准")
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        self.resize(840, 540)
        binding = context["binding"]
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(f"机型 {binding['aircraft_id']}　{binding['frame_id']}　"
                                f"地图或会话 {(binding['map_id'] or binding.get('session_id', ''))[:16]}　"
                                f"场地 {binding['layout_hash'][:16]}"))
        layout.addWidget(QLabel("任务系 → 场景 ENU，单位米。只改变观察显示。模板未经现场核验，禁止据此判断实飞净空。"))
        fields = QHBoxLayout()
        layout.addLayout(fields)
        self.method = QComboBox()
        for name, method in (("手动平移与偏航", "manual"), ("单锚点与已知偏航", "anchor"), ("多 Tag 拟合", "tags")):
            self.method.addItem(name, method)
        fields.addWidget(self.method)
        self.numbers = []
        for label in ("X", "Y", "Z", "航向差 °"):
            fields.addWidget(QLabel(label))
            field = QDoubleSpinBox()
            limit = 360 if label.startswith("航向") else COORDINATE_LIMIT_M
            field.setRange(-limit, limit)
            field.setDecimals(5)
            field.setSingleStep(1. if limit == 360 else .01)
            fields.addWidget(field)
            self.numbers.append(field)
        self.note = QLabel("正角沿 +Z 逆时针。单点需独立确认两系航向差，轴向一致填 0°。模板 Tag 可留空不用。")
        layout.addWidget(self.note)
        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["编号", "任务 X", "任务 Y", "任务 Z", "场景 X", "场景 Y", "场景 Z"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.table)
        self.result = QLabel("未应用")
        self.result.setWordWrap(True)
        self.result.setMinimumHeight(2 * self.result.fontMetrics().lineSpacing() + 8)
        self.result.setTextFormat(Qt.TextFormat.PlainText)
        self.result.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        layout.addWidget(self.result)
        actions = QHBoxLayout()
        layout.addLayout(actions)
        for label, callback in (("加一行", self._append), ("删除选中行", self._remove),
                                ("载入…", self._load), ("另存…", self._save),
                                ("检查残差", self._check), ("应用到画面", self._apply), ("关闭", self.close)):
            button = QPushButton(label)
            button.setAutoDefault(False)
            button.clicked.connect(lambda checked=False, fn=callback: fn())
            actions.addWidget(button)
        self.method.currentIndexChanged.connect(self._mode)
        self._fill((twin.registration.get("profile") or {}) if context.get("active") else {})

    def _mode(self):
        method = self.method.currentData()
        for i, field in enumerate(self.numbers):
            field.setEnabled(method == "manual" or (method == "anchor" and i == 3))
        self.table.setEnabled(method != "manual")

    def _append(self, values=()):
        row = self.table.rowCount()
        if row >= MAX_ANCHORS:
            return
        self.table.insertRow(row)
        for col, value in enumerate(values):
            self.table.setItem(row, col, QTableWidgetItem(str(value)))

    def _remove(self):
        for row in sorted({i.row() for i in self.table.selectedIndexes()}, reverse=True):
            self.table.removeRow(row)

    def _fill(self, profile):
        method = profile.get("method", "manual")
        self.method.setCurrentIndex(self.method.findData(method))
        xyz = profile.get("translation_m", (0.,) * 3) if method == "manual" else (0.,) * 3
        yaw = math.remainder(profile.get("yaw_deg", 0.), 360.) if method != "tags" else 0.
        for field, value in zip(self.numbers, [*xyz, yaw], strict=True):
            field.setValue(value)
        self.table.setRowCount(0)
        if method != "manual":
            for item in profile["anchors"]:
                self._append([item["id"], *item["task_m"], *item["scene_m"]])
        else:
            for x, y, z, key in self.context.get("tags", []):
                self._append([key, "", "", "", x, y, z])
        self._mode()

    def _profile(self):
        mode = self.method.currentData()
        profile = {"version": VERSION, "method": mode, "binding": self.context["binding"]}
        if mode == "manual":
            profile["translation_m"] = [field.value() for field in self.numbers[:3]]
        if mode != "tags":
            profile["yaw_deg"] = self.numbers[-1].value()
        if mode != "manual":
            profile["anchors"] = []
            for i in range(self.table.rowCount()):
                cols = [item.text().strip() if (item := self.table.item(i, j)) else "" for j in range(7)]
                if not any(cols[1:4]):
                    continue
                try:
                    profile["anchors"].append({"id": int(cols[0]), "task_m": list(map(float, cols[1:4])),
                                               "scene_m": list(map(float, cols[4:7]))})
                except ValueError as exc:
                    raise ValueError(f"请核对第 {i+1} 行编号和两组坐标") from exc
        return profile

    def _check(self):
        try:
            profile = self._profile()
            alignment, result = solve(profile, self.context["binding"])
        except (ValueError, TypeError, OverflowError) as exc:
            self.result.setText(str(exc))
            return None
        xyz = " / ".join(f"{v:.4f}" for v in alignment.xyz)
        message = f"平移 {xyz} m　航向差 {math.degrees(alignment.yaw):.3f}°"
        if "rms_m" in result:
            message += (f"　RMS {result['rms_m']:.4f} m　最大 {result['max_m']:.4f} m\n"
                        f"任务 / 场景基线 {result['task_baseline_m']:.3f} / {result['scene_baseline_m']:.3f} m")
            held = [p["holdout_m"] for p in result["residuals"] if p.get("holdout_m") is not None]
            message += f"　留一最大 {max(held):.3f} m" if held else "　无独立复核点"
        else:
            message += "　缺少独立误差依据"
        self.result.setText(message + "　仅供相对展示")
        return profile

    def _apply(self):
        if profile := self._check():
            if self.twin.register(profile, self.context["epoch"]):
                self.close()
            else:
                self.result.setText("定位段已变化，请关闭后重新打开配准窗口")

    def _load(self):
        path, _ = QFileDialog.getOpenFileName(self, "载入同一来源的配准", "", "配准 (*.json)")
        if not path:
            return
        try:
            if Path(path).stat().st_size > 65536:
                raise ValueError("配准文件超过 64 KiB")
            profile = json.loads(Path(path).read_text(encoding="utf-8"))
            solve(profile, self.context["binding"])
            self._fill(profile)
            self._check()
        except (OSError, ValueError, TypeError, OverflowError) as exc:
            self.result.setText(f"未载入 · {exc}")

    def _save(self):
        """只保存用户明确选择的配准文件，不写入飞行配置。"""
        profile = self._check()
        if not profile:
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存配准", "registration.json", "配准 (*.json)")
        if not path:
            return
        profile["created_utc"] = datetime.now(UTC).isoformat()
        payload = json.dumps(profile, indent=2, ensure_ascii=False, allow_nan=False).encode()
        target = QSaveFile(path)
        if (not target.open(QIODevice.OpenModeFlag.WriteOnly) or target.write(payload) != len(payload)
                or not target.commit()):
            self.result.setText(f"配准文件未保存 · {target.errorString()}")
