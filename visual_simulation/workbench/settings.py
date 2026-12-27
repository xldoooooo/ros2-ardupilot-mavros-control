"""Experiment controls. Advanced parameters use the same YAML loader as the CLI."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path

import yaml
from PySide6.QtCore import QSignalBlocker
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QFileDialog,
    QFormLayout,
    QLineEdit,
    QSpinBox,
    QVBoxLayout,
)

from ..camera import load_camera
from ..camera_rig import cameras, editable_rig, load_rig, save_rig
from ..cameras.schema import RIG_PRESETS
from ..experiment import (
    EXPERIMENTS,
    RIG_RETENTION,
    experiment_fields,
    load_experiment,
    rig_differences,
    select_backend,
    standard_04,
)
from ..sitl.isolation import planner_available
from .editor import ConfigDialog
from .ui import button, combo, decimal, label, row

PLATFORM = Path(__file__).resolve().parents[1]
RUNS = PLATFORM / "local" / "runs"
CORRECTION = {"off": "无修正", "single": "仅首次 Tag", "multi": "多 Tag 滑窗"}
STRATEGY = {"straight": "直线", "line": "巡线", "line_no_camera": "巡线 · 未启动相机",
            "hover_on_obstacle": "遇障悬停 · 模拟 CHECK_LINE", "native_hover": "遇障悬停 · 原生规划",
            "avoid": "自主避障 · 原生规划"}


def strategy_key(options):
    """Label simulated CHECK_LINE separately from the native planner."""
    strategy = options.get("strategy", "straight")
    if strategy == "hover_on_obstacle" and options.get("native_planner"):
        return "native_hover"
    return strategy


def _presets():
    """The bundled directory also holds batch plans, which cannot start a single run."""
    for path in sorted(EXPERIMENTS.glob("*.yaml")):
        try:
            config = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError):
            config = None  # Let the ordinary loader report the problem when selected.
        if not isinstance(config, dict) or "cases" not in config:
            yield path.stem


class Settings(QDialog):
    """Expose common controls without removing specialist settings on the next save."""

    def __init__(self, parent, options, seed, *, rig_pinned=False):
        super().__init__(parent)
        self.setWindowTitle("实验设置")
        self.resize(610, 510)
        layout = QVBoxLayout(self)
        self.preset = combo(["默认", *_presets()])
        layout.addLayout(row(label("预设"), self.preset, button("载入", self.load_preset), None,
                             button("打开 YAML", self.open), button("另存为", self.save)))
        self.seed = QSpinBox()
        self.seed.setRange(0, 2**31-1)
        self.seed.setValue(seed)
        self.correction = combo(CORRECTION.values())
        self.strategy = combo(STRATEGY.values())
        if not planner_available():
            for key in ("native_hover", "avoid"):
                self.strategy.model().item(tuple(STRATEGY).index(key)).setEnabled(False)
            self.strategy.setToolTip("未找到原生规划器与桥，请用 VISUAL_SIM_AVOIDANCE=1 构建隔离副本。")
        self.calibration = QLineEdit()
        self.calibration.setPlaceholderText("留空与渲染镜头一致，也可填 standard 或 refresh")
        self.profile_button = button("选择", self.profile)
        self.inspection = QCheckBox("上位机巡检")
        self.inspection.setToolTip("启用业务巡检、录像与到点抓拍。需要 multi 校准。")
        self.inspection.clicked.connect(lambda active: self.correction.setCurrentIndex(2) if active else None)
        self.retention = combo([], tip="仅调整录像期间录像镜头的 JPEG 留存。采样频率、逐帧处理和录像不变。")
        for mode, description in RIG_RETENTION.items():
            self.retention.addItem(f"{mode} · {description}", mode)
        self.retention.currentIndexChanged.connect(self._remember_retention)
        self.inspection.toggled.connect(self._sync_retention)
        self.rig = combo(["单镜头配置", *RIG_PRESETS], tip="04 随成像后端切换曝光。导入或编辑装配可固定参数做对照。")
        self.rig_data = None
        self.rig.currentIndexChanged.connect(self._select_rig)
        self.rig_import = button("导入…", self.open_rig)
        self.rig_edit = button("编辑装配", self.edit_rig)
        self.rig_export = button("导出…", self.export_rig)
        self.rig_info = label()
        self.rig_info.setWordWrap(True)
        self.gpu = QCheckBox("EGL")
        self.gpu.setToolTip("隔离 SITL · 工厂 GLB 成像。选择后使用零残差针孔。编辑预览仍为几何投影。")
        self.ue = QCheckBox("UE")
        self.ue.setToolTip("隔离 SITL · 本机科研相机。观察口不传输传感器图像。")
        self.rectify = QCheckBox("去畸变")
        self.residual = decimal(.25, 0, 32766, .05, 3)
        self.residual.setSuffix(" px")
        self.rectify.toggled.connect(self.residual.setEnabled)
        self.gpu.toggled.connect(lambda: self._backend(self.gpu))
        self.ue.toggled.connect(lambda: self._backend(self.ue))
        self.residual.setToolTip("理想像素网格四角的最大偏移。0 为理想去畸变，原本无畸变的镜头保持不变。")
        self.bias = [decimal(0, -1000, 1000, .01, 4) for _ in range(3)]
        self.drift = [decimal(0, -1000, 1000, .001, 5) for _ in range(3)]
        self.rate = decimal(10, .0001, 10000, 1, 4)
        self.delay = decimal(0, 0, 1000, .01, 4)
        self.drop = decimal(0, 0, 1, .01, 4)
        self.brightness = decimal(1, 0, 1000, .1, 3)
        self.noise = decimal(0, 0, 1000, 1, 3)
        self.blur = decimal(0, 0, 4096, 1, 3)
        self.jpeg = decimal(0, 0, 100, 1, 0)
        form = QFormLayout()
        form.addRow("随机种子", self.seed)
        form.addRow("航点策略 · 仅 SITL", self.strategy)
        form.addRow("Tag 校准 · 仅 SITL", row(self.correction, self.inspection))
        form.addRow("摄像头装配", row(self.rig, self.rig_import, self.rig_edit, self.rig_export))
        form.addRow(self.rig_info)
        form.addRow("巡检原片", self.retention)
        form.addRow("算法标定", row(self.calibration, self.profile_button))
        form.addRow("镜头输出", row(self.gpu, self.ue, self.rectify, label("角点残差"), self.residual))
        form.addRow("Odin 初偏 X / Y / 航向", row(*self.bias))
        form.addRow("每秒漂移 X / Y / 航向", row(*self.drift))
        form.addRow("帧率 Hz / 延迟 s / 丢帧率", row(self.rate, self.delay, self.drop))
        form.addRow("亮度倍率 / 噪声 σ", row(self.brightness, self.noise))
        form.addRow("运动模糊 px / JPEG 质量", row(self.blur, self.jpeg))
        layout.addLayout(form)
        hint = label("位置用米，角度用度。JPEG 为 0 时预览和样例不压缩。"
                     "完整配置还可设置时间抖动、中断、跳变、故障、侧向扰动与扩展指标。")
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.error = label("", "warning")
        self.error.setWordWrap(True)
        layout.addWidget(self.error)
        layout.addLayout(row(button("完整配置", self.advanced), None, button("取消", self.reject),
                             button("应用", self.accept, name="primary")))
        self.populate(options, rig_pinned=rig_pinned)

    def _backend(self, changed):
        """Switch a research preset only on explicit input, never while populating a snapshot."""
        backend = "ue" if changed is self.ue else "egl"
        if not changed.isChecked():
            backend = "opencv"
        elif self.rig_preset == "04":
            self._select_rig(self.rig_index, self.sensors, backend=backend)
            return
        select_backend(self.options, backend)
        self._sync_video()

    def _sync_video(self):
        video = self.options["video"]
        with QSignalBlocker(self.gpu), QSignalBlocker(self.ue):
            self.gpu.setChecked(video["backend"] == "egl")
            self.ue.setChecked(video["backend"] == "ue")
        active = self.gpu.isChecked() or self.ue.isChecked()
        if active and not self.rig_data:
            self.rectify.setChecked(True)
            self.residual.setValue(0)
        self.rectify.setEnabled(not active and not self.rig_data)
        self.residual.setEnabled(not active and not self.rig_data and self.rectify.isChecked())
        if self.rig_data:
            changes = rig_differences({"camera_rig": self.rig_data, "video": video})
            self.rig_info.setText("\n".join([self.rig_summary, *changes]))

    def _remember_retention(self):
        self.retention_choice = self.retention.currentData()

    def _sync_retention(self):
        """Keep an explicit choice across backend changes and temporary inspection toggles."""
        active = self.rig_data is not None and self.inspection.isChecked()
        mode = self.retention_choice if active else "full"
        if mode is None:
            mode = experiment_fields("inspection04")["rig_retention"] if self.rig_preset == "04" else "full"
        self.retention.setEnabled(active)
        with QSignalBlocker(self.retention):
            self.retention.setCurrentIndex(self.retention.findData(mode))

    def _set_rig(self, rig, sensors="all", *, preset=None, video=None):
        """Keep a frozen imported assembly independent of similarly named built-ins."""
        active = rig is not None
        selected = cameras(rig, sensors) if active else {}
        navigation = [c for c in selected.values() if c["role"] == "navigation"]
        if active and len(navigation) != 1:
            raise ValueError("装配须包含一台启用的 navigation 下视相机")
        if video is not None:
            self.options["video"] = video
        self.rig_pinned = active and not preset
        with QSignalBlocker(self.rig):
            if self.rig.count() > len(RIG_PRESETS) + 1:
                self.rig.removeItem(len(RIG_PRESETS)+1)
            if self.rig_pinned:
                self.rig.addItem(f"{rig['rig_id']} · 固定")
                self.rig.setCurrentIndex(self.rig.count()-1)
            else:
                self.rig.setCurrentIndex(RIG_PRESETS.index(preset)+1 if preset else 0)
        self.rig_data, self.rig_preset = rig, preset
        self._sync_retention()
        self.rig_index = self.rig.currentIndex()
        self.sensors = sensors
        self.rig_info.setVisible(active)
        self.rig_edit.setEnabled(active)
        self.rig_export.setEnabled(active)
        for widget in (self.rate, self.delay, self.drop, self.brightness, self.noise, self.blur,
                       self.jpeg, self.calibration, self.profile_button):
            widget.setEnabled(not active)
        if active:
            if self.options["video"]["backend"] == "opencv":
                select_backend(self.options, "egl")
            self.rate.setValue(navigation[0]["fps"])
            self.rectify.setChecked(navigation[0]["output_mode"] == "rectified")
            self.residual.setValue(0)
            names = [f"{name} {camera['fps']:g} Hz / {camera['exposure_us']} µs" for name, camera in selected.items()]
            description = "  ·  ".join([rig["rig_hash"][:10], *names])
            if rig["aircraft_id"] == "03":
                description += "\n03 预设展示云台在 −Y，旧科研镜头在 +Y。两者安装位置须分别核对。"
            elif rig["aircraft_id"] == "04":
                description += "\n04 预设左侧 +Y 用 gimbal2，右侧 −Y 用 gimbal。枢轴和光心均为仿真估计。"
            self.rig_summary = description
            self.rig_info.setToolTip(rig["rig_hash"])
        self._sync_video()
        self.error.clear()

    def _select_rig(self, index, sensors="all", *, backend=None):
        try:
            preset = RIG_PRESETS[index-1] if index else None
            fields = {"video": self.options["video"].copy(), "camera_rig": preset}
            if preset == "04":
                select_backend(fields, backend or ("ue" if self.ue.isChecked() else "egl"), standard=True)
            rig = load_rig(fields["camera_rig"]) if preset else None
            self._set_rig(rig, sensors, preset=preset, video=fields["video"])
        except (OSError, ValueError, TypeError, KeyError, IndexError, yaml.YAMLError) as exc:
            self.error.setText(str(exc))
            with QSignalBlocker(self.rig):
                self.rig.setCurrentIndex(self.rig_index)
            self._sync_video()

    def open_rig(self):
        path, _ = QFileDialog.getOpenFileName(self, "导入摄像头装配", str(PLATFORM / "cameras"), "装配 (*.json)")
        if path:
            try:
                self._set_rig(load_rig(path))
            except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
                self.error.setText(str(exc))

    def edit_rig(self):
        dialog = ConfigDialog(self, "摄像头装配 · YAML", editable_rig(self.rig_data), load_rig,
                              "挂载位置用米，关节角用弧度。编辑各实例的标定、曝光和输出后重新计算装配摘要。")
        if dialog.exec():
            try:
                self._set_rig(dialog.value, self.sensors)
            except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
                self.error.setText(str(exc))

    def export_rig(self):
        path, _ = QFileDialog.getSaveFileName(self, "导出摄像头装配", "camera_rig.json", "装配 (*.json)")
        if path:
            try:
                save_rig(self.rig_data, path)
                self.error.clear()
            except (OSError, ValueError, TypeError, KeyError) as exc:
                self.error.setText(str(exc))

    def populate(self, options, *, rig_pinned=False):
        calibration = options["calibration"]
        if isinstance(calibration, dict):
            calibration = f"内嵌标定 · {load_camera(calibration)['name']}"
        elif calibration is not None and not isinstance(calibration, str):
            raise ValueError("算法标定需要镜头名称、文件路径或内嵌档案")
        self.options = deepcopy(options)
        self.retention_choice = (options.get("rig_retention", "full")
                                 if options["inspection"] and options.get("camera_rig") else None)
        self.inspection.setChecked(options["inspection"])
        self.strategy.setCurrentIndex(list(STRATEGY).index(strategy_key(options)))
        self.correction.setCurrentIndex(list(CORRECTION).index(options["correction"]))
        self.calibration_label = calibration or ""
        self.calibration.setText(self.calibration_label)
        for name, inputs in (("bias", self.bias), ("drift_s", self.drift)):
            for field, value in zip(inputs, options["odin"][name]):
                field.setValue(value)
        video = options["video"]
        self.rectify.setChecked(video["rectify"])
        self.residual.setEnabled(video["rectify"])
        self.residual.setValue(video["residual_px"])
        self.rate.setValue(video["fps"])
        self.delay.setValue(video["delay_s"])
        self.drop.setValue(video["drop"])
        values = video["effects"]
        self.brightness.setValue(values.get("brightness", 1))
        self.noise.setValue(values.get("noise_std", 0))
        self.blur.setValue(values.get("blur_px", 0))
        self.jpeg.setValue(values.get("jpeg_quality", 0))
        rig = options.get("camera_rig")
        preset = "04" if not rig_pinned and standard_04(rig, video["backend"]) else None
        self._set_rig(rig, options.get("sensors", "all"), preset=preset)
        self.error.clear()
        self.original = {w: w.value() for w in self.findChildren(type(self.rate))}

    def updated(self):
        cfg = deepcopy(self.options)
        choice = tuple(STRATEGY)[self.strategy.currentIndex()]
        cfg["native_planner"] = choice in ("native_hover", "avoid")
        cfg["strategy"] = "hover_on_obstacle" if choice == "native_hover" else choice
        if cfg["strategy"] != "line":
            cfg["line_exit_after_s"] = 0.
        cfg["correction"] = tuple(CORRECTION)[self.correction.currentIndex()]
        cfg["inspection"] = self.inspection.isChecked()
        cfg["camera_rig"] = self.rig_data
        cfg["rig_retention"] = self.retention.currentData()
        cfg["sensors"] = self.sensors
        if self.calibration.text() != self.calibration_label:
            cfg["calibration"] = self.calibration.text().strip() or None
        if isinstance(cfg["calibration"], str) and cfg["calibration"]:
            load_camera(cfg["calibration"])
            path = Path(cfg["calibration"]).expanduser()
            if path.is_file():
                cfg["calibration"] = str(path.resolve())
        # Respect untouched precision and optional keys from an imported profile.
        video = cfg["video"]
        if self.gpu.isChecked() or self.ue.isChecked():
            video["residual_px"] = 0
        video["rectify"] = self.rectify.isChecked()
        effects = video["effects"]
        for group, key, field in (
            (video, "residual_px", self.residual),
            (video, "fps", self.rate), (video, "delay_s", self.delay), (video, "drop", self.drop),
            (effects, "brightness", self.brightness), (effects, "noise_std", self.noise),
            (effects, "blur_px", self.blur), (effects, "jpeg_quality", self.jpeg),
        ):
            if field.value() != self.original[field]:
                group[key] = int(field.value()) if field is self.jpeg else field.value()
        for name, inputs in (("bias", self.bias), ("drift_s", self.drift)):
            for i, field in enumerate(inputs):
                if field.value() != self.original[field]:
                    cfg["odin"][name][i] = field.value()
        if self.rig_data:
            # The navigation instance supplies these three values. User-defined
            # legacy faults and effects stay intact for load_experiment to flag.
            for key in ("fps", "rectify", "residual_px"):
                video.pop(key)
        return load_experiment(cfg)

    def load_preset(self):
        self._load(self.preset.currentText() if self.preset.currentIndex() else None)

    def _load(self, path):
        try:
            fields = experiment_fields(path)
            rig = fields.get("camera_rig")
            pinned = isinstance(rig, dict) or (isinstance(rig, str) and Path(rig).is_absolute())
            self.populate(load_experiment(fields), rig_pinned=pinned)
        except (ValueError, OSError, KeyError, TypeError, yaml.YAMLError) as exc:
            self.error.setText(str(exc))

    def open(self):
        path, _ = QFileDialog.getOpenFileName(self, "打开实验配置", str(EXPERIMENTS), "实验 (*.yaml *.yml *.json)")
        if path:
            self._load(path)

    def profile(self):
        path, _ = QFileDialog.getOpenFileName(self, "算法镜头档案", str(PLATFORM / "cameras"), "档案 (*.yaml *.yml *.json)")
        if path:
            self.calibration.setText(path)

    def save(self):
        path, _ = QFileDialog.getSaveFileName(self, "保存实验配置", "experiment.yaml", "配置 (*.yaml)")
        if path:
            try:
                Path(path).write_text(yaml.safe_dump(self.updated(), allow_unicode=True, sort_keys=False),
                                      encoding="utf-8")
            except (ValueError, OSError, TypeError, KeyError, yaml.YAMLError) as exc:
                self.error.setText(str(exc))

    def advanced(self):
        try:
            cfg = self.updated()
        except (ValueError, TypeError, OSError, KeyError, yaml.YAMLError) as exc:
            self.error.setText(str(exc))
            return
        dialog = ConfigDialog(self, "完整实验配置", cfg, load_experiment,
                              "偏差与漂移数组依次为 X、Y、yaw。相机参数填在 video.effects。")
        if dialog.exec():
            try:
                changed = dialog.value["camera_rig"] != cfg["camera_rig"]
                self.populate(dialog.value, rig_pinned=self.rig_pinned or changed)
            except (ValueError, OSError, KeyError, TypeError, yaml.YAMLError) as exc:
                self.error.setText(str(exc))

    def accept(self):
        try:
            self.options = self.updated()
        except (ValueError, TypeError, OSError, KeyError, yaml.YAMLError) as exc:
            self.error.setText(str(exc))
            return
        super().accept()
