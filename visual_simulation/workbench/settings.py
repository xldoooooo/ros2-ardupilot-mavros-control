"""Experiment controls. Advanced parameters use the same YAML loader as the CLI."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path

import yaml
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
from ..experiment import load_experiment
from ..sitl.isolation import workspace
from .editor import ConfigDialog
from .ui import button, combo, decimal, label, row

PLATFORM = Path(__file__).resolve().parents[1]
RUNS = PLATFORM / "local" / "runs"
EXPERIMENTS = PLATFORM / "experiments"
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


def planner_available():
    """Check the selected overlay. The isolated launch still verifies actual services."""
    root = workspace()
    try:
        planner = Path((root / "planner-root").read_text(encoding="utf8").strip())
    except (OSError, ValueError):
        return False
    return ((planner / "install/path_planning/lib/path_planning/path_planning_node").is_file()
            and (root / "install/avoidance_bridge/lib/avoidance_bridge/avoidance_bridge_node").is_file())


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

    def __init__(self, parent, options, seed):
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
        self.gpu = QCheckBox("EGL")
        self.gpu.setToolTip("隔离 SITL · 工厂 GLB 成像。选择后使用零残差针孔。编辑预览仍为几何投影。")
        self.rectify = QCheckBox("去畸变")
        self.residual = decimal(.25, 0, 32766, .05, 3)
        self.residual.setSuffix(" px")
        self.rectify.toggled.connect(self.residual.setEnabled)
        self.gpu.toggled.connect(self._backend)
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
        form.addRow("Tag 校准 · 仅 SITL", self.correction)
        form.addRow("算法标定", row(self.calibration, button("选择", self.profile)))
        form.addRow("镜头输出", row(self.gpu, self.rectify, label("角点残差"), self.residual))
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
        self.populate(options)

    def _backend(self, gpu):
        if gpu:
            self.rectify.setChecked(True)
            self.residual.setValue(0)
        self.rectify.setEnabled(not gpu)
        self.residual.setEnabled(not gpu and self.rectify.isChecked())

    def populate(self, options):
        calibration = options["calibration"]
        if isinstance(calibration, dict):
            calibration = f"内嵌标定 · {load_camera(calibration)['name']}"
        elif calibration is not None and not isinstance(calibration, str):
            raise ValueError("算法标定需要镜头名称、文件路径或内嵌档案")
        self.options = options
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
        self.gpu.setChecked(video.get("backend") == "egl")
        self._backend(self.gpu.isChecked())
        self.rate.setValue(video["fps"])
        self.delay.setValue(video["delay_s"])
        self.drop.setValue(video["drop"])
        values = video["effects"]
        self.brightness.setValue(values.get("brightness", 1))
        self.noise.setValue(values.get("noise_std", 0))
        self.blur.setValue(values.get("blur_px", 0))
        self.jpeg.setValue(values.get("jpeg_quality", 0))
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
        if self.calibration.text() != self.calibration_label:
            cfg["calibration"] = self.calibration.text().strip() or None
        if isinstance(cfg["calibration"], str) and cfg["calibration"]:
            load_camera(cfg["calibration"])
            path = Path(cfg["calibration"]).expanduser()
            if path.is_file():
                cfg["calibration"] = str(path.resolve())
        # Respect untouched precision and optional keys from an imported profile.
        video = cfg["video"]
        video["backend"] = "egl" if self.gpu.isChecked() else "opencv"
        if self.gpu.isChecked():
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
        return load_experiment(cfg)

    def load_preset(self):
        self._load(self.preset.currentText() if self.preset.currentIndex() else None)

    def _load(self, path):
        try:
            self.populate(load_experiment(path))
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
                self.populate(dialog.value)
            except (ValueError, OSError, KeyError, TypeError, yaml.YAMLError) as exc:
                self.error.setText(str(exc))

    def accept(self):
        try:
            self.options = self.updated()
        except (ValueError, TypeError, OSError, KeyError, yaml.YAMLError) as exc:
            self.error.setText(str(exc))
            return
        super().accept()
