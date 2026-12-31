"""Preflight a frozen flight profile before the original station switches to SITL.

The station owns the business, media and observer preferences. A check never
starts a worker, changes connections or gives an observer control authority.
"""

from __future__ import annotations

from pathlib import Path

import yaml
from PySide6.QtCore import QObject, QSignalBlocker, Qt, QThreadPool, Signal, Slot
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ground_station_core.qt_ui.widgets import DownwardComboBox, repolish

from .experiment import experiment_fields, inspection04_imaging
from .layout import LAYOUTS, layout_choices, layout_hash, load_layout
from .preflight import resources
from .session import Session

# The cylinder demo uses the scan alone. The aisle experiment can also record OpenCV imagery.
_PLANNER_SCENES = {"aisle": "原生规划 · 通道", "cylinder": "原生规划 · 圆柱演示"}
_CROPS = {"strawberry_jiande": "建德草莓 · 旧单廊", "strawberry_fuyang": "富阳草莓 · 旧单廊"}
_CHOICES = {
    "scene": ("场地", {"fuyang": "富阳十点", "standard": "标准三标记", "tag13": "13 米直线",
                     "factory": "工厂", **_CROPS, **_PLANNER_SCENES}),
    "calibration": ("校准", {"timed": "定时 · 每点 5 秒", "off": "关闭", "multi": "视觉多码"}),
    "backend": ("虚拟成像", {"none": "无图", "opencv": "OpenCV", "egl": "EGL", "ue": "本机 UE5 离屏"}),
    "business": ("运行方式", {False: "离线手动", True: "上位机巡检"}),
    "media_source": ("业务媒体", {"sample": "样例文件", "off": "关闭"}),
    # Keep the menu usable without loading OpenCV through cameras.schema.
    "camera_rig": ("机型装配", {None: "refresh · 单路下视", "01": "01 · 下视与单侧",
                            "03": "03 · 下视与单侧", "04": "04 · 下视与双侧"}),
    "profile": ("定位偏差", {"fuyang": "无注入偏差", "multi": "横向 +0.20 m"}),
}
_FLAGS = {"tag_search": "启用寻码协议", "shared_camera": "共享下视采集",
          "shared_recording": "共享录像", "watch": "就绪后打开只读工作台"}
# The first entry of each selector is the lightweight default. Never store connection details here.
_DEFAULTS = {key: next(iter(choices)) for key, (_, choices) in _CHOICES.items()}
_DEFAULTS.update(dict.fromkeys(_FLAGS, False), seed=42)


def _options(values):
    """Validate portable preferences and upgrade selections saved before explicit imaging."""
    if not isinstance(values, dict) or values.keys() - _DEFAULTS.keys():
        raise ValueError("隔离仿真设置包含不支持的选项")
    options = {**_DEFAULTS, **values}
    for name, (title, choices) in _CHOICES.items():
        value = options[name]
        if name == "scene" and isinstance(value, str) and Path(value).is_absolute():
            if Path(value).suffix.lower() not in (".json", ".yaml", ".yml"):
                raise ValueError("仅支持 JSON 或 YAML 布局")
        elif name == "camera_rig" and isinstance(value, dict):
            if not all(isinstance(value.get(k), str) for k in ("rig_id", "rig_hash")):
                raise ValueError("导入装配缺少标识或哈希")
        elif not any(type(value) is type(key) and value == key for key in choices):
            raise ValueError(f"不支持的{title}设置")
    if not all(type(options[key]) is bool for key in _FLAGS):
        raise ValueError("开关设置须为布尔值")
    if type(options["seed"]) is not int or not 0 <= options["seed"] <= 2**31 - 1:
        raise ValueError("随机种子须为非负 32 位有符号整数")
    if options["scene"] in _PLANNER_SCENES:
        if "calibration" not in values:
            options["calibration"] = "off"
        if options["calibration"] != "off" or options["shared_camera"]:
            raise ValueError("原生规划不支持校准和共享采集")
        if options["scene"] == "cylinder" and options["backend"] != "none":
            raise ValueError("圆柱演示仅支持无图模式")
    if options["calibration"] == "multi" and "backend" not in values:
        options["backend"] = "opencv"
    return options


def _manual_options(options):
    """Use the same camera presets as automatic experiments, with a single manual driver."""
    backend, rig, mode = options["backend"], options["camera_rig"], options["calibration"]
    fields = {
        "video": {"backend": backend},
        "correction": "multi" if mode == "multi" else "off",
        "timed_calibration": mode == "timed",
        "tag_search": options["tag_search"],
        "shared_camera": options["shared_camera"],
        "shared_recording": options["shared_recording"],
    }
    if options["profile"] == "multi":
        fields["odin"] = experiment_fields("multi")["odin"]
    if options["scene"] in _PLANNER_SCENES:
        fields.update(native_planner=True, strategy="hover_on_obstacle")
    if rig == "04":
        fields.update(inspection04_imaging(backend))
    elif rig is not None:
        # An imported assembly keeps its own exposure, rate and output geometry on either backend.
        fields["camera_rig"] = rig
    elif backend in ("egl", "ue"):
        fields["video"].update(rectify=True, residual_px=0)
    elif backend == "opencv" and options["profile"] == "fuyang":
        fields["video"].update(experiment_fields("fuyang")["video"])
    return fields


def _preflight(root, options):
    """Freeze the current layout and expose the full review even for a missing UE or planner."""
    options = _options(options)
    scene = options["scene"]
    if Path(scene).is_absolute():
        try:
            scene = load_layout(scene)
        except (OSError, yaml.YAMLError) as exc:
            raise ValueError(f"无法读取布局 · {exc}") from exc
    candidate = Session(root, scene, _manual_options(options), options["seed"])
    missing = resources(candidate.spec, manual=True)
    summary = candidate.summary(missing)
    if missing:
        raise ValueError(summary)
    return candidate, summary


def prepare_session(root, options: dict) -> Session:
    """Probe the sandbox before switching clients or starting any flight processes."""
    return _preflight(root, options)[0]


class _Check(QObject):
    """Keep disk and version checks off the GUI thread and avoid owning the dialog."""

    finished = Signal(object, object, str)

    def __init__(self, root, options):
        super().__init__()
        self.root, self.options = root, options

    def run(self):
        """Deliver only a complete frozen selection, or a diagnostic for this exact request."""
        try:
            candidate, summary = _preflight(self.root, self.options)
        except Exception as exc:  # noqa: BLE001 - optional SITL must never close the active station.
            candidate, summary = None, str(exc)
        self.finished.emit(self, candidate, summary)


class _SettingsDialog(QDialog):
    """Require explicit acceptance after each change to the checked inputs."""

    def __init__(self, parent, root, previous):
        super().__init__(parent)
        self.setWindowTitle("隔离仿真设置")
        self.setObjectName("simulationSettings")
        self.root, self.selection, self._pending = root, None, None
        self.previous = None
        self.notice = "首次设置"
        if previous:
            try:
                self.previous = _options(previous)
            except ValueError:
                self.notice = "上次设置不兼容，请核对本轮默认值"
        initial = self.previous or _DEFAULTS
        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 10, 14, 10)
        layout.setSpacing(8)
        heading = QLabel(f"本机隔离 SITL   ·   ROS 域 {Session.domain_id}   ·   仅回环")
        heading.setObjectName("cardTitle")
        self.flags = {}
        for key, title in _FLAGS.items():
            flag = self.flags[key] = QCheckBox(title)
            flag.setObjectName(key)
            flag.setChecked(initial[key])
        self.flags["tag_search"].setToolTip("仅启用协议，提交航点时需逐次勾选寻码。")
        self.flags["shared_recording"].setToolTip("共享下视采集启用后可录像，独立于上位机交付的媒体。")
        header = QHBoxLayout()
        header.addWidget(heading, 1)
        header.addWidget(self.flags["watch"])
        layout.addLayout(header)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs)
        self._create_fields(initial)
        self.review = QPlainTextEdit()
        self.review.setReadOnly(True)
        self.review.setAccessibleName("本轮设置与预检结果")
        self.review.setObjectName("simulationReview")
        layout.addWidget(self.review, 1)
        footer = QHBoxLayout()
        self.status = QLabel()
        self.status.setObjectName("readiness")
        self.status.setWordWrap(True)
        footer.addWidget(self.status, 1)
        buttons = QDialogButtonBox()
        self.check = buttons.addButton("预检配置", QDialogButtonBox.ButtonRole.ActionRole)
        self.check.setDefault(True)
        self.confirm = buttons.addButton("启动仿真", QDialogButtonBox.ButtonRole.AcceptRole)
        self.confirm.setProperty("role", "primary")
        self.confirm.setAutoDefault(False)
        buttons.addButton("取消", QDialogButtonBox.ButtonRole.RejectRole)
        footer.addWidget(buttons)
        layout.addLayout(footer)
        self.check.clicked.connect(self._start_check)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        for field in self.fields.values():
            field.currentIndexChanged.connect(self._change)
        for key, flag in self.flags.items():
            flag.toggled.connect(self._watch_changed if key == "watch" else self._change)
        self.seed.valueChanged.connect(self._invalidate)
        self._change()
        self.resize(630, 466)

    def _create_fields(self, initial):
        """Keep the review and actions visible on small station displays."""
        def page(title):
            widget = QWidget()
            self.tabs.addTab(widget, title)
            grid = QGridLayout(widget)
            grid.setHorizontalSpacing(10)
            grid.setVerticalSpacing(5)
            grid.setColumnStretch(1, 1)
            grid.setColumnStretch(3, 1)
            return grid

        def choice(grid, row, col, key, *, wide=False):
            title, choices = _CHOICES[key]
            # The L1 catalog can outgrow the screen. Use a scrollable native list for it.
            field = QComboBox() if key == "scene" else DownwardComboBox()
            self.fields[key] = field
            field.setObjectName(key)
            field.setAccessibleName(title)
            field.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
            for value, label in choices.items():
                field.addItem(label, value)
            if key == "scene":
                for label, path in layout_choices():
                    field.addItem(label, str(path))
            value = initial[key]
            if field.findData(value) < 0 and value is not None:
                field.addItem(self._label(key, value), value)
            self._select(key, value)
            grid.addWidget(QLabel(title), row, col)
            grid.addWidget(field, row, col + 1, 1, 2 if wide else 1)

        self.fields = {}
        flight = page("飞行与业务")
        choice(flight, 0, 0, "scene", wide=True)
        self.open_layout = QPushButton("导入布局…")
        self.open_layout.clicked.connect(self._import_layout)
        flight.addWidget(self.open_layout, 0, 3)
        choice(flight, 1, 0, "calibration")
        choice(flight, 1, 2, "backend")
        choice(flight, 2, 0, "business")
        choice(flight, 2, 2, "media_source")
        sensors = page("传感器与记录")
        choice(sensors, 0, 0, "camera_rig", wide=True)
        self.fields["camera_rig"].setToolTip("标准 04 随后端切换曝光，导入的装配保留原曝光。")
        self.open_rig = QPushButton("导入装配…")
        self.open_rig.clicked.connect(self._import_rig)
        sensors.addWidget(self.open_rig, 0, 3)
        choice(sensors, 1, 0, "profile")
        self.seed = QSpinBox()
        self.seed.setRange(0, 2**31 - 1)
        self.seed.setValue(initial["seed"])
        self.seed.setAccessibleName("随机种子")
        sensors.addWidget(QLabel("随机种子"), 1, 2)
        sensors.addWidget(self.seed, 1, 3)
        recording = QHBoxLayout()
        for key in ("tag_search", "shared_camera", "shared_recording"):
            recording.addWidget(self.flags[key])
        sensors.addLayout(recording, 2, 0, 1, 4)

    def _select(self, key, value):
        field = self.fields[key]
        with QSignalBlocker(field):
            field.setCurrentIndex(0 if value is None else field.findData(value))

    def _current(self):
        selected = {key: field.currentData() for key, field in self.fields.items()}
        selected.update({key: flag.isChecked() for key, flag in self.flags.items()})
        return dict(selected, seed=self.seed.value())

    @Slot()
    def _change(self):
        """Enable only capabilities supported by the chosen scene and sensors."""
        scene = self.fields["scene"].currentData()
        multi = Path(scene).is_absolute()
        native = scene in _PLANNER_SCENES
        crop = multi or scene in _CROPS
        backend, rig = self.fields["backend"], self.fields["camera_rig"]
        mode = self.fields["calibration"]
        if native:
            self._select("calibration", "off")
        mode.setEnabled(not native)
        if scene == "cylinder":
            self._select("backend", "none")
        backend.setEnabled(scene != "cylinder")
        visual = mode.currentData() == "multi"
        if self.sender() is self.fields["scene"]:
            if multi:
                if backend.currentData() in ("none", "opencv"):
                    self._select("backend", "egl")
                if not isinstance(rig.currentData(), dict):
                    self._select("camera_rig", "04")
            with QSignalBlocker(self.flags["shared_camera"]):
                self.flags["shared_camera"].setChecked(multi)
        self.fields["scene"].setToolTip(scene)
        for key, allowed in (("none", not visual), ("egl", crop or scene == "factory"), ("ue", crop)):
            backend.model().item(backend.findData(key)).setEnabled(allowed)
            if not allowed and backend.currentData() == key:
                self._select("backend", "egl" if key == "ue" and scene == "factory" else "opencv")
        imaging = backend.currentData()
        enabled = imaging in ("egl", "ue")
        rig.setEnabled(enabled)
        self.open_rig.setEnabled(enabled)
        required = multi and imaging == "ue"
        rig.model().item(0).setEnabled(not required)
        if not enabled:
            self._select("camera_rig", None)
        elif required and rig.currentData() is None:
            self._select("camera_rig", "04")
        shared = imaging != "none" and not native
        for key, allowed in (("tag_search", visual), ("shared_camera", shared),
                             ("shared_recording", shared and self.flags["shared_camera"].isChecked())):
            flag = self.flags[key]
            flag.setEnabled(allowed)
            if not allowed:
                with QSignalBlocker(flag):
                    flag.setChecked(False)
        self.fields["media_source"].setEnabled(self.fields["business"].currentData())
        self._invalidate()

    def _import_layout(self):
        """Keep the last valid source. The worker rereads and freezes it at preflight."""
        path, _ = QFileDialog.getOpenFileName(self, "导入巡检布局", str(LAYOUTS), "布局 (*.json *.yaml *.yml)")
        if not path:
            return
        self._invalidate()
        try:
            source = str(Path(path).resolve())
            layout = load_layout(source)
            title = f"{layout['layout_id']} · r{layout['revision']} · {layout_hash(layout)[:8]}"
        except (OSError, TypeError, ValueError, KeyError, IndexError, yaml.YAMLError) as exc:
            self._status("保留当前场景，布局不可用", "bad")
            self.review.setPlainText(str(exc))
            return
        scene = self.fields["scene"]
        index = scene.findData(source)
        if index < 0:
            index = scene.count()
            scene.addItem(title, source)
        else:
            scene.setItemText(index, title)
        scene.setCurrentIndex(index)
        self._status("已导入布局，以预检冻结的修订为准")

    def _import_rig(self):
        """Import a snapshot. No path or later edits of the file reach the checked worker."""
        path, _ = QFileDialog.getOpenFileName(self, "导入摄像头装配", str(LAYOUTS.parent / "cameras"), "装配 (*.json)")
        if not path:
            return
        self._invalidate()
        try:
            from .cameras.schema import load_rig

            snapshot = load_rig(path)
        except (ImportError, OSError, TypeError, ValueError, KeyError, IndexError) as exc:
            self._status("保留当前装配，导入失败", "bad")
            self.review.setPlainText(str(exc))
            return
        rig = self.fields["camera_rig"]
        with QSignalBlocker(rig):
            if isinstance(rig.itemData(rig.count() - 1), dict):
                rig.removeItem(rig.count() - 1)
            rig.addItem(self._label("camera_rig", snapshot), snapshot)
            rig.setCurrentIndex(rig.count() - 1)
        self._invalidate()
        self._status("导入装配将保留原曝光")

    @staticmethod
    def _label(key, value):
        if key in _FLAGS:
            return "开启" if value else "关闭"
        if key == "seed":
            return str(value)
        if isinstance(value, dict):
            return f"{value['rig_id']} · {value['rig_hash'][:10]}"
        return _CHOICES[key][1].get(value, value)

    def _differences(self, selected):
        """Include host-only choices but never print a complete assembly in a change list."""
        if not self.previous:
            return self.notice
        differences = []
        for key, old in self.previous.items():
            new = selected[key]
            if old != new:
                title = _CHOICES[key][0] if key in _CHOICES else _FLAGS.get(key, "随机种子")
                differences.append(f"{title}  {self._label(key, old)} → {self._label(key, new)}")
        if differences:
            return "与上次相比\n" + "\n".join(differences)
        if Path(selected["scene"]).is_absolute():
            return "选择与上次相同 · 布局修订以本次预检为准"
        return "与上次相同"

    def _status(self, message, tone=""):
        self.status.setText(message)
        self.status.setProperty("tone", tone)
        repolish(self.status)

    def _review(self):
        selected = self._current()
        if not selected["business"]:
            business = "离线手动 · 不连接上位机，不推流或交付文件"
        elif selected["media_source"] == "off":
            business = "业务媒体已关闭，03 巡检将在起飞前被拒绝"
        else:
            business = "上位机巡检 · 样例推流和文件交付，独立于虚拟成像"
        if selected["scene"] in _PLANNER_SCENES:
            capabilities = "原生规划 · 遇障悬停、自主避障或直线对照，直线不避障\n不支持校准、寻码和共享采集"
            if selected["scene"] == "cylinder":
                capabilities += "\n无图圆柱演示 · 稳定悬停后自动插入，手动增删后停止自动插入"
        elif selected["backend"] == "none":
            capabilities = "无图 · 仅直线航点，不启用虚拟相机、寻码和避障"
        else:
            search = "发点时可选寻码" if selected["tag_search"] else "寻码关闭"
            capabilities = f"直线航点或巡线 · {search} · 不支持避障"
        lines = [self._differences(selected), business, capabilities,
                 f"ArduCopter + · 模拟 Odin · {self.fields['profile'].currentText()}"]
        if selected["shared_camera"]:
            lines.append("共享下视采集 · " + ("录像开启" if selected["shared_recording"] else "录像关闭"))
        if selected["camera_rig"] is not None:
            lines.append("手动多路记录 · 保留全部订阅原片")
        lines.append(self._summary or "保留 BIN、飞行日志和回放时间线。预检将核对飞行栈和记录空间。")
        self.review.setPlainText("\n".join(lines))
        if self._summary and not self.selection:
            # Missing resource diagnostics follow the resolved lenses and storage budget.
            bar = self.review.verticalScrollBar()
            bar.setValue(bar.maximum())

    def _watch_changed(self, watch):
        """An observer never changes any worker input or invalidates its approval."""
        if self.selection:
            self.selection[1]["watch"] = watch
        self._review()

    def _invalidate(self):
        """Even reverting an edit cannot revive a previous approval or an in-flight check."""
        self._pending = self.selection = self._summary = None
        self.confirm.setEnabled(False)
        self.check.setEnabled(True)
        self._review()
        self._status("预检不会切换当前连接")

    def _start_check(self):
        """A slow filesystem must not suspend telemetry or block cancellation."""
        self._invalidate()
        self.check.setEnabled(False)
        self._status("正在检查飞行栈与容量…")
        self._pending = _Check(self.root, self._current())
        self._pending.finished.connect(self._checked, Qt.ConnectionType.QueuedConnection)
        QThreadPool.globalInstance().start(self._pending.run)

    @Slot(object, object, str)
    def _checked(self, request, session, summary):
        if request is not self._pending:
            return
        self._pending = None
        self.check.setEnabled(True)
        self._summary = summary
        if session is None:
            self._review()
            self._status("预检未通过，已保留当前连接", "bad")
            return
        self.selection = session, dict(request.options, watch=self.flags["watch"].isChecked())
        self._review()
        self._status("预检通过 · 启动后设置锁定", "good")
        self.confirm.setEnabled(True)

    def accept(self):
        if self.selection and self.selection[1] == self._current():
            super().accept()

    def reject(self):
        self._pending = self.selection = None
        super().reject()


def select_session(parent, root, previous) -> tuple[Session, dict] | None:
    """Return the exact checked session and host options. The caller owns the switch."""
    dialog = _SettingsDialog(parent, root, previous)
    try:
        if dialog.exec() == QDialog.DialogCode.Accepted:
            return dialog.selection
        return None
    finally:
        dialog.deleteLater()
