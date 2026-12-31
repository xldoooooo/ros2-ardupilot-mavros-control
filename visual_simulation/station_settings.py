"""Select and preflight the original station's isolated, immutable SITL inputs.

The host keeps business and media preferences. Only the flight experiment goes
to Session, and neither preflight nor cancellation owns any running vehicle.
"""

from __future__ import annotations

from PySide6.QtCore import QObject, Qt, QThreadPool, Signal, Slot
from PySide6.QtWidgets import (
    QDialog,
    QDialogButtonBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QSpinBox,
    QVBoxLayout,
)

from ground_station_core.qt_ui.widgets import DownwardComboBox, repolish

from .preflight import resources
from .session import Session

# Keep this list small. Custom assemblies and research scenes use the workbench.
_CHOICES = {
    "scene": ("场地", {"fuyang": "富阳十点", "standard": "标准三标记", "tag13": "13 米直线"}),
    "calibration": ("校准", {"timed": "定时 · 每点 5 秒", "off": "关闭", "multi": "视觉多码 · OpenCV"}),
    "business": ("运行方式", {False: "离线手动", True: "上位机巡检"}),
    "media_source": ("业务媒体", {"sample": "样例文件", "off": "关闭"}),
}
# Whitelist only portable station choices. Never persist a URL, credential or aircraft setting here.
_DEFAULTS = {"scene": "fuyang", "calibration": "timed", "business": False, "media_source": "sample", "seed": 42}


def _options(values):
    """A stale capability or unknown target must not silently select another flight profile."""
    if not isinstance(values, dict) or values.keys() - _DEFAULTS.keys():
        raise ValueError("隔离仿真设置包含不支持的选项")
    options = {**_DEFAULTS, **values}
    for name, (title, choices) in _CHOICES.items():
        value = options[name]
        if type(value) is not type(_DEFAULTS[name]) or value not in choices:
            raise ValueError(f"不支持的{title}设置")
    if type(options["seed"]) is not int or not 0 <= options["seed"] <= 2**31 - 1:
        raise ValueError("随机种子须为非负 32 位有符号整数")
    return options


def _preflight(root, options):
    """Construct a detached session. The summary performs the read-only capacity check."""
    mode = options["calibration"]
    experiment = {
        "video": {"backend": "opencv", "residual_px": 0} if mode == "multi" else {"backend": "none"},
        "correction": "multi" if mode == "multi" else "off",
        "timed_calibration": mode == "timed",
    }
    candidate = Session(root, options["scene"], experiment, options["seed"])
    missing = resources(candidate.spec, manual=True)
    if missing:
        raise ValueError("\n".join(missing))
    return candidate, candidate.summary(missing)


def prepare_session(root, options: dict) -> Session:
    """Validate one explicit choice before switching clients or starting any processes."""
    return _preflight(root, _options(options))[0]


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
    """Require a separate, explicit acceptance after every change to effective settings."""

    def __init__(self, parent, root, previous, business_available):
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
        layout.setContentsMargins(16, 12, 16, 12)
        layout.setSpacing(9)
        heading = QLabel(f"本机隔离 SITL   ·   ROS 域 {Session.domain_id}   ·   仅回环")
        heading.setObjectName("cardTitle")
        layout.addWidget(heading)
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(8)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        self.fields = {}
        for index, (name, (title, choices)) in enumerate(_CHOICES.items()):
            field = DownwardComboBox()
            field.setObjectName(name)
            field.setAccessibleName(title)
            for value, label in choices.items():
                field.addItem(label, value)
            field.setCurrentIndex(field.findData(initial[name]))
            row, col = divmod(index, 2)
            grid.addWidget(QLabel(title), row, col * 2)
            grid.addWidget(field, row, col * 2 + 1)
            self.fields[name] = field
        self.business_available = business_available
        if not business_available:
            self.fields["business"].setCurrentIndex(0)
            self.fields["business"].setEnabled(False)
        self.seed = QSpinBox()
        self.seed.setRange(0, 2**31 - 1)
        self.seed.setValue(initial["seed"])
        self.seed.setAccessibleName("随机种子")
        grid.addWidget(QLabel("随机种子"), 2, 0)
        grid.addWidget(self.seed, 2, 1)
        model = QLabel("ArduCopter +   ·   模拟 Odin")
        model.setObjectName("mutedLabel")
        grid.addWidget(model, 2, 2, 1, 2)
        layout.addLayout(grid)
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
            field.currentIndexChanged.connect(self._invalidate)
        self.seed.valueChanged.connect(self._invalidate)
        self._invalidate()
        self.resize(566, 406)

    def _current(self):
        selected = {key: field.currentData() for key, field in self.fields.items()}
        selected["business"] = self.business_available and selected["business"]
        return dict(selected, seed=self.seed.value())

    def _differences(self, selected):
        """Use the same labels as the controls, including when a capability is unavailable."""
        if not self.previous:
            return self.notice
        differences = []
        for key, (title, choices) in _CHOICES.items():
            old, new = self.previous[key], selected[key]
            if old != new:
                differences.append(f"{title}  {choices[old]} → {choices[new]}")
        if self.previous["seed"] != selected["seed"]:
            differences.append(f"随机种子  {self.previous['seed']} → {selected['seed']}")
        return "与上次相同" if not differences else "与上次相比\n" + "\n".join(differences)

    def _status(self, message, tone=""):
        self.status.setText(message)
        self.status.setProperty("tone", tone)
        repolish(self.status)

    def _invalidate(self):
        """Even reverting an edit cannot revive a previous approval or an in-flight check."""
        self._pending = self.selection = None
        self.confirm.setEnabled(False)
        self.check.setEnabled(True)
        selected = self._current()
        self.fields["media_source"].setEnabled(selected["business"])
        if not selected["business"]:
            business = "离线手动 · 不连接上位机，不推流或交付文件"
            if not self.business_available:
                business += "。上位机巡检暂不可用"
        elif selected["media_source"] == "off":
            business = "业务媒体已关闭，03 巡检将在起飞前被拒绝"
        else:
            business = "上位机巡检 · 样例推流和文件交付，独立于虚拟成像"
        visual = selected["calibration"] == "multi"
        recording = "OpenCV 单路下视 · 另存图像" if visual else "无图 · 不启用虚拟相机"
        self._overview = "\n".join([self._differences(selected), business,
                                    "直线航点 · 不启用自动寻码、避障或 UE 观察"])
        self.review.setPlainText(f"{self._overview}\n\n{recording}\n保留 BIN、飞行日志和回放时间线。"
                                 "\n预检将核对本机飞行栈、ArduPilot 和记录空间。")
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
        if session is None:
            self._status("预检未通过，已保留当前连接", "bad")
            self.review.setPlainText(f"{summary}\n\n{self._overview}")
            return
        self.selection = session, request.options
        self.review.setPlainText(f"{self._overview}\n\n{summary}")
        self._status("预检通过 · 启动后设置锁定", "good")
        self.confirm.setEnabled(True)

    def accept(self):
        if self.selection and self.selection[1] == self._current():
            super().accept()

    def reject(self):
        self._pending = self.selection = None
        super().reject()


def select_session(parent, root, previous, *, business_available=False) -> tuple[Session, dict] | None:
    """Return the exact checked session and host options. The caller owns the switch."""
    dialog = _SettingsDialog(parent, root, previous, business_available)
    try:
        if dialog.exec() == QDialog.DialogCode.Accepted:
            return dialog.selection
        return None
    finally:
        dialog.deleteLater()
