"""离线预览的检查面板。验证模型独立于 Qt，面板只选择条件、展示结果和发送定位时间。"""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from trajectory_validation.limits import check_limits
from trajectory_validation.profile import load_profile
from trajectory_validation.tracking import predict

from ..config import PROJECT_ROOT
from ..free_flight import Preview
from .widgets import Card

_PROFILES = PROJECT_ROOT / "config" / "aircraft"
_REBUILD = "请运行 bash scripts/ground/build_free_flight.sh 后重开地面站"


def _table(headers):
    table = QTableWidget(0, len(headers))
    table.setHorizontalHeaderLabels(headers)
    table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
    table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
    table.verticalHeader().hide()
    table.verticalHeader().setDefaultSectionSize(26)
    table.setMinimumHeight(88)
    table.setToolTip("单击一行定位到对应时刻")
    return table


def _row(table, t, cells, warning=False):
    row = table.rowCount()
    table.insertRow(row)
    for col, value in enumerate(cells):
        item = QTableWidgetItem(value)
        item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
        item.setData(Qt.ItemDataRole.UserRole, t)
        if warning:
            item.setForeground(QColor("#b33414"))
            item.setBackground(QColor("#fff1e9"))
        table.setItem(row, col, item)


class ValidationPanel(QWidget):
    """L1 或 L2 单独不可用时，保留其他可用结果并提示原因。"""

    changed = Signal()
    seek = Signal(float)

    def __init__(self):
        super().__init__()
        self.prediction = None
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 6, 0, 0)
        settings = QHBoxLayout()
        self.aircraft = QComboBox()
        self.aircraft.addItems(["uav003", "uav002", "uav001", "simulation"])
        self.aircraft.setToolTip("本机 config/aircraft 下的 control.yaml，与连接设备无关")
        self.delay = QSpinBox()
        self.delay.setRange(0, 1000)
        self.delay.setSuffix(" ms")
        self.delay.setValue(60)
        self.delay.setKeyboardTracking(False)
        self.delay.setSingleStep(10)
        self.delay.setToolTip("控制输出额外延迟，取整到最近的控制周期")
        self.pulse = QCheckBox("5–8 s 扰动")
        self.pulse.setChecked(True)
        self.pulse.setToolTip("在世界坐标系叠加加速度 (+0.25, −0.12, +0.08) m/s²")
        for w in (self.aircraft, QLabel("额外延迟"), self.delay, self.pulse):
            settings.addWidget(w)
        layout.addLayout(settings)

        limits = Card("L1   参考轨迹约束", "按本地平滑航点参考限额检查。点击各项可跳到峰值时刻。")
        self.stretch = QCheckBox("按限额放慢")
        self.stretch.setToolTip("统一拉长运动时间，保持路径和经停时间。取消即可还原。")
        limits.title_row.addWidget(self.stretch)
        self.status = QLabel()
        self.status.setWordWrap(True)
        limits.content_layout.addWidget(self.status)
        self.peaks = _table(("检查项", "峰值", "上限", "单位", "时刻 / s"))
        self.peaks.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        limits.content_layout.addWidget(self.peaks, 1)
        layout.addWidget(limits, 4)

        tracking = Card("L2   闭环跟踪预测", "PD+DOB 与理想质点模型，未模拟姿态内环、定位误差及电机动态。")
        self.jump = QPushButton("定位峰值")
        self.jump.setProperty("role", "neutral")
        self.jump.setProperty("compact", True)
        self.jump.clicked.connect(lambda: self.seek.emit(self.prediction.peak_time))
        tracking.title_row.addWidget(self.jump)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        tracking.content_layout.addWidget(self.summary)
        self.points = _table(("航点", "跟踪/cm", "距航点/cm", "速率 m/s", "停稳/s"))
        self.points.horizontalHeaderItem(1).setToolTip("计划经过或到达时刻，预测位置与规划位置的三维距离")
        self.points.horizontalHeaderItem(2).setToolTip("同一时刻预测位置到输入航点的距离，包含规划切弯偏离")
        tracking.content_layout.addWidget(self.points, 1)
        self.note = QLabel()
        self.note.setObjectName("mutedLabel")
        self.note.setWordWrap(True)
        tracking.content_layout.addWidget(self.note)
        layout.addWidget(tracking, 5)
        for table in (self.points, self.peaks):
            table.itemClicked.connect(lambda item: self.seek.emit(item.data(Qt.ItemDataRole.UserRole)))
        for signal in (
            self.aircraft.currentTextChanged,
            self.delay.valueChanged,
            self.pulse.toggled,
            self.stretch.toggled,
        ):
            signal.connect(lambda: self.changed.emit())
        self.clear()

    def clear(self):
        self.prediction = None
        self.points.setRowCount(0)
        self.peaks.setRowCount(0)
        self.jump.setEnabled(False)
        self.status.setText("请先检查路径点和参数")
        self.summary.clear()
        self.note.clear()

    def evaluate(self, preview, options):
        """先评估用户输入，再按需重定时。重定时后两层都使用新参考。"""
        self.clear()
        try:
            profile = load_profile(_PROFILES / self.aircraft.currentText() / "control.yaml")
        except ValueError as exc:
            self.status.setText(str(exc))
            self.summary.setText("无可用控制档案，仅显示规划轨迹")
            return preview

        try:
            checks = check_limits(preview, profile)
            if self.stretch.isChecked() and checks.scale > 1:
                slower = Preview(preview.marks, options, time_scale=checks.scale)
                checks = check_limits(slower, profile)
                preview = slower
            if checks.violations:
                self.status.setText(f"{len(checks.violations)} 项超限　·　建议运动时间 ×{checks.scale:.3f}")
            else:
                self.status.setText(f"未发现超限　·　运动时间 ×{preview.time_scale:.3f}")
            for peak in sorted(checks.peaks, key=lambda p: not p.exceeded):
                _row(
                    self.peaks,
                    peak.time,
                    (peak.name, f"{peak.value:.4g}", f"{peak.limit:.4g}", peak.unit, f"{peak.time:.2f}"),
                    peak.exceeded,
                )
        except AttributeError:
            self.status.setText(_REBUILD)
        except (ValueError, ArithmeticError) as exc:
            self.status.setText(f"无法检查约束，保留原规划。{exc}")

        try:
            q = self.prediction = predict(preview, profile, self.delay.value(), self.pulse.isChecked())
        except (ImportError, AttributeError):
            self.summary.setText(f"预测模块不可用，{_REBUILD}")
            return preview
        except (ValueError, TypeError, RuntimeError, ArithmeticError) as exc:
            self.summary.setText(f"无法预测。{exc}")
            return preview

        self.jump.setEnabled(True)
        self.summary.setText(
            f"<b>三维峰值 {q.peak * 100:.2f} cm</b>　@ {q.peak_time:.2f} s　·　RMS {q.rms * 100:.2f} cm<br>"
            f"水平横偏 {q.cross_track * 100:.2f} cm　·　垂直 {q.vertical * 100:.2f} cm　·　倾角 {q.tilt:.1f}°<br>"
            f"油门 {q.throttle[0] * 100:.1f}–{q.throttle[1] * 100:.1f}%　·　触限 {q.limited_ticks} 拍　·　终点后峰值 {q.terminal_peak * 100:.2f} cm"
        )
        self.summary.setToolTip(f"姿态指令角速度峰值 {q.angular_rate:.2f} °/s。触限统计加速度、倾角和油门。")
        missed = 0
        for i, (mark, t, point) in enumerate(zip(preview.marks, preview.times, q.points)):
            kind = "起" if i == 0 else "停" if mark.stop else "过"
            stable = "—"
            if i and mark.stop:
                stable = f"{point.settled:.2f}" if point.settled is not None else "未确认"
                missed += point.settled is None
            _row(
                self.points,
                t,
                (
                    f"{i + 1}  {kind}",
                    f"{point.error * 100:.2f}",
                    f"{point.distance * 100:.2f}",
                    f"{point.speed:.3f}",
                    stable,
                ),
                stable == "未确认",
            )
        extra = f"　·　{missed} 点未确认停稳" if missed else ""
        self.note.setText(
            f"质点模型 {profile['control_frequency']:g} Hz　·　额外延迟 {q.delay_ms:g} ms{extra}"
        )
        self.points.horizontalHeaderItem(4).setToolTip(
            f"计划到点后，位置误差 ≤ {profile['waypoint_tolerance']:g} m 且速度 ≤ "
            f"{profile['waypoint_arrival_speed_tolerance']:g} m/s 连续 {profile['waypoint_hold_seconds']:g} s "
            "所需时间。中间点只在经停期间判断，终点另观察 3 s。"
        )
        return preview
