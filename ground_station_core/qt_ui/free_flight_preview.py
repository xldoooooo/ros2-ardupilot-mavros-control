"""自由飞行离线编辑与回放。只读取打开时的航点副本，不持有任务执行或传输接口。"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path
from time import monotonic

from PySide6.QtCore import QIODevice, QSaveFile, QSignalBlocker, Qt, QTimer
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..config import MAX_WAYPOINT_COUNT
from ..free_flight import Mark, Options, Preview, copy_route, draft_bytes, load_draft
from ..waypoint_io import Waypoint, normalize_waypoint
from .free_flight_validation import ValidationPanel
from .free_flight_view import FlightCanvas, SpeedPlot
from .theme import apply_theme
from .widgets import Card, NoWheelDoubleSpinBox

# 同一条示例覆盖共线、连续转弯、中段经停和高度变化。
DEMO = (
    Mark(Waypoint(0, 0, 1.25, 0)),
    Mark(Waypoint(3, 0, 1.25, 0), False),
    Mark(Waypoint(7, 0, 1.25, math.pi / 4), False),
    Mark(Waypoint(7, 4, 1.25, math.pi / 2), False),
    Mark(Waypoint(4, 4, 1.25, math.pi)),
    Mark(Waypoint(1, 4, 1.7, math.pi), False),
    Mark(Waypoint(1, 2, 1.7, -math.pi / 2)),
)


def _button(text, slot, primary=False):
    button = QPushButton(text)
    button.setProperty("role", "primary" if primary else "neutral")
    button.setProperty("compact", True)
    button.clicked.connect(slot)
    return button


class FreeFlightPreview(QWidget):
    """独立工具窗口。交互只改变本地草稿，关闭即停止播放。"""

    def __init__(self, points=(), parent=None):
        super().__init__(parent, Qt.WindowType.Window)
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        self.setWindowTitle("自由飞行 · 离线轨迹与跟踪预测")
        available = self.screen().availableGeometry()
        self.resize(min(1280, available.width() - 40), min(820, available.height() - 70))
        self.preview = None
        self.time = 0.0
        self.timer = QTimer(self, interval=25)
        self.timer.timeout.connect(self._advance)
        root = QVBoxLayout(self)
        top = QHBoxLayout()
        heading = QLabel("自由飞行  /  离线预览")
        heading.setStyleSheet("font-size: 17px; font-weight: 600")
        top.addWidget(heading)
        top.addSpacing(10)
        self.source = QLabel()
        self.source.setTextFormat(Qt.TextFormat.PlainText)
        self.source.setObjectName("mutedLabel")
        top.addWidget(self.source)
        top.addStretch()
        top.addWidget(_button("载入示例", lambda: self.load(DEMO, "示例")))
        top.addWidget(_button("导入 CSV", self._open))
        top.addWidget(_button("保存草稿", self._save))
        root.addLayout(top)
        body = QHBoxLayout()
        root.addLayout(body, 1)
        body.addLayout(self._build_view(), 3)
        tabs = QTabWidget()
        editor = QWidget()
        editor.setLayout(self._build_editor())
        editor.layout().setContentsMargins(0, 6, 0, 0)
        tabs.addTab(editor, "路径与参数")
        self.validation = ValidationPanel()
        self.validation.changed.connect(self.regenerate)
        self.validation.seek.connect(self._seek)
        tabs.addTab(self.validation, "跟踪验证   L1 / L2")
        tabs.setCurrentWidget(self.validation)
        body.addWidget(tabs, 2)
        self.load(copy_route(points) if points else DEMO, "活动航点副本" if points else "示例")

    def _build_view(self):
        layout = QVBoxLayout()
        map_card = Card("轨迹对比", "滚轮缩放。预测点为同步位置，未模拟姿态跟踪。")
        self.canvas = FlightCanvas()
        self.canvas.point_clicked.connect(self._select)
        self.amplify = QCheckBox("放大偏差 ×10")
        self.amplify.setToolTip("仅放大图上预测位置相对同期规划位置的偏差，指标和下方曲线保持原值")
        self.amplify.toggled.connect(self._comparison)
        map_card.title_row.addWidget(self.amplify)
        view = QComboBox()
        view.addItems(("俯视", "3D"))
        view.currentTextChanged.connect(self.canvas.set_view)
        view.currentTextChanged.connect(self.canvas.fit_route)
        map_card.title_row.addWidget(view)
        map_card.title_row.addWidget(_button("全航线", self.canvas.fit_route))
        map_card.content_layout.addWidget(self.canvas, 1)
        self.legend = QLabel()
        map_card.content_layout.addWidget(self.legend)
        layout.addWidget(map_card, 1)
        playback = Card("回放")
        self.graph = QComboBox()
        self.graph.addItems(("三维误差 / cm", "规划速度 / m/s"))
        playback.title_row.addWidget(self.graph)
        self.stats = QLabel()
        playback.title_row.addWidget(self.stats)
        self.plot = SpeedPlot()
        self.graph.currentIndexChanged.connect(self._graph_changed)
        self.plot.seek.connect(self._seek)
        playback.content_layout.addWidget(self.plot)
        actions = QHBoxLayout()
        self.play = _button("播放", self._toggle, True)
        self.play.setMinimumWidth(64)
        actions.addWidget(self.play)
        actions.addWidget(_button("复位", lambda: self._seek(0)))
        self.rate = QComboBox()
        for rate in (0.25, 0.5, 1, 2, 4):
            self.rate.addItem(f"{rate}×", rate)
        self.rate.setCurrentIndex(2)
        actions.addWidget(self.rate)
        self.clock = QLabel()
        self.clock.setMinimumWidth(198)
        self.clock.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        actions.addStretch()
        actions.addWidget(self.clock)
        playback.content_layout.addLayout(actions)
        self.telemetry = QLabel()
        self.telemetry.setObjectName("mutedLabel")
        playback.content_layout.addWidget(self.telemetry)
        layout.addWidget(playback)
        return layout

    def _graph_changed(self):
        self.plot.show_error = self.graph.currentIndex() == 0
        self.plot.update()

    def _comparison(self):
        amplified = self.amplify.isChecked() and self.canvas.prediction is not None
        if self.canvas.amplify != amplified:
            self.canvas.amplify = amplified
            self.canvas.fit_route()
        scale = "偏差 ×10" if amplified else "等比例"
        self.legend.setText(
            "● 经停　○ 经过　 ┄ 原始折线　　 "
            + (
                "<b style='color:#1457bc'>━ 规划</b>　<b style='color:#c25205'>┅ 预测</b>"
                f"　<b style='color:#b33414'>◆ 误差峰值</b>　·　{scale}"
                if self.canvas.prediction
                else "<b style='color:#1457bc'>低速</b> → <b style='color:#008b74'>高速</b>　·　仅规划"
            )
        )

    def _build_editor(self):
        layout = QVBoxLayout()
        card = Card("路径点", "双击修改坐标。首末点固定静止，经过点允许切弯。")
        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(("X / m", "Y / m", "Z / m", "Yaw / °", "到点方式"))
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.verticalHeader().setDefaultSectionSize(36)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.itemChanged.connect(self.regenerate)
        self.table.currentCellChanged.connect(self._selection)
        self.table.setMinimumWidth(388)
        self.table.setToolTip("双击编辑数值，选中一行后可在下方插入新点")
        card.content_layout.addWidget(self.table, 1)
        edit = QHBoxLayout()
        edit.addWidget(_button("＋ 插入", self._insert))
        edit.addWidget(_button("删除", self._remove))
        edit.addStretch()
        edit.addWidget(_button("中间点全经过", lambda: self._all(False)))
        edit.addWidget(_button("全经停", lambda: self._all(True)))
        card.content_layout.addLayout(edit)
        self.detail = QLabel()
        self.detail.setWordWrap(True)
        self.detail.setMinimumHeight(40)
        card.content_layout.addWidget(self.detail)
        layout.addWidget(card, 1)
        params = Card("轨迹参数", "使用三维速度与加速度模长。短边自动缩小半径，零半径或原路折返时降至零速。")
        params.title_row.addWidget(_button("生成轨迹", self.regenerate, True))
        grid = QGridLayout()
        self.fields = {}
        for i, (key, title, unit) in enumerate(
            (
                ("speed", "限速", "m/s"),
                ("radius", "转弯半径", "m"),
                ("acceleration", "加速度", "m/s²"),
                ("deceleration", "减速度", "m/s²"),
                ("hold", "经停时间", "s"),
            )
        ):
            spin = NoWheelDoubleSpinBox()
            spin.setRange(0.0 if key in ("hold", "radius") else 0.01, 999.0)
            spin.setSingleStep(0.05)
            spin.setSuffix(f" {unit}")
            spin.setValue(getattr(Options(), key))
            spin.setKeyboardTracking(False)
            spin.setAccessibleName(title)
            spin.valueChanged.connect(self.regenerate)
            self.fields[key] = spin
            grid.addWidget(QLabel(title), i // 2, i % 2 * 2)
            grid.addWidget(spin, i // 2, i % 2 * 2 + 1)
        params.content_layout.addLayout(grid)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        params.content_layout.addWidget(self.summary)
        layout.addWidget(params)
        return layout

    def load(self, marks, name=None, row=0):
        """替换本窗口的表格，锁定首末点，避免逐格重算。"""
        if name:
            self.source.setText(f"{name[:22]}  ·  仅预览，不下发，不执行巡检或校准")
        with QSignalBlocker(self.table):
            self.table.clearContents()
            self.table.setRowCount(len(marks))
            for i, mark in enumerate(marks):
                for col, value in enumerate((*mark.point[:3], math.degrees(mark.point.yaw))):
                    item = QTableWidgetItem(str(value))
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    self.table.setItem(i, col, item)
                self._set_mode(i, mark.stop)
            self.table.setCurrentCell(row, 0)
        self.regenerate()
        self.canvas.fit_route()

    def _set_mode(self, row, stop=True):
        """增删航点后按最新行号锁定两个端点。"""
        mode = QComboBox()
        mode.setAccessibleName(f"点 {row + 1} 到点方式")
        if row in (0, self.table.rowCount() - 1):
            mode.addItem("起点" if not row else "终点")
            mode.setEnabled(False)
        else:
            mode.addItems(("经停", "经过"))
            mode.setCurrentIndex(int(not stop))
            mode.currentIndexChanged.connect(self.regenerate)
        self.table.setCellWidget(row, 4, mode)

    def marks(self):
        points = []
        for i in range(self.table.rowCount()):
            try:
                x, y, z, yaw = (float(self.table.item(i, j).text()) for j in range(4))
                point = normalize_waypoint((x, y, z, math.radians(yaw)))
            except ValueError as exc:
                raise ValueError(f"点 {i + 1} 的坐标或航向无效") from exc
            points.append(Mark(point, self.table.cellWidget(i, 4).currentIndex() == 0))
        return tuple(points)

    def _all(self, stop):
        for i in range(1, self.table.rowCount() - 1):
            combo = self.table.cellWidget(i, 4)
            with QSignalBlocker(combo):
                combo.setCurrentIndex(int(not stop))
        self.regenerate()

    def _insert(self):
        try:
            points = list(self.marks())
        except ValueError as exc:
            self.detail.setText(str(exc))
            return
        if len(points) >= MAX_WAYPOINT_COUNT:
            self.detail.setText("航点数量已达上限")
            return
        i = max(1, self.table.currentRow() + 1)
        before = points[i - 1].point
        if i < len(points):
            xyz = [(a + b) / 2 for a, b in zip(before[:3], points[i].point[:3])]
        else:
            xyz = (before.x + 1.0, before.y, before.z)
        points.insert(i, Mark(Waypoint(*xyz, before.yaw), i == len(points)))
        self.load(points, row=i)

    def _remove(self):
        if self.table.rowCount() <= 1:
            return
        row = self.table.currentRow()
        if row < 0:
            return
        with QSignalBlocker(self.table):
            self.table.removeRow(row)
            for i in range(self.table.rowCount()):
                self._set_mode(i, self.table.cellWidget(i, 4).currentIndex() == 0)
            self.table.setCurrentCell(min(row, self.table.rowCount() - 1), 0)
        self.regenerate()

    def regenerate(self):
        """参数或航线变化即清掉旧回放，错误只影响本窗口。"""
        self._pause()
        try:
            options = Options(**{k: v.value() for k, v in self.fields.items()})
            self.preview = Preview(self.marks(), options)
        except ValueError as exc:
            self.preview = None
            self.detail.setText(str(exc))
            self.stats.clear()
            self.summary.clear()
            self.clock.clear()
            self.telemetry.clear()
        if self.preview:
            self.preview = self.validation.evaluate(self.preview, options)
        else:
            self.validation.clear()
        prediction = self.validation.prediction
        self.canvas.set_preview(self.preview, prediction)
        self.plot.preview = self.preview
        self.plot.prediction = prediction
        if prediction is None:
            self.graph.setCurrentIndex(1)
        elif not self.graph.isEnabled():
            self.graph.setCurrentIndex(0)
        self.graph.setEnabled(prediction is not None)
        self.amplify.setEnabled(prediction is not None)
        self._comparison()
        self.plot.update()
        self.play.setEnabled(self.preview is not None)
        if not self.preview:
            return
        p = self.preview
        duration = f"{p.duration:.2f} s"
        if p.time_scale > 1:
            duration += f" (运动 ×{p.time_scale:.2f})"
        self.stats.setText(f"{p.length:.2f} m　·　{duration}　·　峰速 {p.peak_speed:.2f} m/s")
        reduced = sum(0 < r < options.radius - 1e-8 for r in p.radii)
        stopped = sum(not m.stop and p.sample(t).speed < 1e-8 for m, t in zip(p.marks, p.times))
        message = f"{len(p.intervals)} 段　·　峰值加速度 {p.peak_acceleration:.2f} m/s²"
        if reduced:
            message += f"　·　{reduced} 处缩小半径"
        if stopped:
            message += f"　·　{stopped} 个经过点需降至零速"
        self.summary.setText(message)
        self._selection()
        self._seek(0)
        self.canvas.fit_new_route()

    def _selection(self):
        i = self.table.currentRow()
        self.canvas.selected = i
        self.canvas.invalidate()
        p = self.preview
        if not p or not 0 <= i < len(p.marks):
            return
        frame = p.sample(p.times[i])
        offset = math.dist(frame.pose[:3], p.marks[i].point[:3])
        text = f"点 {i + 1}　·　{p.times[i]:.2f} s　·　{frame.speed:.2f} m/s"
        if p.radii[i]:
            text += f"\n实际半径 {p.radii[i]:.2f} m　·　切弯偏离 {offset:.2f} m"
        self.detail.setText(text)

    def _select(self, row):
        self.table.setCurrentCell(row, 0)
        self._seek(self.preview.times[row])

    def _toggle(self):
        if self.timer.isActive():
            self._pause()
        else:
            if self.time >= self.preview.duration:
                self._seek(0)
            self.last_tick = monotonic()
            self.play.setText("暂停")
            self.timer.start()

    def _pause(self):
        self.timer.stop()
        self.play.setText("播放")

    def _advance(self):
        now = monotonic()
        self._seek(self.time + (now - self.last_tick) * self.rate.currentData())
        self.last_tick = now

    def _seek(self, time):
        if not self.preview:
            return
        self.time = self.plot.time = max(0.0, min(self.preview.duration, time))
        frame = self.canvas.frame = self.preview.sample(self.time)
        error = ""
        if self.validation.prediction:
            pos = self.canvas.predicted = self.validation.prediction.position(self.time)
            error = f"　　误差 {100 * math.dist(pos, frame.pose[:3]):.2f} cm"
        self.canvas.update()
        self.plot.update()
        action = "经停" if frame.holding else "前往"
        if self.time >= self.preview.duration:
            self._pause()
            action = "到达"
        self.clock.setText(
            f"{self.time:.2f} / {self.preview.duration:.2f} s   ·   {action} {frame.target + 1} 号点"
        )
        self.telemetry.setText(
            f"速度 {frame.speed:.2f} m/s　　加速度 {frame.acceleration:.2f} m/s²"
            f"　　高度 {frame.pose[2]:.2f} m　　航向 {math.degrees(frame.pose[3]):.1f}°{error}"
        )

    def _open(self):
        name, _ = QFileDialog.getOpenFileName(self, "导入地面站航线或离线草稿", "", "CSV (*.csv)")
        if name:
            try:
                self.load(load_draft(Path(name)), Path(name).name)
            except (ValueError, OSError, csv.Error) as exc:
                QMessageBox.warning(self, "未导入航线", str(exc))

    def _save(self):
        if not self.preview:
            QMessageBox.warning(self, "无法保存", "请先修正航点。")
            return
        name, _ = QFileDialog.getSaveFileName(self, "保存离线航点草稿", "free-flight.csv", "CSV (*.csv)")
        if not name:
            return
        output = QSaveFile(name)
        data = draft_bytes(self.preview.marks)
        if (
            not output.open(QIODevice.OpenModeFlag.WriteOnly)
            or output.write(data) != len(data)
            or not output.commit()
        ):
            QMessageBox.warning(self, "保存失败", output.errorString())


if __name__ == "__main__":
    app = QApplication(sys.argv)
    apply_theme(app)
    window = FreeFlightPreview()
    window.show()
    sys.exit(app.exec())
