"""Calibration evidence, event navigation and the same statistics as headless export."""

from __future__ import annotations

import json
import math
from bisect import bisect_right
from operator import itemgetter

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QAbstractItemView,
    QLineEdit,
    QPlainTextEdit,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..line.overlay import status as line_status
from .ui import STREAMS, button, details, label, row

STAGES = {
    "flight": "实飞轨迹", "mode": "飞行模式", "lane": "主 EKF",
    "start": "启动", "leg": "航段", "camera": "相机", "detection": "识别", "estimate": "求解",
    "application": "应用确认", "active": "变换生效", "final_sample": "最终样本",
    "fusion_wait": "等待融合", "fused": "融合稳定", "failed": "失败", "cancelled": "取消",
    "mission": "任务", "shove": "物理扰动", "odin": "里程计",
    "service": "校准服务", "calibration": "机载校准", "command": "命令", "session": "会话",
    "cancel_requested": "请求取消", "preflight": "飞前核验", "restart": "服务重启",
    "baseline_hold": "基线悬停", "baseline_resume": "恢复航线", "outage": "中断",
    "delay_raw": "raw 延迟", "fcu": "飞控", "landed": "已降落", "job": "建立作业",
    "camera_ready": "相机就绪", "apply_request": "提交修正", "ack": "应用应答",
    "window": "提交滑窗", "clear": "清窗", "job_finished": "作业结束",
    "line_gap": "缺线", "line_reacquired": "重获", "line_first": "首次采用",
    "line_extension": "延长线", "line_straight": "原直线", "line_open": "相机取用",
    "line_returning": "平滑回退", "line_settling": "等待基准稳定",
    "line_release_requested": "交出相机", "line_close": "关闭相机", "line_released": "已释放",
    "line_resume": "恢复巡线", "line_applied": "暂停巡线", "line_fused": "机载稳定",
    "line_start": "巡线开始", "line_stop": "巡线结束", "line_injected_exit": "视觉退出",
}
UNKNOWN = "—"
PHASES = {
    "start": "作业开始", "camera_open": "申请相机", "detection": "首帧结果", "accepted": "首次采纳",
    "estimated": "估计完成", "release": "释放相机", "active": "变换生效", "ack": "应用应答",
    "application": "应用确认", "final_sample": "最终样本", "fusion_wait": "等待融合",
    "fused": "报告稳定", "next_leg": "进入下一段", "terminal": "任务终态",
}


def _cell(value):
    if value is None:
        return UNKNOWN
    if isinstance(value, bool):
        return "是" if value else "否"
    if isinstance(value, float):
        return f"{value:.6g}"
    if isinstance(value, (list, dict)):
        return json.dumps(value, ensure_ascii=False, separators=(", ", ": "))
    return str(value)


def _status(record, t):
    """Expose what each participant actually reported, including the final sample identity."""
    if record is None or t is None:
        return {}
    data = {"时间 s": f"{t:.5f}"}
    flight = record.manifest.get("flight")
    if flight:
        if "segment" in flight:
            data["空中片段"] = flight["segment"]
            data["所属 ARM 航次"] = flight["arm_number"] or "缺少起点"
            if not flight["closed"]:
                data["落地标记"] = "缺少 EV 18"
        else:
            data["航次"] = flight["number"]
        data["画面来源"] = "主 EKF 位姿 · 虚拟投影"
        if pose := record.at("ekf", t):
            data["飞控时间 µs"] = pose["source_us"]
            data["主 EKF 通道"] = pose["lane"]
            data["水平速度 m/s"] = math.hypot(*pose["velocity"][:2])
    ref = record.at("reference", t)
    if ref:
        data["参考航点 #"] = ref.get("waypoint")
        progress = ref.get("progress")
        data["进度样本时间 s"] = f"{ref['t']:.5f}"
        data["采样航段进度"] = f"{progress:.2%}" if progress is not None else None
        data["模式"] = ref.get("mode")
    data.update(line_status(record, t))
    for key, (name, _) in STREAMS.items():
        obs = record.at(key, t)
        if obs:
            x, y, z, _, _, yaw = obs["pose"]
            data[f"{name}  m / °"] = f"{x:.3f}   {y:.3f}   {z:.3f}   {math.degrees(yaw):.2f}"
            if key == "raw" and obs.get("error"):
                dx, dy, angle = obs["error"]
                data["注入误差 m / °"] = f"{dx:.3f}   {dy:.3f}   {math.degrees(angle):.2f}"
        elif not flight:
            data[f"{name}  m / °"] = None
    events = record.streams.get("events", ())
    index = bisect_right(events, t, key=itemgetter("t"))
    recent = events[index-1] if index else {}
    data["最近事件"] = recent.get("detail")
    if flight:
        return data
    status = record.at("status", t) or {}
    data["机载校准中"] = status.get("calibration")
    data["融合与校准状态"] = status.get("calibration_detail")
    data["保护原因"] = status.get("failsafe")
    service = record.at("service", t, max_age=None) or {}
    for key, text in (("t", "服务状态时间 s"), ("operation", "操作"), ("tag_id", "Tag ID"),
                      ("job", "服务 job"), ("owner", "相机所有者"), ("camera_released", "资源已释放"),
                      ("accepted", "采样接收"), ("rejected", "采样拒绝"), ("state", "服务阶段"),
                      ("application", "应用状态"), ("window", "滑窗成员"), ("window_revision", "滑窗 revision")):
        data[text] = service.get(key)
    # A transform with valid=False is evidence. Recording.at would hide it.
    states = record.streams.get("correction", ())
    i = bisect_right(states, t, key=itemgetter("t")) - 1
    state = states[i] if i >= 0 else {}
    data["状态样本时间 s"] = state.get("t")
    data["已应用 job"] = state.get("job")
    for key, text in (("session", "当前 session"), ("revision", "当前 revision"), ("valid", "当前有效"),
                      ("final_available", "最终样本可用"), ("final_session", "样本 session"),
                      ("final_revision", "样本 revision"), ("final_valid", "样本修正有效")):
        data[text] = state.get(key)
    transform = state.get("transform")
    if transform:
        x, y, angle = transform
        data["变换 XY / yaw"] = f"{x:.4f} m   {y:.4f} m   {math.degrees(angle):.3f}°"
    return data


def _table(headers):
    table = QTableWidget(0, len(headers))
    table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
    table.verticalHeader().hide()
    table.setAlternatingRowColors(True)
    table.setHorizontalHeaderLabels(headers)
    table.verticalHeader().setDefaultSectionSize(26)
    table.horizontalHeader().setStretchLastSection(True)
    return table


def _fill(table, a, b):
    keys = list(dict.fromkeys([*a, *b]))
    table.setRowCount(len(keys))
    table.setColumnHidden(2, not b)
    for i, key in enumerate(keys):
        for j, text in enumerate((str(key), _cell(a.get(key)), _cell(b.get(key)))):
            item = table.item(i, j)
            if item is None:
                item = QTableWidgetItem()
                table.setItem(i, j, item)
            item.setText(text)
            item.setToolTip(text)


def _flatten(mapping, prefix=""):
    """Expand a list of jobs or waypoints instead of squeezing its entire JSON into a cell."""
    values = {}
    for key, value in mapping.items():
        name = f"{prefix} / {key}" if prefix else key
        if isinstance(value, dict) and value:
            values.update(_flatten(value, name))
        elif isinstance(value, list) and value and all(isinstance(v, dict) for v in value):
            for index, child in enumerate(value):
                values.update(_flatten(child, f"{name}[{index}]"))
        else:
            values[name] = value
    return values


class Evidence(QTabWidget):
    """Events remain separate from status messages, especially ACK and final fusion."""

    seek = Signal(float)
    warning = Signal(str)
    filtered = Signal(object)

    def __init__(self):
        super().__init__()
        self.record = self.other = None
        self.t, self.other_t = 0., None
        self.stats = None
        self.phase_index = []
        self.visible_indices = []
        self.visible_times = []
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 4, 0, 0)
        layout.setSpacing(3)
        self.search = QLineEdit()
        self.search.setPlaceholderText("阶段、job、session、revision=2、原因")
        self.search.textChanged.connect(self.apply_filter)
        self.open = button("事件详情", self.inspect)
        self.source = button("源帧", self.pick_source, tip="识别事件可按采集时间定位源帧")
        self.source.setEnabled(False)
        layout.addLayout(row(self.search, self.source, self.open))
        self.events = _table(["时间 s", "阶段", "详情"])
        self.events.setColumnWidth(0, 80)
        self.events.setColumnWidth(1, 90)
        self.events.cellClicked.connect(self.pick)
        self.events.cellDoubleClicked.connect(self.inspect)
        layout.addWidget(self.events)
        self.details = label("点选事件跳转，双击查看原始字段")
        self.details.setMinimumWidth(1)
        layout.addWidget(self.details)
        self.addTab(page, "事件")
        self.status = _table(["观测", "A", "B"])
        self.status.setColumnWidth(0, 144)
        self.status.setColumnWidth(1, 198)
        self.addTab(self.status, "交接与位姿")
        self.phases = _table(["A · Tag / job", "报告阶段", "时间 s", "距开始 ms"])
        self.phases.setColumnWidth(0, 158)
        self.phases.cellClicked.connect(self.phase_jump)
        self.addTab(self.phases, "阶段时序")
        self.metrics = _table(["离线指标", "A", "B"])
        self.metrics.setColumnWidth(0, 295)
        self.metrics.setColumnWidth(1, 140)
        self.addTab(self.metrics, "指标")
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1200)
        self.addTab(self.log, "日志")
        self.currentChanged.connect(self.show_current)

    def set_records(self, record, other):
        if record is not self.record:
            self.events.setRowCount(0)
            self.visible_indices = []
            self.visible_times = []
            self.search.clear()
            self.details.setText("点选事件跳转，双击查看原始字段")
        self.record, self.other = record, other
        self.stats = None
        self.phase_index = []
        self.metrics.setRowCount(0)
        self.phases.setRowCount(0)
        if record is None:
            self.status.setRowCount(0)
            self.source.setEnabled(False)
            self.open.setEnabled(False)
            return
        events = record.streams.get("events", ())
        if self.events.rowCount() != len(events):
            self.events.setRowCount(len(events))
            for i, e in enumerate(events):
                stage = e.get("stage", "")
                readable = STAGES.get(stage, stage)
                text = json.dumps(e, indent=2, ensure_ascii=False)
                for j, value in enumerate((f"{e['t']:.4f}", readable, str(e.get("detail", "")))):
                    item = QTableWidgetItem(value)
                    if stage in ("failed", "cancelled"):
                        item.setForeground(QColor("#af3e2b"))
                    elif stage == "fused":
                        item.setForeground(QColor("#087557"))
                    item.setToolTip(text)
                    self.events.setItem(i, j, item)
            self.apply_filter()
        self.open.setEnabled(bool(events))

    def apply_filter(self):
        needle = self.search.text().strip().casefold()
        self.visible_indices = []
        for i in range(self.events.rowCount()):
            if "=" in needle:
                field, expected = needle.split("=", 1)
                event = self.record.streams["events"][i]
                visible = field in event and _cell(event[field]).casefold() == expected
            else:
                words = self.events.item(i, 0).toolTip() + self.events.item(i, 1).text()
                visible = needle in words.casefold()
            self.events.setRowHidden(i, not visible)
            if visible:
                self.visible_indices.append(i)
        self.visible_times = [self.record.streams["events"][i]["t"] for i in self.visible_indices]
        self.filtered.emit(self.visible_times)
        if self.currentIndex() == 0:
            self.show_current()
            if self.events.currentRow() >= 0:
                self.events.scrollToItem(self.events.currentItem())

    def pick(self, index, _column):
        self.seek.emit(self.record.streams["events"][index]["t"])

    def pick_source(self):
        index = self.events.currentRow()
        if index >= 0:
            capture = self.record.streams["events"][index].get("source_t")
            if capture is not None:
                self.seek.emit(capture)

    def inspect(self):
        index = self.events.currentRow()
        if index >= 0:
            details(self, "事件原文", self.events.item(index, 0).toolTip())

    def _phases(self):
        """Use observed times only. Missing final samples and fusion stay unknown after ACK."""
        jobs = self.stats[0].get("jobs", [])
        groups = [(f"T{job.get('tag_id')}   {job.get('job')}", job["times"], PHASES) for job in jobs]
        for interval in self.stats[0].get("timed_holds", ()):
            point = interval["waypoint"]
            title = f"航点 {point + 1}" if point >= 0 else "未知航点"
            groups.append((title, interval, {"start": "进入定时校准", "end": "退出定时校准"}))
        self.phases.setRowCount(max(1, sum(len(stages) for _, _, stages in groups)))
        if not groups:
            self.phases.setItem(0, 0, QTableWidgetItem("无校准记录"))
        i = 0
        for title, times, stages in groups:
            start = times.get("start")
            for key, stage in stages.items():
                stamp = times.get(key)
                if stamp is not None:
                    self.phase_index.append((stamp, i))
                elapsed = (stamp-start)*1000 if start is not None and stamp is not None else None
                values = [title, stage, UNKNOWN if stamp is None else f"{stamp:.5f}", _cell(elapsed)]
                for j, value in enumerate(values):
                    item = QTableWidgetItem(value)
                    item.setToolTip(value)
                    item.setData(Qt.ItemDataRole.UserRole, stamp)
                    self.phases.setItem(i, j, item)
                i += 1
        # Status telemetry may be reported after a higher-frequency reference
        # has already switched legs. Never infer an ordering from table order.
        self.phase_index.sort()

    def _select_phase(self):
        current = self.phases.currentItem()
        if current and current.data(Qt.ItemDataRole.UserRole) == self.t:
            return
        pos = bisect_right(self.phase_index, self.t, key=itemgetter(0)) - 1
        index = self.phase_index[pos][1] if pos >= 0 else -1
        if index != self.phases.currentRow():
            self.phases.setCurrentCell(index, 0)

    def phase_jump(self, index, _column):
        item = self.phases.item(index, 0)
        stamp = item.data(Qt.ItemDataRole.UserRole) if item else None
        if stamp is not None:
            self.seek.emit(stamp)

    def display(self, t, other_t):
        self.t, self.other_t = t, other_t
        self.show_current()

    def show_current(self):
        if self.record is None:
            return
        if self.currentWidget() == self.status:
            _fill(self.status, _status(self.record, self.t), _status(self.other, self.other_t))
        elif self.currentWidget() in (self.metrics, self.phases) and self.stats is None:
            from ..metrics import evaluate

            if self.record.manifest.get("status") == "running":
                _fill(self.metrics, {"实验进行中": "结束后统一复算"}, {})
                self.phases.setRowCount(1)
                self.phases.setItem(0, 0, QTableWidgetItem("实验结束后统一复算"))
                return
            try:
                self.stats = [evaluate(r) for r in (self.record, self.other) if r is not None]
                _fill(self.metrics, _flatten(self.stats[0]), _flatten(self.stats[1]) if self.other else {})
                self._phases()
            except (ImportError, ValueError, OSError, KeyError, TypeError) as exc:
                self.warning.emit(f"指标暂不可用  {exc}")
        elif self.currentIndex() == 0:
            events = self.record.streams.get("events", ())
            visible_index = bisect_right(self.visible_times, self.t) - 1
            if visible_index < 0:
                self.events.setCurrentCell(-1, -1)
                self.source.setEnabled(False)
                self.details.setText("尚无事件")
                return
            index = self.visible_indices[visible_index]
            selected = self.events.currentRow()
            if selected >= 0 and not self.events.isRowHidden(selected) and events[selected]["t"] == self.t:
                index = selected
            if index != self.events.currentRow() and not self.events.isRowHidden(index):
                self.events.setCurrentCell(index, 0)
            event = events[index]
            self.source.setEnabled(event.get("source_t") is not None and index == self.events.currentRow())
            ids = ("frame", "source_t", "tag_id", "job", "session", "revision", "window_revision", "window")
            text = "   ·   ".join(f"{k} {_cell(event[k])}" for k in ids if k in event)
            self.details.setText(text or str(event.get("detail", "")))
            self.details.setToolTip(self.details.text())
        if self.currentWidget() == self.phases:
            self._select_phase()
