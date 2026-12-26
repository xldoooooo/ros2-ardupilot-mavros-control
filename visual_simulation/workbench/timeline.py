"""One monotonic playback cursor for the map, camera, plots, events and RViz2."""

from __future__ import annotations

import math
import time
from bisect import bisect_left, bisect_right
from operator import itemgetter

import numpy as np
from PySide6.QtCore import QPointF, QRectF, QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QSlider, QVBoxLayout, QWidget

from .ui import ACCENT, AXES, INK, MUTED, STREAMS, button, combo, decimal, label, row


class Scrubber(QSlider):
    """Exact point clicks and drags. The integer range is independent of record duration."""

    STEPS = 1_000_000

    def __init__(self):
        super().__init__(Qt.Orientation.Horizontal)
        self.setRange(0, self.STEPS)
        self.events = []
        self.setMinimumHeight(22)

    def mousePressEvent(self, event):
        self.setValue(round(self.STEPS * (event.position().x() - 7) / max(self.width()-14, 1)))
        event.accept()

    def mouseMoveEvent(self, event):
        if event.buttons() & Qt.MouseButton.LeftButton:
            self.mousePressEvent(event)

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setPen(QPen(QColor("#d1892b"), 1.4))
        for fraction in self.events:
            x = round(7 + fraction * (self.width()-14))
            painter.drawLine(x, 0, x, 5)
        painter.end()


class Transport(QWidget):
    """Pausing or seeking here never sends a command to the simulator."""

    changed = Signal(float)
    realtime = Signal(bool)
    playback = Signal()

    def __init__(self):
        super().__init__()
        self.t = self.duration = 0.
        self.frames = []
        self.events = []
        self.is_live = False
        self.timer = QTimer(self)
        self.timer.setInterval(33)
        self.timer.timeout.connect(self.advance)
        self.speed = combo(["0.1×", "0.25×", "0.5×", "1×", "2×", "4×", "8×"])
        self.speed.setCurrentIndex(3)
        self.speed.currentIndexChanged.connect(self.anchor)
        self.speed.currentIndexChanged.connect(self.playback)
        self.freeze = button("跟随实时", self.switch_live, checkable=True,
                             tip="取消跟随后只冻结显示，后台实验继续运行")
        self.prev_event = button("上个事件", lambda: self.step(-1, event=True))
        self.next_event = button("下个事件", lambda: self.step(1, event=True))
        self.prev = button("上一帧", lambda: self.step(-1), tip="← 上一帧")
        self.next = button("下一帧", lambda: self.step(1), tip="→ 下一帧")
        self.play = button("播放", self.toggle, tip="空格键播放或暂停", name="primary")
        self.value = decimal(0, 0, 999999, .1, 4)
        self.value.setSuffix(" s")
        self.value.setMinimumWidth(122)
        self.value.valueChanged.connect(self.seek)
        self.end = label()
        self.scrub = Scrubber()
        self.scrub.valueChanged.connect(lambda v: self.seek(v*self.duration/self.scrub.STEPS))
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)
        layout.addWidget(self.scrub)
        self.controls = row(self.freeze, self.prev_event, self.prev, self.play, self.next,
                            self.next_event, self.speed, None, self.value, self.end)
        layout.addLayout(self.controls)
        self.live(False)

    def set_range(self, frames, events, duration):
        self.duration = max(0., float(duration))
        self.frames, self.events = frames, events
        self.scrub.events = [t/self.duration for t in events] if self.duration else []
        self.scrub.update()
        self.end.setText(f"/  {self.duration:.3f} s")
        self.prev_event.setEnabled(len(events) > 0)
        self.next_event.setEnabled(len(events) > 0)
        self.prev.setEnabled(len(frames) > 0)
        self.next.setEnabled(len(frames) > 0)
        self.play.setEnabled(self.duration > 0)

    def live(self, active):
        self.pause()
        self.is_live = active
        self.freeze.setVisible(active)
        self.freeze.setChecked(active)
        self.switch_live()

    def switch_live(self):
        following = self.freeze.isChecked()
        if following:
            self.pause()
            self.move(self.duration)
        self.freeze.setText("冻结显示" if following else "回到实时")
        self.realtime.emit(following)

    def detach(self):
        if self.freeze.isChecked():
            self.freeze.setChecked(False)
            self.switch_live()

    def anchor(self):
        self.started = time.monotonic()
        self.from_time = self.t

    def move(self, t):
        self.t = min(self.duration, max(0., float(t)))
        with QSignalBlocker(self.scrub), QSignalBlocker(self.value):
            self.scrub.setValue(round(self.scrub.STEPS * self.t/self.duration) if self.duration else 0)
            self.value.setValue(self.t)
        self.changed.emit(self.t)

    def pause(self):
        active = self.timer.isActive()
        self.timer.stop()
        self.play.setText("播放")
        if active:
            self.playback.emit()

    def seek(self, t):
        self.detach()
        self.pause()
        self.move(t)

    def toggle(self):
        if self.timer.isActive():
            self.pause()
            return
        if self.freeze.isChecked():
            self.detach()
            return
        if not self.duration:
            return
        if self.t >= self.duration:
            self.move(0.)
        self.anchor()
        self.timer.start()
        self.play.setText("暂停")
        self.playback.emit()

    def advance(self):
        speed = float(self.speed.currentText()[:-1])
        target = self.from_time + (time.monotonic()-self.started)*speed
        if target >= self.duration:
            self.pause()
        self.move(target)

    def step(self, direction, *, event=False):
        times = self.events if event else self.frames
        if not len(times):
            return
        if direction < 0:
            index = max(0, bisect_left(times, self.t)-1)
        else:
            index = min(len(times)-1, bisect_right(times, self.t))
        self.seek(times[index])


# Each group defines one or more synchronous strips, each with its own physical unit.
# The values come from metrics.series. The UI only changes the displayed units.
ERROR_KEYS = tuple(STREAMS)[1:]
GROUPS = {
    "水平误差": [("距离 m", [f"{key}_xy" for key in ERROR_KEYS])],
    "原点与修正": [("距离 m", ["raw_xy", "local_xy", "extnav_xy"])],
    "航向误差": [("偏差 °", [f"{key}_yaw" for key in ERROR_KEYS])],
    "坐标与运动": [("修正 m", ["correction_x", "correction_y"]),
                ("真值 m", ["physical_x", "physical_y"]),
                ("参考 m", ["reference_x", "reference_y"])],
    "Y 轴变化": [("修正 m", ["correction_y"]), ("真值 m", ["physical_y"]), ("参考 m", ["reference_y"])],
    "X 轴变化": [("修正 m", ["correction_x"]), ("真值 m", ["physical_x"]), ("参考 m", ["reference_x"])],
    "修正变换": [("平移 m", ["correction_x", "correction_y"]), ("航向 °", ["correction_yaw"])],
    "真实位置": [("坐标 m", ["physical_x", "physical_y"])],
    "控制参考": [("坐标 m", ["reference_x", "reference_y"])],
    "高度": [("高度 m", ["physical_z", "reference_z"])],
    "飞行速度": [("速度 m/s", ["speed"])],
    "控制量": [("姿态 °", ["roll", "pitch", "yaw"]), ("推力", ["thrust"])],
    "相机时序": [("耗时 ms", ["render_s", "latency_s"])],
    "巡线与 Tag": [("Tag m", ["correction_x", "correction_y"]), ("航向 °", ["correction_yaw"]),
                  ("巡线 m", ["residual_m", "shift_m"])],
    "巡线误差": [("横向 m", ["toward_path_m", "error_m"]), ("方向 °", ["heading_rad"]),
                ("可信度", ["position_quality", "direction_quality"])],
    "实飞轨迹": [("位置 m", ["flight_x", "flight_y"]), ("高度 m", ["flight_z"]),
               ("水平 m/s", ["flight_speed"])],
    "实飞姿态": [("倾角 °", ["flight_roll", "flight_pitch"]), ("航向 °", ["flight_yaw"])],
}
TRACE = {
    "speed": ("真值", STREAMS["truth"][1]), "thrust": ("归一化推力", ACCENT),
    "physical_z": STREAMS["truth"], "reference_z": STREAMS["reference"],
    "local_xy": ("raw + b", "#62758b"),
    "roll": ("滚转", AXES[0]), "pitch": ("俯仰", AXES[1]), "yaw": ("航向", AXES[2]),
    "render_s": ("渲染", ACCENT), "latency_s": ("延迟", "#ba7600"),
    "correction_yaw": ("修正", ACCENT),
    "residual_m": ("剩余偏差", "#ae6700"), "shift_m": ("控制采用", "#007477"),
    "toward_path_m": ("真值", STREAMS["truth"][1]), "error_m": ("到线", "#8743b1"),
    "heading_rad": ("航段夹角", "#8743b1"), "position_quality": ("位置", "#007477"),
    "direction_quality": ("方向", "#ae6700"),
    "flight_speed": ("EKF 水平速度", STREAMS["ekf"][1]),
    **{f"flight_{k}": (k.upper(), AXES[i]) for i, k in enumerate("xyz")},
    **{f"flight_{k}": (title, AXES[i]) for i, (k, title) in
       enumerate(zip(("roll", "pitch", "yaw"), ("横滚", "俯仰", "航向")))},
    **{f"{k}_{suffix}": STREAMS[k] for k in ERROR_KEYS for suffix in ("xy", "yaw")},
    **{f"{k}_{axis}": (axis.upper(), AXES[i])
       for k in ("physical", "correction", "reference") for i, axis in enumerate(("x", "y"))},
}


def _values(rows, t):
    """Causal resampling for display. Break paths across gaps and explicit missing values."""
    if not len(rows):
        return np.full(len(t), np.nan), 0.
    times, values = np.asarray(rows, dtype=float).T
    steps = np.diff(times)
    age = max(.25, 1.8 * np.median(steps)) if len(steps) else .25
    indices = np.searchsorted(times, t, side="right") - 1
    valid = (indices >= 0) & np.isfinite(t) & (t - times[indices] <= age)
    sampled = np.where(valid, values[indices], np.nan)
    # A brief explicit outage must still break the line when the horizontal
    # resolution is coarser than the sample rate.
    if np.isfinite(t).all() and np.all(np.diff(t) >= 0):
        gaps = times[~np.isfinite(values) & (times >= t[0]) & (times <= t[-1])]
        sampled[np.searchsorted(t, gaps)] = np.nan
    return sampled, age


class TraceChart(QWidget):
    """Plot the same series as the export. A solid A and dashed B share one linked time cursor."""

    seek = Signal(float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(280, 125)
        self.group = combo(GROUPS)
        self.group.currentIndexChanged.connect(self.invalidate)
        self.toolbar = row(label("曲线", "section"), self.group, None,
                           label("滚轮缩放  ·  双击复位"))
        self.records = []
        self.duration, self.t = 0., 0.
        self.zoom = None
        self.cache = None
        self.progress = False
        self.events = []

    def invalidate(self):
        self.cache = None
        self.update()

    def set_records(self, record, other, progress=False, *, recompute=True, prepared=None):
        from ..line.overlay import curves
        from ..metrics import series

        if not self.records or record is not self.records[0][0]:
            self.zoom = None
        if recompute:
            self.records = [(r, prepared if r is record and prepared is not None else series(r))
                            for r in (record, other) if r is not None]
            if any(r.streams.get("line") for r, _ in self.records):
                for r, traces in self.records:
                    traces.update(curves(r))
        self.progress = progress
        self.invalidate()

    def display(self, t):
        self.t = t
        self.update()

    def resizeEvent(self, event):
        self.invalidate()
        super().resizeEvent(event)

    def domain(self):
        return self.zoom or (0., max(.01, self.duration))

    def rect_data(self):
        return QRectF(70, 0, self.width()-98, self.height()-22)

    def _time(self, pos):
        lo, hi = self.domain()
        r = self.rect_data()
        ratio = np.clip((pos.x() - r.x()) / r.width(), 0, 1)
        return float(lo + ratio * (hi-lo))

    def wheelEvent(self, event):
        t = self._time(event.position())
        a, b = self.domain()
        factor = 1.5 ** (-event.angleDelta().y()/120)
        lo = max(0., t + (a-t)*factor)
        hi = min(self.duration, t + (b-t)*factor)
        if hi-lo > .02:
            self.zoom = (lo, hi)
            self.invalidate()

    def mousePressEvent(self, event):
        self.seek.emit(self._time(event.position()))

    def mouseMoveEvent(self, event):
        if event.buttons() & Qt.MouseButton.LeftButton:
            self.mousePressEvent(event)

    def mouseDoubleClickEvent(self, event):
        self.zoom = None
        self.invalidate()

    def _prepare(self):
        from ..metrics import aligned_time

        lo, hi = self.domain()
        x = self.rect_data()
        t = np.linspace(lo, hi, max(2, int(x.width())))
        axes = [t]
        if len(self.records) == 2:
            if self.progress:
                a, b = self.records[0][0], self.records[1][0]
                axes.append(np.array([aligned_time(a, b, float(v), True) for v in t], dtype=float))
            else:
                axes.append(t)
        panels = []
        group = GROUPS[self.group.currentText()]
        for i, (unit, keys) in enumerate(group):
            height = x.height()/len(group)
            area = QRectF(x.left(), i*height+18, x.width(), max(10, height-21))
            factor = 180/math.pi if "°" in unit else 1000 if "ms" in unit else 1
            lines, limits = [], []
            for n, (_, curves) in enumerate(self.records):
                for key in keys:
                    rows = curves.get(key, ())
                    y, age = _values(rows, axes[n])
                    y *= factor
                    valid = np.isfinite(y)
                    if valid.any():
                        limits.extend((y[valid].min(), y[valid].max()))
                    lines.append((n, key, y, rows, age))
            bottom = min(limits or [0.])
            top = max(limits or [1.])
            pad = max((top-bottom)*.07, .0001)
            top, bottom = top + pad, bottom - pad
            paths = []
            for n, key, y, rows, age in lines:
                path = QPainterPath()
                continuous = False
                y_screen = area.bottom() - area.height() * (y-bottom)/(top-bottom)
                for j, value in enumerate(y_screen):
                    if not math.isfinite(value):
                        continuous = False
                        continue
                    x_screen = area.x() + j*area.width()/(len(y_screen)-1)
                    if not continuous:
                        path.moveTo(x_screen, value)
                        continuous = True
                    else:
                        path.lineTo(x_screen, value)
                paths.append((n, key, path, rows, age, factor))
            panels.append((area, unit, bottom, top, paths, bool(limits)))
        return panels

    def paintEvent(self, _event):
        if not self.records:
            return
        if self.cache is None:
            self.cache = self._prepare()
        p = QPainter(self)
        font = p.font()
        font.setPixelSize(12)
        p.setFont(font)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        lo, hi = self.domain()
        r = self.rect_data()
        progress = (self.t-lo)/(hi-lo)
        for i in range(6):
            x = r.x() + r.width()*i/5
            p.setPen(QColor(MUTED))
            stamp = f"{lo + (hi-lo)*i/5:.2f}"
            width = p.fontMetrics().horizontalAdvance(stamp)
            p.drawText(QPointF(min(self.width()-width, x-width/2), self.height()-3), stamp)
        p.drawText(QPointF(5, self.height()-3), "时间 s")
        for area, unit, bottom, top, paths, any_values in self.cache:
            p.setPen(QColor(INK))
            p.drawText(QPointF(1, area.top()-4), unit)
            p.fillRect(area, QColor("#f5f8fb"))
            for i in range(3 if area.height() > 45 else 2):
                ratio = i / (2 if area.height() > 45 else 1)
                y = area.bottom() - area.height()*ratio
                p.setPen(QColor("#dce4ed"))
                p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y))
                if any_values and area.height() >= 20:
                    p.setPen(QColor(MUTED))
                    text_y = max(area.top()+9, min(area.bottom()+2, y+4))
                    p.drawText(QPointF(1, text_y), f"{bottom+ratio*(top-bottom):.4g}")
            for t in self.events:
                if lo <= t <= hi:
                    x = r.left() + r.width()*(t-lo)/(hi-lo)
                    p.setPen(QPen(QColor("#77c88728"), 1, Qt.PenStyle.DotLine))
                    p.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()))
            offset = r.left()+2
            for n, key, path, rows, age, factor in paths:
                name, color = TRACE[key]
                style = Qt.PenStyle.DashLine if n else Qt.PenStyle.SolidLine
                p.setPen(QPen(QColor(color), 1.7, style))
                p.drawPath(path)
                if n:
                    continue
                index = bisect_right(rows, self.t, key=itemgetter(0))-1
                value = rows[index][1] if index >= 0 and self.t-rows[index][0] <= age else None
                text = name + ("  —" if value is None else f"  {value*factor:.3f}")
                p.drawText(QPointF(offset, area.top()-4), text)
                offset += p.fontMetrics().horizontalAdvance(text) + 14
            if not any_values:
                p.setPen(QColor(MUTED))
                p.drawText(area, Qt.AlignmentFlag.AlignCenter, "本区间缺测")
        if 0 <= progress <= 1:
            x = r.left() + r.width()*progress
            p.setPen(QPen(QColor("#b51a2d43"), 1.25))
            p.drawLine(QPointF(x, 0), QPointF(x, r.bottom()))
        p.end()
