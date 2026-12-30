"""ground_station 会话标识和模块状态按钮。只读现有快照，颜色与命令门控相互独立。"""

from __future__ import annotations

import math
import time

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QHBoxLayout, QLabel, QPushButton, QWidget

from ..models import AvoidanceBackendSnapshot, VehicleSnapshot, VideoServiceSnapshot
from ..upstream.models import UpstreamConnectionSnapshot
from .widgets import set_tooltip_if_changed

# 灰色保留给未启用或未取得可靠状态的模块。
_COLORS = {"unknown": "#748596", "good": "#09885F", "warn": "#C56905", "bad": "#D93643"}
_PULSE_SECONDS = 2.4  # 每周期两次短脉冲，文字常亮。


class StationIdentity(QWidget):
    """左上角环境色块。实机斜纹静止，旋翼只表示会话类型，不反映电机状态。"""

    def __init__(self, label: QLabel):
        super().__init__()
        self.mode = "none"
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.setFixedHeight(32)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(40, 0, 6, 0)
        layout.setSpacing(10)
        self.title = QLabel("地面站")
        self.title.setObjectName("stationTitle")
        self.title.setStyleSheet("color:white; background:transparent;")
        layout.addWidget(self.title)
        self.label = label
        label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        label.setFixedHeight(23)
        label.setMinimumWidth(84)
        layout.addWidget(label)

    def set_mode(self, mode: str) -> None:
        self.mode = mode
        self.label.setProperty("environment", mode)
        color = {"none": "#586B7C", "hardware": "#C75105", "simulation": "#0879C6"}[mode]
        self.label.setStyleSheet(
            f"QLabel#environmentChip {{min-height:0; background:white; color:{color};"
            "font-size:15px; font-weight:700; padding:0 6px; border:none; border-radius:3px;}"
        )
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        clip = QPainterPath()
        clip.addRoundedRect(QRectF(self.rect()), 4, 4)
        p.setClipPath(clip)
        hardware = self.mode == "hardware"
        base = {"none": "#586B7C", "simulation": "#0879C6", "hardware": "#EC700B"}[self.mode]
        p.fillRect(self.rect(), QColor(base))
        if hardware:
            p.setPen(QPen(QColor("#BB4603"), 7.8))
            for x in range(-32, self.width(), 18):
                p.drawLine(QPointF(x - 3, 36), QPointF(x + 27, -4))

        p.translate(20, 16)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#113A50"))
        p.drawRoundedRect(QRectF(-12, -12, 24, 24), 5, 5)
        p.setPen(QPen(Qt.GlobalColor.white, 1.35))
        p.drawLine(-6, -6, 6, 6)
        p.drawLine(-6, 6, 6, -6)
        light = QColor("#FFE38B" if hardware else "#89F3FF")
        p.setBrush(light)
        p.drawEllipse(QPointF(), 2.2, 2.2)
        angle = time.monotonic() % 1 * 360 if self.mode != "none" else 0
        for x, y in ((-6, -6), (6, 6), (-6, 6), (6, -6)):
            p.save()
            p.translate(x, y)
            p.setPen(QPen(QColor(255, 255, 255, 110), .7))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(QPointF(), 4.25, 4.25)
            p.rotate(angle if x * y > 0 else -angle)
            p.setPen(QPen(light, 1.7, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            p.drawLine(QPointF(-3.1, 0), QPointF(3.1, 0))
            p.restore()


class ModuleButton(QPushButton):
    """固定尺寸的状态入口，切换状态只改变绘制和提示，不改变焦点或可用性。"""

    def __init__(self, text: str):
        super().__init__(text)
        self.tone = "unknown"
        self._hint = ""
        self._detail = ""

    def set_hint(self, hint: str) -> None:
        self._hint = hint
        self.set_status(self.tone, self._detail)

    def set_status(self, tone: str, detail: str) -> None:
        if self.tone != tone:
            self.tone = tone
            self.update()
        if self._detail != detail:
            self._detail = detail
            self.setAccessibleDescription(detail)
        set_tooltip_if_changed(self, "\n".join(filter(None, (detail, self._hint))))

    def sizeHint(self):
        size = super().sizeHint()
        # 预留感叹号位置，避免状态切换时菜单跳动。
        size.setWidth(max(size.width(), self.fontMetrics().horizontalAdvance(self.text()) + 30))
        return size

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        phase = time.monotonic() % _PULSE_SECONDS / _PULSE_SECONDS
        color = QColor(_COLORS[self.tone])
        if self.tone == "warn":
            color = color.lighter(round(105 - 5 * math.cos(2 * math.pi * phase)))
        elif self.tone == "bad":
            pulse = max(0, 1 - min(abs(phase - .105), abs(phase - .36)) / .105)
            color = color.lighter(round(100 + 13 * pulse))
        if not self.isEnabled():
            color = QColor("#8896A4")
        elif self.isDown():
            color = color.darker(118)
        elif self.underMouse():
            color = color.lighter(108)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(color)
        p.drawRoundedRect(QRectF(self.rect()), 4, 4)
        text = self.rect()
        if self.isEnabled() and self.tone == "bad":
            self._paint_alert(p, phase)
            text.adjust(16, 0, 0, 0)
        p.setPen(Qt.GlobalColor.white)
        p.drawText(text, Qt.AlignmentFlag.AlignCenter, self.text())
        if self.isChecked():
            p.fillRect(7, self.height() - 4, self.width() - 14, 2, Qt.GlobalColor.white)
        if self.hasFocus():
            p.setPen(QPen(Qt.GlobalColor.white, 1, Qt.PenStyle.DotLine))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawRoundedRect(self.rect().adjusted(2, 2, -3, -3), 3, 3)

    def _paint_alert(self, p: QPainter, phase: float) -> None:
        """两圈扩散只占用感叹号周围空间。"""
        p.save()
        p.translate(13, self.height() / 2)
        for start in (0, .255):
            f = (phase - start) / .39
            if 0 <= f < 1:
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.setPen(QPen(QColor(255, 255, 255, round(230 * (1 - f))), 2.8 - 2.2 * f))
                radius = 7 + 6 * f
                p.drawEllipse(QPointF(), radius, radius)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(Qt.GlobalColor.white)
        p.drawEllipse(QPointF(), 6.5, 6.5)
        p.setBrush(QColor("#CC2536"))
        p.drawRoundedRect(QRectF(-1, -4, 2, 5.1), .9, .9)
        p.drawEllipse(QPointF(0, 3), 1.1, 1.1)
        p.restore()


def video_status(video: VideoServiceSnapshot | None) -> tuple[str, str]:
    """服务运行不代表地面解码已收到图像。"""
    if video is None or video.state == "unavailable":
        return "unknown", "尚未收到机载视频状态"
    if video.state == "stale":
        return "bad", "机载视频状态超时"
    if not video.service_available or video.state == "error":
        return "bad", video.last_error or "机载视频服务不可用"
    if not video.running or video.last_error:
        return "warn", video.last_error or f"视频未运行（{video.state}）"
    return "good", "机载视频服务运行中"


def calibration_status(snapshot: VehicleSnapshot) -> tuple[str, str]:
    """空闲服务可用，上一轮任务失败不等于当前服务离线。"""
    if snapshot.calibration_service_error:
        return "bad", snapshot.calibration_service_error
    if snapshot.calibration_service_warning:
        return "warn", snapshot.calibration_service_warning
    config = snapshot.calibration_config
    if config is None:
        return "unknown", "尚未收到校准服务状态"
    if not config.tag_ids:
        return "warn", "校准服务在线，未配置 Tag"
    return "good", f"校准服务在线，已配置 {len(config.tag_ids)} 个 Tag"


def avoidance_status(snapshot: VehicleSnapshot, backend: AvoidanceBackendSnapshot) -> tuple[str, str]:
    """机载心跳决定避障能力，可选 FPGA 管理器缺失不影响默认 CPU。"""
    if not snapshot.onboard_available or snapshot.endpoint_conflict:
        return "unknown", "无法确认机载避障状态"
    if snapshot.avoidance_state == 4:
        return "bad", "避障保护降落：" + snapshot.avoidance_detail
    if not snapshot.avoidance_ready:
        return "warn", "避障未就绪：" + (snapshot.avoidance_detail or "等待机载能力确认")
    if backend.backend == "fpga" and (not backend.ready or backend.source.lower() != "fpga"):
        return "warn", "避障就绪，FPGA 后端待核对：" + (backend.error or backend.source)
    return "good", "机载避障已就绪 · " + backend.backend.upper()


def connection_status(state: UpstreamConnectionSnapshot) -> str:
    """首次连接或重试用橙色，持续失败后再发出故障提示。"""
    if state.connected:
        return "good"
    if state.state in ("故障", "依赖缺失"):
        return "bad"
    if not state.desired_connected:
        return "unknown"
    return "bad" if state.connection_failures >= 2 else "warn"
