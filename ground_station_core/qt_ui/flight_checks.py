"""ground_station 顶栏飞行自检。收起时只更新摘要，展开后按异常、等待、通过展示同一帧结果。"""

from PySide6.QtCore import QEvent, QPoint, Qt
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from ..models import VehicleSnapshot
from .module_status import ModuleButton
from .state import UiAvailability
from .widgets import ElidedLabel, repolish, set_text_if_changed, set_tooltip_if_changed


def _tone(label: QLabel, tone: str) -> None:
    if label.property("tone") != tone:
        label.setProperty("tone", tone)
        repolish(label)


class FlightCheckPanel(QFrame):
    """维护按钮复用主窗口的确认和互锁，展示层不越过控制入口。"""

    def __init__(self, parent, restart: QPushButton, reboot: QPushButton):
        # Popup 在 X11 会独占键鼠，导致桌面截图快捷键收不到按键。
        super().__init__(parent, Qt.WindowType.Tool | Qt.WindowType.FramelessWindowHint)
        self.setObjectName("card")
        self.setFixedWidth(504)
        QShortcut(QKeySequence.StandardKey.Cancel, self, self.hide)
        self.button = ModuleButton("飞行自检")
        self.button.setAccessibleName("飞行自检")
        # 常规字号下为两位数异常和扩散圈留出间隔，窄窗随顶栏缩小。
        self.button.setFixedWidth(162)
        self.button.set_hint("查看起飞条件和重启操作")
        self.button.clicked.connect(self._toggle)
        self._rows = []
        self._visible_count = 0
        self._checks = ()
        self._maintenance = (restart, reboot)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(8)
        header = QHBoxLayout()
        title = QLabel("飞行自检")
        title.setObjectName("cardTitle")
        header.addWidget(title)
        self.summary = ElidedLabel()
        self.summary.setObjectName("readiness")
        self.summary.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        header.addWidget(self.summary, 1)
        layout.addLayout(header)
        self.details = ElidedLabel()
        self.details.setObjectName("mutedLabel")
        layout.addWidget(self.details)
        self.grid = QGridLayout()
        self.grid.setHorizontalSpacing(12)
        self.grid.setVerticalSpacing(3)
        self.grid.setColumnStretch(1, 1)
        layout.addLayout(self.grid)

        footer = QHBoxLayout()
        self.recheck = QPushButton("重新检查")
        self.recheck.setToolTip("刷新当前状态，条件允许时重试消息频率和原点确认")
        footer.addWidget(self.recheck)
        footer.addStretch()
        for button in self._maintenance:
            button.clicked.connect(self.hide)
            footer.addWidget(button)
        layout.addLayout(footer)

    def _toggle(self) -> None:
        """从按钮下方展开，点击外部或按 Esc 收起。"""
        if self.isVisible():
            self.hide()
            return
        self._render()
        self.show()
        self.activateWindow()

    def showEvent(self, event):
        super().showEvent(event)
        QApplication.instance().installEventFilter(self)

    def hideEvent(self, event):
        QApplication.instance().removeEventFilter(self)
        super().hideEvent(event)

    def eventFilter(self, watched, event):
        """仅处理应用内的外部点击；截图工具接管焦点时保留面板。"""
        kind = event.type()
        if kind in (QEvent.Type.Move, QEvent.Type.Resize) and watched is self.parentWidget():
            self._position()
        if (kind == QEvent.Type.MouseButtonPress and isinstance(watched, QWidget)
                and watched is not self.button and watched.window() is not self):
            self.hide()
            # 主窗点击只收起面板，其他窗口的确认或取消仍立即响应。
            return watched.window() is self.parentWidget()
        return super().eventFilter(watched, event)

    def refresh(self, snapshot: VehicleSnapshot, gates: UiAvailability, *, connection_note: str) -> None:
        """只展示实际起飞许可，工作流互锁、飞行中和断连都有单独提示。"""
        checks = gates.checks
        blocked = [c for c in checks if c.reason]
        failures = [c for c in blocked if not c.waiting]
        if not checks:
            text, tone = "未连接", "unknown"
            reason = connection_note or gates.flight_reason
        elif snapshot.armed and snapshot.connected and not snapshot.endpoint_conflict:
            text, tone = "已解锁", "unknown"
            reason = "起飞自检仅在未解锁时进行"
        elif gates.takeoff:
            text, tone = "通过", "good"
            reason = "当前起飞条件已满足"
        elif failures:
            text, tone = f"{len(failures)} 项异常", "bad"
            reason = failures[0].reason
        else:
            text, tone = "等待中", "warn"
            reason = blocked[0].reason if blocked else gates.flight_reason
            if connection_note and blocked and blocked[0].name in {"GPS 原点", "消息频率"}:
                reason = connection_note
        set_text_if_changed(self.button, f"飞行自检 · {text}")
        self.button.set_status(tone, reason)
        self._checks = checks
        permitted = any(button.isEnabled() for button in self._maintenance)
        summary = "可起飞" if gates.takeoff else "禁止起飞"
        summary += "   ·   " + ("可维护" if permitted else "维护不可用")
        set_text_if_changed(self.summary, summary)
        _tone(self.summary, "neutral" if tone == "unknown" else tone)
        set_text_if_changed(self.details, reason)
        set_tooltip_if_changed(self.details, reason)
        if self.isVisible():
            self._render()

    def _render(self) -> None:
        """固定行控件，只有条目数发生变化时才重排行高。"""
        checks = sorted(self._checks, key=lambda c: (not c.reason, c.waiting))
        resize = not self.isVisible() or self._visible_count != len(checks)
        while len(self._rows) < len(checks):
            row = QLabel(), ElidedLabel(), QLabel()
            row[2].setObjectName("readiness")
            for col, cell in enumerate(row):
                cell.setTextFormat(Qt.TextFormat.PlainText)
                self.grid.addWidget(cell, len(self._rows), col)
            self._rows.append(row)
        for index, row in enumerate(self._rows):
            if resize:
                for cell in row:
                    cell.setVisible(index < len(checks))
            if index >= len(checks):
                continue
            item = checks[index]
            if item.reason:
                status, tone = ("等待", "warn") if item.waiting else ("异常", "bad")
            else:
                status, tone = ("未知", "neutral") if item.waiting else ("通过", "good")
            for cell, text in zip(row, (item.name, item.value, status)):
                set_text_if_changed(cell, text)
                set_tooltip_if_changed(cell, item.reason or item.value)
            _tone(row[2], tone)
        if not resize:
            return
        self._visible_count = len(checks)
        self.adjustSize()
        self._position()

    def _position(self) -> None:
        anchor = self.button.mapToGlobal(QPoint(0, self.button.height() + 4))
        area = self.button.screen().availableGeometry()
        self.move(min(anchor.x(), area.right() - self.width()), min(anchor.y(), area.bottom() - self.height()))
