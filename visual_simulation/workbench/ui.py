"""Shared visual language for the desktop workbench. No ROS or ground station imports."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtGui import QImage
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
)

# A stream keeps its colour on the map, in the chart and in the legend.
STREAMS = {
    "truth": ("真值", "#088467"),
    "raw": ("Odin raw", "#c9760a"),
    "extnav": ("extnav", "#167bc8"),
    "ekf": ("EKF", "#9246c2"),
    "reference": ("参考", "#db4361"),
}
AXES = ("#ce4149", "#198556", "#2069ce")
INK = "#1a2d43"
MUTED = "#62758b"
ACCENT = "#1765a5"

STYLE = """
QWidget {
    font-family: "Noto Sans CJK SC", "Noto Sans", "DejaVu Sans", sans-serif;
    font-size: 10pt; color: #1a2d43;
}
QWidget#workbench { background: #eaf0f5; }
QFrame#bar { background: #152c45; }
QFrame#bar QLabel { color: #c5d7e6; }
QFrame#bar QLabel#title { color: #ffffff; font-size: 14pt; font-weight: 700; }
QFrame#bar QLabel#badge { color: #b4f1e2; background: #195357; padding: 5px 10px; border-radius: 5px; }
QFrame#bar QLabel#frozen { color: #ffeacc; background: #8a581e; padding: 5px 10px; border-radius: 5px; }
QFrame#bar QPushButton { color: #e7f0fb; background: #25425e; border-color: #415b74; }
QFrame#bar QPushButton:hover { background: #375a7c; }
QFrame#bar QPushButton:disabled { color: #8297ab; background: #20374f; border-color: #324c65; }
QFrame#bar QPushButton#start:enabled { color: white; background: #077b6c; border-color: #2c9d8f; font-weight: bold; }
QFrame#bar QPushButton#start:hover { background: #006e5d; }
QFrame#bar QPushButton#stop:enabled { color: white; background: #ae3836; border-color: #e47774; }
QFrame#panel { background: white; border-radius: 7px; border: 1px solid #ccd7e2; }
QLabel#section { font-weight: 700; font-size: 11pt; }
QLabel#hint { color: #60758c; font-size: 9pt; }
QLabel#warning { color: #a04023; font-weight: bold; }
QPushButton, QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {
    padding: 3px 7px; min-height: 20px; background: #f9fbfd;
    border: 1px solid #cbd6e1; border-radius: 5px;
}
QDoubleSpinBox, QSpinBox { padding-right: 0; }
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button, QSpinBox::up-button, QSpinBox::down-button {
    width: 18px; background: transparent; border-left: 1px solid #d5e0ec;
}
QDoubleSpinBox::up-arrow, QSpinBox::up-arrow { image: url("_ASSET_DIR_/up.svg"); width: 10px; height: 7px; }
QDoubleSpinBox::down-arrow, QSpinBox::down-arrow, QComboBox::down-arrow {
    image: url("_ASSET_DIR_/down.svg"); width: 10px; height: 7px;
}
QComboBox::drop-down { width: 19px; border: none; }
QPushButton:hover, QComboBox:hover { background: #e7f1fa; border-color: #8db1ce; }
QPushButton:checked, QPushButton#primary { color: white; background: #1765a5; border-color: #1765a5; }
QPushButton:pressed { background: #ccdff0; }
QPushButton:disabled, QComboBox:disabled, QDoubleSpinBox:disabled { color: #92a0af; background: #f0f3f7; }
QPushButton::menu-indicator { subcontrol-position: center right; right: 3px; }
QPushButton[hasMenu="true"] { padding-right: 16px; }
QMenu { background: white; border: 1px solid #cbd6e1; }
QMenu::item { padding: 6px 18px 6px 24px; }
QMenu::item:selected { background: #e3edf8; }
QMenu::separator { height: 1px; background: #e2e9ef; margin: 3px 6px; }
QTabWidget::pane { border: 0; border-top: 1px solid #dbe3ec; }
QTabBar::tab { border: none; padding: 5px 10px; color: #576c82; }
QTabBar::tab:selected { font-weight: bold; color: #145b96; border-bottom: 2px solid #1765a5; }
QTableWidget, QPlainTextEdit, QTextBrowser {
    border: 0; background: white; alternate-background-color: #f6f9fc;
    gridline-color: #e3eaf0; selection-background-color: #dcebf9; selection-color: #123a60;
}
QHeaderView::section {
    background: #edf3f8; color: #3b5671; border: 0; border-right: 1px solid #e4ebf2; padding: 4px;
}
QSplitter::handle { background: transparent; }
QSplitter::handle:hover { background: #b1c7da; }
QSlider::groove:horizontal { height: 5px; border-radius: 2px; background: #d8e1ec; }
QSlider::sub-page:horizontal { background: #307cb8; border-radius: 2px; }
QSlider::handle:horizontal { width: 13px; margin: -5px 0; border-radius: 6px; background: #145e99; }
QToolTip { color: white; background: #1a2d43; border: none; padding: 4px; }
""".replace("_ASSET_DIR_", Path(__file__).parent.as_posix())


def panel(name="panel", *, horizontal=False, padding=8):
    """Build a consistently spaced layout in a frameless panel."""
    frame = QFrame()
    frame.setObjectName(name)
    layout = QHBoxLayout(frame) if horizontal else QVBoxLayout(frame)
    layout.setContentsMargins(padding, padding, padding, padding)
    layout.setSpacing(6)
    return frame, layout


def row(*widgets):
    box = QHBoxLayout()
    box.setSpacing(6)
    for widget in widgets:
        if widget is None:
            box.addStretch()
        else:
            box.addWidget(widget)
    return box


def label(text="", kind="hint"):
    widget = QLabel(text)
    widget.setObjectName(kind)
    widget.setTextFormat(Qt.TextFormat.PlainText)
    return widget


def button(text, callback=None, *, tip="", checkable=False, name=""):
    widget = QPushButton(text)
    widget.setCheckable(checkable)
    widget.setObjectName(name)
    if tip:
        widget.setToolTip(tip)
    if callback:
        widget.clicked.connect(callback)
    return widget


def combo(items, *, tip=""):
    widget = QComboBox()
    widget.addItems(list(items))
    if tip:
        widget.setToolTip(tip)
    return widget


def decimal(value, low, high, step, decimals=2):
    widget = QDoubleSpinBox()
    widget.setDecimals(decimals)
    widget.setRange(low, high)
    widget.setSingleStep(step)
    widget.setValue(value)
    widget.setKeyboardTracking(False)
    return widget


def image_bgr(array: np.ndarray) -> QImage:
    """Copy to Qt-owned storage before returning to the event loop."""
    pixels = np.ascontiguousarray(array)
    h, w = pixels.shape[:2]
    return QImage(pixels.data, w, h, pixels.strides[0], QImage.Format.Format_BGR888).copy()


def details(parent, title, data):
    """Show exact values and timestamps without rounding them to table-column widths."""
    dialog = QDialog(parent)
    dialog.setWindowTitle(title)
    dialog.resize(680, 520)
    layout = QVBoxLayout(dialog)
    text = QPlainTextEdit(data)
    text.setReadOnly(True)
    layout.addWidget(text)
    layout.addWidget(button("关闭", dialog.accept))
    dialog.exec()
