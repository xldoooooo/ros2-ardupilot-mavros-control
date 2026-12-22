"""两个日志页共用的增量文本、原文对照和阅读位置保护。"""

from __future__ import annotations

from contextlib import contextmanager

from PySide6.QtCore import QSignalBlocker, Qt
from PySide6.QtGui import (
    QColor,
    QFont,
    QTextBlockFormat,
    QTextBlockUserData,
    QTextCharFormat,
    QTextCursor,
    QTextFormat,
    QTextOption,
)
from PySide6.QtWidgets import (
    QApplication,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QSplitter,
    QTextBrowser,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


def text_style(color: str, *, bold: bool = False, background: str = "") -> QTextCharFormat:
    """用纯文本加样式展示外部内容，避免消息被当作 HTML 解释。"""
    style = QTextCharFormat()
    style.setForeground(QColor(color))
    if bold:
        style.setFontWeight(QFont.Weight.Bold)
    if background:
        style.setBackground(QColor(background))
    return style


def compact_button(title: str) -> QPushButton:
    """构建日志行内按钮。"""
    button = QPushButton(title)
    button.setProperty("compact", True)
    return button


class _Original(QTextBlockUserData):
    """与文字块一起淘汰，复制时保留原始换行、缩进、首尾空白。"""

    def __init__(self, text: str) -> None:
        super().__init__()
        self.text = text


class JournalView(QSplitter):
    """每条事件或帧占用一个文字块，允许查看和复制当前记录的原文。"""

    def __init__(self, name: str, capacity: int) -> None:
        super().__init__(Qt.Orientation.Horizontal)
        self.viewer = QTextBrowser()
        self.viewer.setObjectName(name)
        self.viewer.setOpenLinks(False)
        self.viewer.setLineWrapMode(QTextBrowser.LineWrapMode.NoWrap)
        self.viewer.document().setMaximumBlockCount(capacity)
        self._row = QTextBlockFormat()
        self._row.setTopMargin(5)
        self._row.setBottomMargin(5)
        tabs = []
        for width in (100, 168, 286):
            tab = QTextOption.Tab()
            tab.position = width
            tabs.append(tab)
        self._row.setTabPositions(tabs)
        self.viewer.cursorPositionChanged.connect(self._update_original)
        self.addWidget(self.viewer)
        self.setChildrenCollapsible(False)

        self.detail = QWidget()
        self._current: _Original | None = None
        layout = QVBoxLayout(self.detail)
        layout.setContentsMargins(6, 0, 0, 0)
        layout.setSpacing(2)
        controls = QHBoxLayout()
        controls.addWidget(QLabel("当前行原文"))
        controls.addStretch(1)
        self.copy_button = compact_button("复制原文")
        self.copy_button.clicked.connect(self._copy_original)
        controls.addWidget(self.copy_button)
        layout.addLayout(controls)
        self.original = QPlainTextEdit()
        self.original.setReadOnly(True)
        self.original.setAccessibleName("当前行原文")
        layout.addWidget(self.original)
        self.addWidget(self.detail)
        self.detail.hide()
        self.setSizes([600, 400])

        self.original_button = compact_button("原文 ▸")
        self.original_button.setCheckable(True)
        self.original_button.setToolTip("选择一行，展开完整原文并复制")
        self.original_button.toggled.connect(self._toggle_original)

    def _toggle_original(self, checked: bool) -> None:
        offset = self.viewer.horizontalScrollBar().value()
        self.original_button.setText("收起 ◂" if checked else "原文 ▸")
        self.detail.setVisible(checked)
        if not checked:
            self.viewer.setExtraSelections([])
        self._update_original()
        self.viewer.ensureCursorVisible()
        self.viewer.horizontalScrollBar().setValue(offset)

    def _update_original(self) -> None:
        if self.detail.isHidden():
            return
        data = self.viewer.textCursor().block().userData()
        if self._current is not data:
            self._current = data
            self.original.setPlainText(data.text if data else "")
        selection = QTextEdit.ExtraSelection()
        selection.cursor = self.viewer.textCursor()
        selection.cursor.clearSelection()
        selection.format.setBackground(QColor("#e8f3fa"))
        selection.format.setProperty(QTextFormat.Property.FullWidthSelection, True)
        self.viewer.setExtraSelections([selection] if data else [])
        self.copy_button.setEnabled(data is not None)

    def _copy_original(self) -> None:
        data = self.viewer.textCursor().block().userData()
        if data is not None:
            QApplication.clipboard().setText(data.text)

    def clear(self) -> None:
        self.viewer.clear()
        self._current = None
        self.original.clear()
        self._update_original()

    @contextmanager
    def batch(self, follow: bool):
        """分批排版。选区和原文阅读优先于跟随，避免打断复制。"""
        horizontal = self.viewer.horizontalScrollBar()
        vertical = self.viewer.verticalScrollBar()
        x, y = horizontal.value(), vertical.value()
        reading = self.viewer.textCursor().hasSelection() or not self.detail.isHidden()
        cursor = QTextCursor(self.viewer.document())
        cursor.movePosition(QTextCursor.MoveOperation.End)
        previous = self.viewer.textCursor()
        position, anchor = previous.position(), previous.anchor()
        # 光标或选区恰在文末时，Qt 默认把新行也纳入选区。用独立水位追踪
        # 淘汰旧块导致的偏移，避免阅读最后一条时被新记录覆盖。
        previous_end = QTextCursor(cursor)
        previous_end.setKeepPositionOnInsert(True)
        end = cursor.position()
        with QSignalBlocker(self.viewer):
            cursor.beginEditBlock()
            try:
                yield cursor
            finally:
                cursor.endEditBlock()
            if reading and end and max(position, anchor) == end:
                lost = end - previous_end.position()
                previous.setPosition(max(0, anchor - lost))
                previous.setPosition(max(0, position - lost), QTextCursor.MoveMode.KeepAnchor)
                self.viewer.setTextCursor(previous)
        if follow and not reading:
            self.viewer.setTextCursor(cursor)
            vertical.setValue(vertical.maximum())
        else:
            vertical.setValue(y)
        horizontal.setValue(x)
        self._update_original()

    def start_record(self, cursor: QTextCursor, original: str) -> None:
        """存下独立原文。显示时用段内换行，避免多行内容影响记录计数。"""
        if cursor.block().userData() is not None:
            cursor.insertBlock()
        else:
            cursor.setBlockFormat(self._row)
        cursor.block().setUserData(_Original(original))

    @staticmethod
    def display_text(text: str) -> str:
        lines = text.replace("\r\n", "\n").replace("\r", "\n")
        return lines.replace("\n", "\u2028").replace("\u2029", "\u2028")
