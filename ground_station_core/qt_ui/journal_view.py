"""两个日志页共用的增量文本、原文对照和阅读位置保护。"""

from __future__ import annotations

from contextlib import contextmanager

from PySide6.QtCore import QEvent, QSignalBlocker, QSize, Qt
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
    QBoxLayout,
    QHBoxLayout,
    QLayout,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QTextBrowser,
    QTextEdit,
    QWidget,
)

from .theme import COLORS, CONTROL_RADIUS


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


class JournalBar(QWidget):
    """宽屏合为一行，矮窗收起次要操作。重排时保留输入框和选区。"""

    def __init__(self) -> None:
        super().__init__()
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self._layout = QBoxLayout(QBoxLayout.Direction.TopToBottom, self)
        self._layout.setContentsMargins(0, 0, 0, 0)
        self._layout.setSpacing(4)
        # 单行最小宽度不能反向锁死主窗收窄。
        self._layout.setSizeConstraint(QLayout.SizeConstraint.SetNoConstraint)
        self.filters = QHBoxLayout()
        self.actions = QHBoxLayout()
        self.filters.setSpacing(5)
        self.actions.setSpacing(5)
        self._layout.addLayout(self.filters, 1)
        self._layout.addLayout(self.actions)
        self._compact = False
        self._short = False
        self._full_items: tuple[QWidget, ...] = ()
        self._compact_items: tuple[QWidget, ...] = ()

    def set_alternates(self, full: tuple[QWidget, ...], compact: tuple[QWidget, ...]) -> None:
        """紧凑模式由同一批控件和菜单共用操作，避免重建输入框丢失状态。"""
        self._full_items = full
        self._compact_items = compact
        for item in compact:
            item.hide()

    def set_panel_height(self, height: int) -> None:
        """矮窗无法容纳两排工具栏和两行记录，空间不足时改用菜单。"""
        # 140px 以内还要预留边距及长报文的横向滚动条。
        short = height < 140
        if self._short != short:
            self._short = short
            self._arrange()

    def minimumSizeHint(self) -> QSize:
        width = max(self.filters.minimumSize().width(), self.actions.minimumSize().width())
        return QSize(width, self.sizeHint().height())

    def _arrange(self) -> None:
        # 搜索框至少保留一段可辨识的输入空间，避免控件刚好放下却无法阅读。
        reserve = self.fontMetrics().horizontalAdvance("搜索消息") + 12
        one_row = self.filters.minimumSize().width() + self.actions.minimumSize().width() + reserve
        # 无论当前是否收起，都按完整控件宽度判断，以免两种布局之间反复切换。
        if self._compact:
            spacing = self.filters.spacing()
            one_row += sum(item.minimumSizeHint().width() + spacing for item in self._full_items)
            one_row -= sum(item.minimumSizeHint().width() + spacing for item in self._compact_items)
        compact = self._short and self.width() < one_row
        if self._compact != compact:
            self._compact = compact
            for item in self._full_items:
                item.setVisible(not compact)
            for item in self._compact_items:
                item.setVisible(compact)
        direction = (QBoxLayout.Direction.LeftToRight if compact or self.width() >= one_row
                     else QBoxLayout.Direction.TopToBottom)
        if direction != self._layout.direction():
            self._layout.setDirection(direction)
            self._layout.setSpacing(12 if direction == QBoxLayout.Direction.LeftToRight else 4)
            self.updateGeometry()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._arrange()

    def event(self, event) -> bool:
        if event.type() == QEvent.Type.LayoutRequest:
            self._arrange()
        return super().event(event)


class _Original(QTextBlockUserData):
    """与文字块一起淘汰，复制时保留原始换行、缩进、首尾空白。"""

    def __init__(self, text: str) -> None:
        super().__init__()
        self.text = text


class _RecordBrowser(QTextBrowser):
    """单击选中一条完整记录，拖选、双击选词和来源链接仍使用 Qt 原有行为。"""

    def mouseReleaseEvent(self, event) -> None:
        pos = event.position().toPoint()
        link = self.anchorAt(pos)
        super().mouseReleaseEvent(event)
        if (event.button() != Qt.MouseButton.LeftButton or link
                or event.modifiers() or self.textCursor().hasSelection()):
            return
        cursor = self.cursorForPosition(pos)
        if cursor.block().userData() is None:
            return
        # 不把末行下方的空白区域当作最后一条记录。
        rect = self.document().documentLayout().blockBoundingRect(cursor.block())
        if not rect.top() <= pos.y() + self.verticalScrollBar().value() <= rect.bottom():
            return
        horizontal = self.horizontalScrollBar().value()
        cursor.movePosition(QTextCursor.MoveOperation.EndOfBlock)
        cursor.movePosition(QTextCursor.MoveOperation.StartOfBlock, QTextCursor.MoveMode.KeepAnchor)
        self.setTextCursor(cursor)
        self.horizontalScrollBar().setValue(horizontal)

    def keyPressEvent(self, event) -> None:
        if event.key() == Qt.Key.Key_Escape and self.textCursor().hasSelection():
            cursor = self.textCursor()
            cursor.clearSelection()
            self.setTextCursor(cursor)
            event.accept()
            return
        super().keyPressEvent(event)


class JournalView(QSplitter):
    """每条事件或帧占用一个文字块，允许查看和复制当前记录的原文。"""

    def __init__(self, name: str, capacity: int) -> None:
        super().__init__(Qt.Orientation.Horizontal)
        self.viewer = _RecordBrowser()
        self.viewer.setObjectName(name)
        self.viewer.setAccessibleDescription("单击选中整条记录，拖动选取文字，Ctrl+C 复制，Esc 取消选择")
        self.viewer.setOpenLinks(False)
        self.viewer.setMinimumSize(120, 32)
        self.viewer.setLineWrapMode(QTextBrowser.LineWrapMode.NoWrap)
        self.viewer.document().setMaximumBlockCount(capacity)
        self._row = QTextBlockFormat()
        self._row.setTopMargin(3)
        self._row.setBottomMargin(3)
        tabs = []
        for width in (98, 160, 310):
            tab = QTextOption.Tab()
            tab.position = width
            tabs.append(tab)
        self._row.setTabPositions(tabs)
        self.viewer.cursorPositionChanged.connect(self._update_original)
        self.viewer.selectionChanged.connect(self._update_original)
        self.addWidget(self.viewer)
        self.setChildrenCollapsible(False)

        self.detail = QWidget()
        self._current: _Original | None = None
        layout = QHBoxLayout(self.detail)
        layout.setContentsMargins(2, 0, 0, 0)
        layout.setSpacing(4)
        self.original = QPlainTextEdit()
        self.original.setMinimumSize(110, 26)
        self.original.setReadOnly(True)
        self.original.setAccessibleName("当前行原文")
        self.original.setPlaceholderText("请选择一条记录")
        self.original.setStyleSheet(
            f"QPlainTextEdit {{ background: {COLORS['surface_alt']}; border: 1px solid {COLORS['border']};"
            f"border-radius: {CONTROL_RADIUS}px; }}"
        )
        layout.addWidget(self.original, 1)
        self.copy_button = compact_button("复制原文")
        self.copy_button.clicked.connect(self._copy_original)
        layout.addWidget(self.copy_button, 0, Qt.AlignmentFlag.AlignTop)
        self.addWidget(self.detail)
        self.detail.hide()
        self.setSizes([600, 400])

        self.original_button = compact_button("原文 ▸")
        self.original_button.setCheckable(True)
        self.original_button.setToolTip("单击选中整条记录，拖动选取文字。展开查看完整原文并复制")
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
        cursor = self.viewer.textCursor()
        if self.detail.isHidden() and not cursor.hasSelection():
            self.viewer.setExtraSelections([])
            return
        data = cursor.block().userData()
        if not self.detail.isHidden() and self._current is not data:
            self._current = data
            self.original.setPlainText(data.text if data else "")
        selection = QTextEdit.ExtraSelection()
        selection.cursor = cursor
        selection.cursor.clearSelection()
        highlight = QColor(COLORS["accent"])
        highlight.setAlpha(38)
        selection.format.setBackground(highlight)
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
            # 隐藏页第一次显示时，Qt 还会滚动到光标。停在行首以保留时间和方向。
            cursor.movePosition(QTextCursor.MoveOperation.StartOfBlock)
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
