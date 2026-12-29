"""两版摄像头面板共用的下视录像页。ROS 只读状态，文件按需经机载 HTTP 获取。"""

from __future__ import annotations

import tempfile
import threading
import time
from pathlib import Path
from urllib.parse import urlencode, urlsplit
from zipfile import BadZipFile, ZipFile

from PySide6.QtCore import Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QFileDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QTabWidget,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ground_station_core.qt_ui import theme as active_theme
from video_service.file_manager_app import MediaClient, human_size

from .live_view import DowncamPreview, InspectionPreview
from .media_status import ElidedLabel

_C = active_theme.COLORS
_STATES = {
    "disabled": ("录像关闭", "muted"), "standby": ("待机", "accent"),
    "starting": ("启动中", "accent"), "recording": ("录制中", "success"),
    "error": ("异常", "danger"), "offline": ("离线", "muted"),
}
# 大文件目录按需刷新，不随每次 ROS 心跳下载。
_LIST_SECONDS = 15
_ROLE = Qt.ItemDataRole.UserRole


def _elapsed(value):
    seconds = max(0, int(value))
    return f"{seconds // 3600:02d}:{seconds // 60 % 60:02d}:{seconds % 60:02d}"


class CameraTabs(QTabWidget):
    """保留原云台控件、播放器和草稿，直播与录像管理按需发现机载服务。"""

    def __init__(self, test_page, get_client, settings):
        super().__init__()
        self.setStyleSheet(f"""
            QLabel#cardTitle {{ font-weight: 700; font-size: 14px; }}
            QLabel#playbackStatus {{
                background: {_C['surface_alt']}; color: {_C['accent']};
                font-weight: 600; padding: 2px 8px; border-radius: 3px;
            }}
            QPushButton#liveButton {{
                min-width: 36px; max-width: 36px; padding-left: 0; padding-right: 0;
                color: white; background: {_C['accent']}; border-color: {_C['accent']};
            }}
            QPushButton#liveButton:hover {{ background: {_C['accent_hover']}; }}
            QPushButton[layer="true"] {{ padding-left: 16px; padding-right: 16px; }}
            QPushButton[layer="true"]:checked {{
                background: {_C['accent']}; color: white; border-color: {_C['accent']};
            }}
            QPushButton#trackLayer:checked {{
                background: {_C['success']}; border-color: {_C['success']};
            }}
            QTabWidget::pane {{ border: none; }}
            QTabWidget::tab-bar {{ left: 8px; }}
            QTabBar::tab {{
                padding: 0 14px; margin: 6px 4px 0 0; min-height: 26px;
                color: {_C['muted']}; border: 1px solid transparent; border-radius: 3px;
            }}
            QTabBar::tab:hover {{ background: {_C['surface_alt']}; }}
            QTabBar::tab:selected {{
                color: {_C['accent']}; background: white; border-color: {_C['border']};
                font-weight: 700;
            }}
        """)
        live = QWidget()
        row = QHBoxLayout(live)
        row.setContentsMargins(8, 8, 8, 8)
        row.setSpacing(8)
        self.preview = DowncamPreview(get_client)
        self.inspection = InspectionPreview(get_client)
        row.addWidget(self.inspection, 1)
        row.addWidget(self.preview, 1)
        self.addTab(live, "双路直播")
        self.downcam = DowncamPage(get_client)
        self.addTab(self.downcam, "下视录像")
        self.addTab(settings, "巡检设置")
        self.test_page = test_page
        self.addTab(test_page, "RTSP 测试")

    def shutdown(self):
        self.inspection.shutdown()
        self.preview.shutdown()
        self.downcam.shutdown()


class _RecorderClient(MediaClient):
    """机载接口根含会话路径，避免绝对路径拼接丢失该前缀。"""

    def file_url(self, record):
        return self.api_url + "/api/file?" + urlencode({"id": record["id"]})

    def download(self, record, destination, **options):
        """整架次是无长度的 ZIP 流，先检查末尾目录再替换目标文件。"""
        if "files" not in record:
            return super().download(record, destination, **options)
        with tempfile.TemporaryDirectory(dir=destination.parent) as staging:
            archive = Path(staging) / "flight.zip"
            super().download(record, archive, **options)
            try:
                with ZipFile(archive) as received:
                    for file in record["files"]:
                        item = received.getinfo(file["filename"])
                        # 保护标志可能在列目录后更新，清单大小会有变化。
                        if item.filename != "flight.json" and item.file_size != file["size_bytes"]:
                            raise BadZipFile()
            except (KeyError, BadZipFile) as exc:
                raise OSError("架次下载不完整，请重试") from exc
            archive.replace(destination)
        return str(destination)


class _StorageValue(QSpinBox):
    """避免滚动时误改清理范围。"""

    def wheelEvent(self, event):
        event.ignore()


class _StorageDialog(QDialog):
    """以机载当前值为基准，只提交操作者改动的字段。"""

    def __init__(self, parent, values):
        super().__init__(parent)
        self.setWindowTitle("录像存储设置")
        self.values = values
        form = QFormLayout(self)
        form.setContentsMargins(18, 16, 18, 16)
        form.setSpacing(12)
        self.cleanup = QCheckBox("自动清理旧录像")
        self.cleanup.setChecked(values["cleanup"])
        form.addRow(self.cleanup)
        self.quota = _StorageValue()
        self.quota.setRange(1, 10000)
        self.quota.setSuffix(" GB")
        self.quota.setValue(values["quota_gb"])
        form.addRow("录像配额", self.quota)
        self.days = _StorageValue()
        self.days.setRange(1, 3650)
        self.days.setSuffix(" 天")
        self.days.setValue(values["days"])
        self.days.setEnabled(self.cleanup.isChecked())
        self.cleanup.toggled.connect(self.days.setEnabled)
        form.addRow("保留期限", self.days)
        hint = QLabel("过期、超额或余量低于 10 GiB 时，优先清理最早的未保护录像。")
        hint.setObjectName("mutedLabel")
        form.addRow(hint)
        actions = QHBoxLayout()
        actions.addStretch()
        cancel = QPushButton("取消")
        cancel.clicked.connect(self.reject)
        actions.addWidget(cancel)
        save = QPushButton("保存到飞机")
        save.setProperty("role", "primary")
        save.clicked.connect(self.accept)
        actions.addWidget(save)
        form.addRow(actions)

    def changes(self):
        values = {"cleanup": self.cleanup.isChecked(), "quota_gb": self.quota.value(), "days": self.days.value()}
        return {key: value for key, value in values.items() if value != self.values[key]}


class DowncamPage(QWidget):
    """只以最新机载快照显示录像状态，慢下载不阻塞配置和状态刷新。"""

    completed = Signal(object, str, object, str)
    progress = Signal(object, object, object)  # Python 整数保留超过 2 GiB 的字节计数。

    def __init__(self, get_client):
        super().__init__()
        self.get_client = get_client
        self.client = None
        self.aircraft = ""
        self.settings = {}
        self.state = ""
        self.busy = set()
        self.cancel = None
        self.preview = None
        self.next_list = 0
        self.setStyleSheet(f"""
            QFrame#recCard {{ background: white; border: 1px solid {_C['border']}; border-radius: 4px; }}
            QLabel#recHeading {{ font-weight: 700; font-size: 15px; }}
            QLabel#recTime {{ font-size: 22px; font-weight: 600; }}
            QTreeWidget {{
                border: none; background: white; selection-background-color: #dcebf5;
                selection-color: {_C['text']};
            }}
            QTreeWidget::item {{ min-height: 32px; border-bottom: 1px solid {_C['surface_alt']}; }}
            QTreeWidget::item:selected {{ background: #dcebf5; color: {_C['text']}; }}
            QHeaderView::section {{
                background: {_C['surface_alt']}; color: {_C['muted']};
                border: none; padding: 6px 4px; font-weight: 600;
            }}
            QProgressBar {{ background: {_C['background']}; border: none; border-radius: 3px; }}
            QProgressBar::chunk {{ background: {_C['accent']}; border-radius: 3px; }}
        """)
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)
        summary = QHBoxLayout()
        root.addLayout(summary)
        recording = self._card(summary)
        self.name = QLabel()
        self.name.setObjectName("recHeading")
        self.state_label = QLabel()
        self.enabled = QCheckBox("起飞自动录像")
        self.enabled.clicked.connect(self._toggle)
        head = QHBoxLayout()
        head.addWidget(self.name)
        head.addWidget(self.state_label)
        head.addStretch()
        head.addWidget(self.enabled)
        recording.addLayout(head)
        metrics = QHBoxLayout()
        self.elapsed = QLabel()
        self.elapsed.setObjectName("recTime")
        metrics.addWidget(self.elapsed)
        metrics.addStretch()
        self.format = QLabel()
        metrics.addWidget(self.format)
        recording.addLayout(metrics)

        storage = self._card(summary)
        top = QHBoxLayout()
        self.disk = QLabel()
        self.disk.setObjectName("recHeading")
        top.addWidget(self.disk, 1)
        self.edit = QPushButton("清理设置")
        self.edit.setProperty("mediaCompact", True)
        self.edit.clicked.connect(self._edit)
        top.addWidget(self.edit)
        storage.addLayout(top)
        self.used = QProgressBar()
        self.used.setFixedHeight(6)
        self.used.setTextVisible(False)
        storage.addWidget(self.used)
        spaces = QHBoxLayout()
        self.usage = QLabel()
        self.remaining = QLabel()
        spaces.addWidget(self.usage)
        spaces.addStretch()
        spaces.addWidget(self.remaining)
        storage.addLayout(spaces)
        self.alert = ElidedLabel()
        self.alert.setObjectName("mediaAlert")
        root.addWidget(self.alert)

        library = self._card(root)
        heading = QHBoxLayout()
        title = QLabel("机载录像")
        title.setObjectName("recHeading")
        heading.addWidget(title)
        heading.addStretch()
        self.refresh = QPushButton("刷新")
        self.refresh.clicked.connect(self._list)
        self.open = QPushButton("打开分段")
        self.open.clicked.connect(lambda: self._download(view=True))
        self.download = QPushButton("下载")
        self.download.setProperty("role", "primary")
        self.download.clicked.connect(self._download)
        self.keep = QPushButton("保护架次")
        self.keep.clicked.connect(self._protect)
        self.delete = QPushButton("删除架次")
        self.delete.clicked.connect(self._delete)
        for button in (self.refresh, self.open, self.download, self.keep, self.delete):
            button.setProperty("mediaCompact", True)
            heading.addWidget(button)
        library.addLayout(heading)
        self.tree = QTreeWidget()
        self.tree.setUniformRowHeights(True)
        self.tree.setHeaderLabels(["开始时间 / 文件", "时长", "大小", "状态"])
        header = self.tree.header()
        header.setDefaultAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        header.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        for column in (1, 2, 3):
            self.tree.setColumnWidth(column, 125)
        self.tree.itemSelectionChanged.connect(self._controls)
        library.addWidget(self.tree, 1)
        self.empty = QLabel()
        self.empty.setObjectName("mutedLabel")
        self.empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
        library.addWidget(self.empty, 1)
        footer = QHBoxLayout()
        self.feedback = ElidedLabel()
        self.feedback.setObjectName("mutedLabel")
        footer.addWidget(self.feedback, 1)
        self.transfer = QProgressBar()
        self.transfer.setFixedSize(160, 6)
        self.transfer.setTextVisible(False)
        self.transfer.hide()
        footer.addWidget(self.transfer)
        self.abort = QPushButton("取消下载")
        self.abort.clicked.connect(self._cancel)
        self.abort.hide()
        footer.addWidget(self.abort)
        library.addLayout(footer)

        self.timer = QTimer(self)
        self.timer.setInterval(500)
        self.timer.timeout.connect(self._poll)
        self.completed.connect(self._complete)
        self.progress.connect(self._progress)
        self._render({})

    @staticmethod
    def _card(layout):
        card = QFrame()
        card.setObjectName("recCard")
        layout.addWidget(card, 1)
        content = QVBoxLayout(card)
        content.setContentsMargins(14, 10, 14, 10)
        content.setSpacing(8)
        return content

    def showEvent(self, event):
        super().showEvent(event)
        self.next_list = 0
        self.timer.start()
        self._poll()

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)

    def _cancel(self):
        if self.cancel:
            self.cancel.set()

    def shutdown(self):
        """关闭地面端轮询和下载，绝不更改录像开关。"""
        self.timer.stop()
        self._cancel()
        self.client = None

    def _poll(self):
        """从云台客户端共用的 ROS 线程读取下视服务通告。"""
        ros = self.get_client()
        try:
            data = ros.downcam_status() if ros else {"error": "无法启动视频通信"}
            self._render(data)
        except (ValueError, KeyError, TypeError, AttributeError):
            self._render({"error": "下视录像服务版本不兼容"})

    def _render(self, data):
        """切换飞机或服务重启时丢弃旧目录和请求，避免跨机操作。"""
        url = data.get("api_url", "")
        if url and (urlsplit(url).scheme != "http" or not urlsplit(url).hostname):
            raise ValueError("机载录像地址无效")
        aircraft = data.get("aircraft_id", "")
        if aircraft != self.aircraft or url != (self.client.api_url if self.client else ""):
            self._cancel()
            self.cancel = None
            self.abort.hide()
            self.transfer.hide()
            self.busy.clear()
            self.feedback.setText("")
            self.tree.clear()
            self.aircraft = aircraft
            self.client = _RecorderClient(url) if url else None
            self.next_list = 0
        state = data["state"] if aircraft else "offline"
        label, tone = _STATES[state]
        if state != self.state:
            self.next_list = 0
            self.state = state
            self.state_label.setText(f"●  {label}")
            self.state_label.setStyleSheet(f"color: {_C[tone]}; font-weight: 600;")
        self.name.setText(aircraft or "机载服务")
        self.settings = data["settings"] if aircraft else {}
        self.enabled.setChecked(self.settings.get("enabled", False))
        self.elapsed.setText(_elapsed(data["duration_s"]) if aircraft else "--:--:--")
        if aircraft:
            rate = f"{data['fps']:.1f} fps"
            if data.get("camera_held") and state != "recording":
                rate = "相机已开流"
            self.format.setText(f"{rate}   ·   {data['width']} × {data['height']}")
            total, free = data["total_bytes"], data["free_bytes"]
            used = data.get("used_bytes", total - free)
            self.disk.setText(f"磁盘已用  {human_size(used)}")
            self.used.setValue(round(100 * used / total) if total else 0)
            self.usage.setText(f"录像  {human_size(data['recording_bytes'])}")
            self.remaining.setText(f"剩余  {human_size(free)}")
            if not self.client:
                self._empty("机载文件服务暂不可用")
            elif not self.tree.topLevelItemCount() and not self.next_list:
                self._empty("正在读取录像…")
            if time.monotonic() >= self.next_list:
                self._list()
        else:
            self.format.setText("— fps   ·   — × —")
            self.disk.setText("机载存储")
            self.used.setValue(0)
            self.usage.setText("录像  —")
            self.remaining.setText("剩余  —")
            self._empty("等待机载录像服务连接")
        error = data.get("error", "")
        self.alert.setText(error)
        self.alert.setVisible(bool(error))
        self._controls()

    def _selection(self):
        item = self.tree.currentItem()
        if not item or not item.isSelected():
            return {}, {}
        parent = item.parent()
        return (parent or item).data(0, _ROLE), item.data(0, _ROLE) if parent else {}

    def _controls(self):
        ready = self.client is not None and "settings" not in self.busy
        self.enabled.setEnabled(ready)
        self.edit.setEnabled(ready)
        flight, file = self._selection()
        for button in (self.download, self.keep, self.delete):
            button.setVisible(bool(self.tree.topLevelItemCount()))
        self.open.setVisible(bool(file and file["filename"].endswith(".mkv")))
        self.refresh.setVisible(self.client is not None)
        available = self.client is not None and not self.busy.intersection({"delete", "keep"})
        self.refresh.setEnabled(available and "flights" not in self.busy)
        mutable = available and bool(flight) and not flight["active"] and not self.cancel
        self.open.setEnabled(bool(mutable and file and file["filename"].endswith(".mkv")))
        self.download.setEnabled(bool(mutable))
        self.keep.setText("取消保护" if flight.get("protected") else "保护架次")
        self.keep.setEnabled(bool(available and flight and not file and not self.cancel))
        self.delete.setEnabled(bool(mutable and not file and not flight["protected"]))

    def _toggle(self, checked):
        self.enabled.setChecked(self.settings["enabled"])
        self._request("settings", {"enabled": checked})

    def _edit(self):
        client = self.client
        dialog = _StorageDialog(self, self.settings)
        if dialog.exec() and dialog.changes() and client is self.client:
            self._request("settings", dialog.changes())

    def _protect(self):
        flight, _ = self._selection()
        self._request("keep", {"id": flight["id"], "protected": not flight["protected"]})

    def _delete(self):
        """确认时保留原架次 ID，期间列表刷新或连接变化都不重新选取目标。"""
        client = self.client
        flight, _ = self._selection()
        confirm = QMessageBox(QMessageBox.Icon.Warning, "删除架次", "", parent=self)
        confirm.setTextFormat(Qt.TextFormat.PlainText)
        confirm.setText(f"永久删除 {self.aircraft} 的架次 {flight['id']}？")
        confirm.setInformativeText(f"将同时删除全部录像分段和时间戳，共 {human_size(flight['size_bytes'])}。")
        remove = confirm.addButton("删除", QMessageBox.ButtonRole.DestructiveRole)
        confirm.setDefaultButton(confirm.addButton("取消", QMessageBox.ButtonRole.RejectRole))
        confirm.exec()
        if client is self.client and confirm.clickedButton() == remove:
            self._request("delete", {"id": flight["id"]})

    def _list(self):
        if self.client and not self.busy.intersection({"flights", "delete", "keep"}):
            self.next_list = time.monotonic() + _LIST_SECONDS
            self._request("flights")

    def _request(self, action, body=None):
        self._run(action, lambda client: client.request("/api/" + action, body))

    def _run(self, action, job):
        """后台处理 HTTP 和文件 IO，所有结果在 Qt 线程按会话接收。"""
        client = self.client
        self.busy.add(action)
        self._controls()

        def work():
            result, error = None, ""
            try:
                result = job(client)
            except Exception as exc:  # noqa: BLE001 - 后台任务必须回传失败，恢复可操作状态。
                error = str(exc) or "请求失败"
            try:
                self.completed.emit(client, action, result, error)
            except RuntimeError:
                pass  # 面板已销毁。

        threading.Thread(target=work, daemon=True).start()

    def _complete(self, client, action, result, error):
        """仅把结果交给发起请求的会话。"""
        if client is not self.client:
            return
        self.busy.discard(action)
        if action in ("download", "open"):
            if self.cancel.is_set() and error:
                error = "已取消下载"
            self.cancel = None
            self.abort.hide()
            self.transfer.hide()
        if error:
            self.feedback.setText(error)
            if action == "flights" and not self.tree.topLevelItemCount():
                self._empty("无法读取录像，请刷新重试")
        elif action == "flights":
            try:
                self._populate(result["flights"])
            except (KeyError, TypeError, ValueError, OSError, OverflowError):
                self.tree.clear()
                self._empty("无法解析机载录像目录")
        elif action == "open":
            opened = QDesktopServices.openUrl(QUrl.fromLocalFile(result))
            self.feedback.setText("" if opened else "无法打开录像，请检查默认播放器")
        elif action == "download":
            self.feedback.setText(f"已保存到 {result}")
        else:
            self.feedback.setText({"settings": "设置已保存", "delete": "已删除架次", "keep": "保护状态已更新"}[action])
            self.next_list = 0
        self._controls()

    def _empty(self, message):
        self.tree.setVisible(not message)
        self.empty.setText(message)
        self.empty.setVisible(bool(message))

    def _populate(self, flights):
        """按架次折叠分段，刷新后保持展开、选择和滚动位置。"""
        flight, file = self._selection()
        selected = (file or flight).get("id")
        expanded = {
            item.data(0, _ROLE)["id"] for i in range(self.tree.topLevelItemCount())
            if (item := self.tree.topLevelItem(i)).isExpanded()
        }
        scroll = self.tree.verticalScrollBar().value()
        self.tree.clear()
        self._empty("" if flights else "暂无下视录像")
        for entry in flights:
            start = time.strftime("%Y-%m-%d  %H:%M:%S", time.localtime(entry["started_at"]))
            duration = _elapsed(entry["ended_at"] - entry["started_at"]) if entry["ended_at"] else "—"
            tags = []
            if entry["active"]:
                tags.append("当前架次")
            if entry["interrupted"] or entry.get("error"):
                tags.append("中断")
            if entry["protected"]:
                tags.append("已保护")
            row = QTreeWidgetItem(self.tree, [
                start, duration, human_size(entry["size_bytes"]), " · ".join(tags) or "已结束",
            ])
            row.setToolTip(3, entry.get("error", ""))
            row.setData(0, _ROLE, entry)
            row.setToolTip(0, entry["id"])
            row.setExpanded(entry["id"] in expanded)
            if entry["id"] == selected:
                self.tree.setCurrentItem(row)
            for record in entry["files"]:
                child = QTreeWidgetItem(row, [record["filename"], "", human_size(record["size_bytes"])])
                child.setData(0, _ROLE, record)
                if record["id"] == selected:
                    self.tree.setCurrentItem(child)
        self.tree.verticalScrollBar().setValue(scroll)

    def _download(self, *, view=False):
        """整架次下载 ZIP，分段可单独保存或在本机默认播放器中查看。"""
        client = self.client
        flight, file = self._selection()
        record = file or flight
        name = Path(file["filename"]).name if file else Path(flight["id"]).name + ".zip"
        if view:
            if self.preview is None:
                self.preview = tempfile.TemporaryDirectory(prefix="downcam-view-")
            destination = Path(self.preview.name) / (Path(flight["id"]).name + "-" + name)
        else:
            target, _ = QFileDialog.getSaveFileName(self, "下载录像", name)
            if not target or client is not self.client:
                return
            destination = Path(target)
        cancel = self.cancel = threading.Event()
        self.abort.show()
        self.feedback.setText(f"正在下载 {name}…")
        last = 0.0

        def progress(done, total):
            nonlocal last
            now = time.monotonic()
            if now - last >= 0.1:
                last = now
                self.progress.emit(client, done, total)

        self._run("open" if view else "download", lambda api: api.download(
            record, destination, progress=progress, cancel=cancel,
        ))

    def _progress(self, client, done, total):
        if client is self.client and self.cancel:
            self.transfer.setRange(0, 100 if total else 0)
            self.transfer.setValue(round(100 * done / total) if total else 0)
            self.transfer.show()
