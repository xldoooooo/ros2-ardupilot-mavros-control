"""地面站手动拉流测试。端口探测与播放器各自报告结果，只有真实解码帧算成功。"""

import socket
import time
from datetime import datetime
from urllib.parse import urlsplit

from PySide6.QtCore import QTimer, QUrl
from PySide6.QtNetwork import QAbstractSocket, QTcpSocket
from PySide6.QtWidgets import QApplication, QHBoxLayout, QPushButton, QWidget

from .media_status import ElidedLabel


class PullDiagnostics(QWidget):
    """记录单次测试，复制时去掉用户信息、查询参数和播放器原始报错。"""

    def __init__(self, panel):
        super().__init__()
        self.panel = panel
        self.probe = None
        self.started = None
        self.result = ElidedLabel()
        self.result.setObjectName("mutedLabel")
        self.copy = QPushButton("复制结果")
        self.copy.setToolTip("复制本机测试记录，省略账号、密码和查询参数")
        self.copy.clicked.connect(self._copy)
        self.retry = QPushButton("重新测试")
        self.retry.clicked.connect(panel._reconnect_preview)
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(self.result, 1)
        row.addWidget(self.retry)
        row.addWidget(self.copy)
        self.reset()
        panel.rtsp_url_input.textChanged.connect(self._render)

    def reset(self):
        if self.probe:
            self._finish_probe("")
        self.started = None
        self.tested_url = ""
        self.retry.setEnabled(False)
        self.copy.setEnabled(False)
        self.result.setText("输入对方使用的完整地址，测试本机能否拉流")

    def start(self, url):
        """异步检查同一目标的 TCP 端口，不干预播放器的 RTSP 协商。"""
        self.reset()
        parsed = urlsplit(url)
        self.target = "rtsp://" + parsed.netloc.rsplit("@", 1)[-1] + parsed.path
        # 不在额外的 DESCRIBE 请求中传递账号密码，认证由播放器处理。
        self.uri = None if parsed.username is not None else bytes(QUrl(url.split("#", 1)[0]).toEncoded())
        self.peer = ""
        self.date = datetime.now().astimezone().isoformat(timespec="seconds")
        self.tested_url = url
        self.started = time.monotonic()
        self.tcp = "TCP 检查中"
        self.video = "等待首帧"
        self.size = ""
        self.first = ""
        self.retry.setEnabled(True)
        self.copy.setEnabled(True)
        self._render()
        probe = self.probe = QTcpSocket(self)
        probe.setReadBufferSize(4096)
        probe.readyRead.connect(self._response)
        probe.connected.connect(self._connected)
        probe.errorOccurred.connect(self._error)
        QTimer.singleShot(4000, probe, lambda: self._timeout(probe))
        probe.connectToHost(parsed.hostname, parsed.port or 554)

    def _connected(self):
        if self.sender() != self.probe:
            return
        self.peer = f"TCP 可达  {self.probe.peerAddress().toString()}"
        if not self.uri:
            return self._finish_probe(self.peer)
        self.probe.write(b"DESCRIBE " + self.uri + b" RTSP/1.0\r\nCSeq: 1\r\nAccept: application/sdp\r\n\r\n")

    def _response(self):
        """独立请求只读响应首行，不建立第二路播放会话。"""
        if self.sender() != self.probe or not self.probe.canReadLine():
            return
        fields = bytes(self.probe.readLine()).split()
        if len(fields) < 2 or not fields[0].startswith(b"RTSP/") or not fields[1].isdigit() or len(fields[1]) != 3:
            return self._finish_probe(self.peer + " · 非 RTSP 响应")
        code = int(fields[1])
        reason = {401: "需认证", 403: "拒绝访问", 404: "未找到流", 503: "服务不可用"}.get(code, "")
        self._finish_probe(f"{self.peer} · RTSP {code} {reason}".rstrip())

    def _error(self, error):
        if self.sender() == self.probe:
            reason = {
                QAbstractSocket.SocketError.HostNotFoundError: "域名解析失败",
                QAbstractSocket.SocketError.ConnectionRefusedError: "TCP 连接被拒绝",
                QAbstractSocket.SocketError.SocketTimeoutError: "TCP 连接超时",
            }.get(error, "TCP 连接失败")
            self._finish_probe(self.peer + " · 未收到 RTSP 响应" if self.peer else reason)

    def _timeout(self, probe):
        if self.probe == probe:
            self._finish_probe(self.peer + " · RTSP 超时" if self.peer else "TCP 检查超时")

    def _finish_probe(self, value):
        probe, self.probe = self.probe, None
        probe.abort()
        probe.deleteLater()
        self.tcp = value
        self._render()

    def frame(self, frame):
        if self.started is None or not frame.isValid():
            return
        if not self.first:
            self.first = f"首帧 {time.monotonic() - self.started:.2f} s"
        size = f"{frame.width()} × {frame.height()}"
        if self.size != size or self.video != "解码成功":
            self.size = size
            self.video = "解码成功"
            self._render()

    def check_first_frame(self):
        if self.started is not None and not self.first and time.monotonic() - self.started > 10:
            if self.video in ("等待首帧", "媒体已加载，等待解码"):
                self.update_state("超过 10 秒未解码出画面")

    def update_state(self, state):
        if self.started is not None:
            self.video = state
            self._render()

    def _render(self):
        if self.started is None:
            return
        self.summary = "   ·   ".join(filter(None, [self.tcp, self.video, self.size, self.first]))
        changed = self.panel.rtsp_url_input.text().strip() != self.tested_url
        self.result.setText("地址已修改，画面和结果仍对应原地址" if changed else self.summary)

    def _copy(self):
        report = [
            f"RTSP 本机测试  {socket.gethostname()}  {self.date}",
            self.target, self.summary,
            f"记录时间 {datetime.now().astimezone().isoformat(timespec='seconds')}  {self.panel.playback_status.text()}",
            f"播放 {self.panel.elapsed_value.text()}  平均 {self.panel.fps_value.text()}",
            "仅代表该地面站的访问结果，未验证其他客户端的网络与解码能力。",
        ]
        QApplication.clipboard().setText("\n".join(report))
        self.copy.setText("已复制")
        QTimer.singleShot(1500, self.copy, lambda: self.copy.setText("复制结果"))
