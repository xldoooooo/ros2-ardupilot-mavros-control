"""Opt-in Unreal window. Publish the observer cursor without accepting simulator commands."""

import os
from pathlib import Path

from PySide6.QtCore import QProcess, QTimer, Signal
from PySide6.QtNetwork import QHostAddress, QTcpServer

from ..factory import checked_asset
from ..factory.rig import Motion, Rig
from ..ue.bridge import SITES, state_packet
from .ui import button


class UnrealPreview(QTcpServer):
    """A single observer on loopback, optionally started and stopped with this workbench."""

    stopped = Signal()

    def __init__(self, panel):
        super().__init__(panel)
        self.panel = panel
        self.button = button("UE", checkable=True, tip="启停 UE 独立观察窗，跟随当前时间轴")
        self.button.toggled.connect(self._toggle)
        self.newConnection.connect(self._connect)
        self.peer = self.motion = self.pending = self.last = None
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.ProcessChannelMode.ForwardedChannels)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        # Closing TCP normally exits UE. Only our own child gets a fallback signal.
        self.grace = QTimer(self, singleShot=True, interval=3000)
        self.grace.timeout.connect(self.process.terminate)

    @property
    def running(self):
        return self.process.state() != QProcess.ProcessState.NotRunning

    def configure(self, world):
        """A different asset requires a new client and a fresh organ table."""
        if self.isListening() and world != self.panel.scene.get("world"):
            self.stop()
        self.motion = self.pending = self.last = None
        site = world.get("crop", {}).get("site")
        self.button.setVisible(site in SITES and world.get("quality") != "light")

    def _toggle(self, enabled):
        if not enabled:
            self.close()
            if self.peer:
                self.peer.disconnected.disconnect(self._lost)
                self.peer.disconnectFromHost()
                self.peer.deleteLater()
            self.peer = self.motion = self.pending = self.last = None
            self.button.setText("UE")
            if self.running:
                self.button.setEnabled(False)
                self.grace.start()
            return
        try:
            world = self.panel.scene["world"]
            self.site = world["crop"]["site"]
            self.asset = checked_asset(world, "hall")
            binary = os.getenv("VISUAL_SIM_UE")
            port = int(os.getenv("VISUAL_SIM_UE_PORT", "0"))
            if not 0 <= port <= 65535:
                raise ValueError("请指定 UE 可执行文件或有效回环端口")
            if not self.listen(QHostAddress.SpecialAddress.LocalHost, port):
                raise OSError(self.errorString())
            self.button.setText(f"UE 等待 {self.serverPort()}")
            if binary:
                data = Path(os.environ["VISUAL_SIM_UE_DATA"]).expanduser().resolve()
                if not data.is_dir():
                    raise ValueError(f"UE 资产目录不存在  {data}")
                args = [f"-StatePort={self.serverPort()}", f"-Farm={self.site}", f"-FarmData={data}"]
                if (data / self.site / "detail" / "scene.json").is_file():
                    args.extend(["-Detail", "-FarmProfile=Live"])
                self.process.start(str(Path(binary).expanduser().resolve()), args)
        except (KeyError, OSError, ValueError) as exc:
            self.stop(f"无法启动 UE 观察  {exc}")

    def stop(self, reason=""):
        """An external client only loses its observer stream. Never stop a station or flight."""
        self.button.setChecked(False)
        if reason:
            self.panel.warning.emit(reason)

    def _error(self, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.stop(f"UE 启动失败  {self.process.errorString()}")
            self._finished()

    def _finished(self, code=0):
        self.grace.stop()
        if self.button.isChecked():
            self.stop(f"UE 观察窗退出  {code}" if code else "")
        self.button.setEnabled(True)
        self.stopped.emit()

    def _connect(self):
        peer = self.nextPendingConnection()
        if self.peer:
            peer.abort()
            peer.deleteLater()
            return
        self.peer = peer
        peer.setReadBufferSize(1)  # One-way display feed. No commands are read.
        peer.disconnected.connect(self._lost)
        peer.bytesWritten.connect(self._flush)
        self.button.setText("UE 已连")
        self.present()

    def _lost(self):
        self.stop("UE 观察连接已断开，其他视图仍可使用。")

    def _flush(self):
        """Only coalesce complete display snapshots. Never truncate an in-flight TCP packet."""
        if self.peer and self.pending and not self.peer.bytesToWrite():
            packet, self.pending = self.pending, None
            if self.peer.write(packet) != len(packet):
                self.stop("UE 状态发送失败，其他视图仍可使用。")

    def present(self):
        """Reuse the 3D solver when active. In 2D, seek through the same source samples."""
        if not self.peer:
            return
        panel = self.panel
        try:
            if panel.world and not panel.dirty and panel.world.farm:
                self.motion = panel.world.farm.motion
            if self.motion is None:
                world = panel.scene["world"]
                self.motion = Motion(world, Rig(self.asset, world.get("origin", [0, 0, 0])))
            if panel.demo.isChecked():
                rows = panel.samples
            elif (record := panel.map.record) is not None:
                rows = record.streams.get("drive") or record.streams.get(record.pose_stream, [])
                self.motion.seek(rows, panel.map.t)
            elif panel.live_drive is not None:
                rows = panel.live_drive
                self.motion.seek(rows, panel.clock)
            else:
                rows = None
            if rows is None:
                if panel.pose is None:
                    return
                index, row = 0, {"t": 0.0, "pose": panel.pose}
            else:
                index = self.motion.index - 1
                if index < 0 or not rows[index].get("valid", True) or rows[index].get("pose") is None:
                    return
                row = rows[index]
            key = (id(rows), index, row["t"], tuple(row["pose"]))
            if key != self.last:
                self.pending = state_packet(self.site, index, row, self.motion)
                self.last = key
                self._flush()
        except (KeyError, OSError, RuntimeError, ValueError, TypeError) as exc:
            self.stop(f"UE 状态不可用  {exc}")
