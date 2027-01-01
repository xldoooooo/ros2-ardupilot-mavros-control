"""Shared loopback UE observer transport and native asset selection.

Only a complete display packet can replace an unsent one. The socket has
no command parser or connection to a research capture channel.
"""

import json

from PySide6.QtCore import QProcess, QTimer
from PySide6.QtNetwork import QAbstractSocket, QHostAddress, QTcpServer


def observer_data(data, site, layout_hash, *, world=None, recorded=None, native_only=False):
    """Validate the exact layer UE will load, including the old unversioned single aisle."""
    folder = data / site
    detail = folder / "detail/scene.json"
    native = folder / "scene.json"
    for path in ((native,) if native_only else (detail, native)):
        if not path.is_file():
            continue
        info = json.loads(path.read_text(encoding="utf-8-sig"))
        if (isinstance(info, dict) and info.get("farm", site) == site
                and info.get("layout_hash", f"legacy-{site}-v1") == (layout_hash or f"legacy-{site}-v1")):
            if layout_hash and world:
                from .multicam import check_native_geometry

                check_native_geometry(path.parent, info, world=world, recorded=recorded)
            return path == detail
    raise ValueError(f"{site} 观察数据缺失或布局版本不符，请按当前布局重新导出到 {data}")


class ObserverServer(QTcpServer):
    """One replaceable display peer and an optional owned UE process."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.peer = self.pending = None
        self.packets_written = 0
        self.newConnection.connect(self._connect)
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.ProcessChannelMode.ForwardedChannels)
        # Keep control descriptors out of the child even if a library made one inheritable.
        if hasattr(QProcess, "UnixProcessFlag"):
            self.process.setUnixProcessParameters(QProcess.UnixProcessFlag.CloseFileDescriptors)
        # Closing TCP normally exits UE. Only our own child gets a fallback signal.
        # Linux Vulkan cleanup can take tens of seconds after the final state.
        self.grace = QTimer(self, singleShot=True, interval=60000)
        self.grace.timeout.connect(self.process.terminate)

    @property
    def running(self):
        return self.process.state() != QProcess.ProcessState.NotRunning

    def open_stream(self, port=0):
        """Bind only IPv4 loopback. The HZ tunnel owns no additional port."""
        if not self.listen(QHostAddress.SpecialAddress.LocalHost, port):
            raise OSError(self.errorString())

    def close_stream(self):
        """Discard replaceable display work without waiting for the peer or its driver."""
        self.close()
        if self.peer:
            self.peer.disconnected.disconnect(self._lost)
            self.peer.abort()
            self.peer.deleteLater()
        self.peer = self.pending = None

    def _connect(self):
        peer = self.nextPendingConnection()
        if not peer:
            return
        if self.peer or not self.isListening():
            peer.abort()
            peer.deleteLater()
            return
        self.peer = peer
        self.packets_written = 0
        peer.setReadBufferSize(1)  # One-way display feed. No commands are read.
        peer.setSocketOption(QAbstractSocket.SocketOption.LowDelayOption, 1)
        peer.disconnected.connect(self._lost)
        peer.bytesWritten.connect(self._flush)
        self.joined()

    def _lost(self):
        if self.peer:
            self.peer.deleteLater()
        self.peer = self.pending = None
        self.disconnected()

    def _flush(self):
        """Only coalesce complete display snapshots. Never truncate an in-flight TCP packet."""
        if self.peer and self.pending and not self.peer.bytesToWrite():
            packet, self.pending = self.pending, None
            peer = self.peer
            if peer.write(packet) != len(packet):
                # A truncated TCP state cannot be repaired by the next frame.
                peer.abort()
                if self.peer is peer:
                    self._lost()
            else:
                self.packets_written += 1

    def joined(self):
        """Send the latest complete snapshot, including after a reconnect."""

    def disconnected(self):
        """Notify only the owning view."""
