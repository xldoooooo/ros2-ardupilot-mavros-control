"""Opt-in Unreal window. Publish the observer cursor without accepting simulator commands."""

import json
import os
from bisect import bisect_right
from operator import itemgetter
from pathlib import Path
from uuid import uuid4

from PySide6.QtCore import QProcess, QTimer, Signal
from PySide6.QtNetwork import QHostAddress, QTcpServer

from ..factory import checked_asset
from ..factory.rig import Motion, Rig
from ..ue.bridge import (
    LOCAL_VIEWER_FLAGS,
    PORT,
    SITES,
    observed_pose,
    observer_identity,
    state_packet,
)
from .ui import button, combo

# Retire only this notice on reconnect, leaving newer recording errors visible.
RECONNECT_NOTICE = "UE 观察已断开。请在原端口重连，工作台与仿真继续运行。"


def observer_data(data, site, layout_hash, *, world=None, recorded=None):
    """Validate the exact layer UE will load, including the old unversioned single aisle."""
    folder = data / site
    detail = folder / "detail/scene.json"
    native = folder / "scene.json"
    for path in (detail, native):
        if not path.is_file():
            continue
        info = json.loads(path.read_text(encoding="utf-8-sig"))
        if (isinstance(info, dict) and info.get("farm", site) == site
                and info.get("layout_hash", f"legacy-{site}-v1") == (layout_hash or f"legacy-{site}-v1")):
            if layout_hash and world:
                from ..ue.multicam import check_native_geometry

                check_native_geometry(path.parent, info, world=world, recorded=recorded)
            return path == detail
    raise ValueError(f"{site} 观察数据缺失或布局版本不符，请按当前布局重新导出到 {data}")


class UnrealPreview(QTcpServer):
    """A single observer on loopback, optionally started and stopped with this workbench."""

    stopped = Signal()
    clear_warning = Signal(str)

    def __init__(self, panel):
        super().__init__(panel)
        self.panel = panel
        self.target = combo([], tip="只切换观察窗，不修改科研成像。HZ 使用独立的 --observer-only 隧道。")
        self.target.addItem("本机观察", "local")
        self.target.addItem("HZ 观察", "hz")
        # Keep the previous custom loopback entry (including dynamic port 0).
        port = os.getenv("VISUAL_SIM_UE_PORT")
        if port and port != str(PORT):
            self.target.addItem("外部回环", "external")
        if not os.getenv("VISUAL_SIM_UE"):
            self.target.setCurrentIndex(self.target.count() - 1)
        self.target.currentIndexChanged.connect(lambda: self.stop())
        self.button = button("UE 重绘", checkable=True, tip="启停只读 UE 重绘，跟随当前时间轴，不采集原片")
        self.button.toggled.connect(self._toggle)
        self.newConnection.connect(self._connect)
        self.peer = self.motion = self.pending = self.last = None
        self.session = uuid4().hex
        self.identity = {}
        self.transport = None
        self.options = {}
        self.preview_rig = self.preview_rows = None
        self.live_pause = False
        self.live_rig = []
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.ProcessChannelMode.ForwardedChannels)
        self.process.finished.connect(self._finished)
        self.process.errorOccurred.connect(self._error)
        # Closing TCP normally exits UE. Only our own child gets a fallback signal.
        # Linux Vulkan cleanup can take tens of seconds after the final state.
        self.grace = QTimer(self, singleShot=True, interval=60000)
        self.grace.timeout.connect(self.process.terminate)

    @property
    def running(self):
        return self.process.state() != QProcess.ProcessState.NotRunning

    def configure(self, world):
        """A different asset requires a new client and a fresh organ table."""
        if self.panel.scene is None or world != self.panel.scene.get("world", {}):
            if self.isListening():
                self.stop("场地或布局已更改，请核对 UE 数据后重新连接。")
            self.session = uuid4().hex
            self.motion = self.pending = self.last = None
        site = world.get("crop", {}).get("site")
        visible = site in SITES and world.get("quality") != "light"
        self.target.setVisible(visible)
        self.button.setVisible(visible)

    def bind(self, options, session=None, *, identity=None):
        """A new recording keeps its own clock and rig even if the survey is unchanged."""
        self.options = options
        self.identity = identity or {}
        self.session = session or uuid4().hex
        self.live_rig.clear()
        self.pending = self.last = self.motion = None
        if self.isListening():
            try:
                self._prepare()
            except (ImportError, KeyError, OSError, TypeError, ValueError) as exc:
                self.stop(f"无法重绘该航次  {exc}")

    def _prepare(self):
        """Resolve viewer assets only on explicit activation or when the source changes."""
        self.binding = observer_identity(self.panel.scene["world"], self.asset, self.identity)
        self.preview_rig = self.preview_rows = None
        if rig := self.options.get("camera_rig"):
            from ..camera_rig import CameraRig

            self.preview_rig = CameraRig(rig, self.options.get("sensors", "all"))
            if self.binding.setdefault("rig_hash", self.preview_rig.rig_hash) != self.preview_rig.rig_hash:
                raise ValueError("用于重绘的装配与航次不符")
            self.binding["camera_ids"] = list(self.preview_rig.cameras)
        else:
            self.binding["camera_ids"] = ["down", "gimbal"] if self.options.get("inspection") else ["down"]

    def _context(self, source, t):
        """Observer metadata identifies the displayed source without opening a command path."""
        playing = source == "replay" and self.transport.timer.isActive()
        paused = source == "edit" or (source == "sitl" and self.live_pause) or (source == "replay" and not playing)
        speed = float(self.transport.speed.currentText()[:-1]) if playing else float(not paused)
        record = self.panel.map.record
        # The workbench may attach before SITL publishes its capture session.
        pipeline = record.manifest.get("rig_pipeline", {}) if record else {}
        session = pipeline.get("session_id")
        if session and session != self.binding.get("session_id"):
            if "session_id" in self.binding:
                raise ValueError("观察期间采集会话已改变，请重新打开记录")
            from ..replay import check_recording

            self.identity = check_recording(record.path, record.manifest)
            self._prepare()
        metadata = {**self.binding, "session_id": self.binding.get("session_id", self.session),
                    "source": source, "paused": paused, "playback_speed": speed}
        joints = self.live_rig
        i = bisect_right(joints, t, key=itemgetter("t")) - 1
        if i >= 0 and joints[i].get("gimbals"):
            metadata["gimbals"] = joints[i]["gimbals"]
            if "source_s" in joints[i]:
                metadata["gimbal_source_s"] = joints[i]["source_s"]
        return metadata

    def _joints(self, rows, index, pose):
        """Integrate skipped demonstration ticks. An editor pose is an independent preview."""
        rig = self.preview_rig
        if rows is None:
            rig.reset()
            self.preview_rows = None
            rig.poses(pose, allow_missing=True)
        else:
            if rows is not self.preview_rows or index < self.preview_index:
                rig.reset()
                self.preview_rows = rows
                self.preview_index = -1
            for i in range(self.preview_index + 1, index + 1):
                rig.poses(rows[i]["pose"], rows[i]["t"], allow_missing=True)
            self.preview_index = index
        return rig.gimbals

    def _toggle(self, enabled):
        """Only the local observer owns a UE child. The HZ target serves the state tunnel alone."""
        if not enabled:
            self.clear_warning.emit(RECONNECT_NOTICE)
            self.close()
            if self.peer:
                self.peer.disconnected.disconnect(self._lost)
                self.peer.disconnectFromHost()
                self.peer.deleteLater()
            self.peer = self.motion = self.pending = self.last = None
            self.preview_rig = self.preview_rows = None
            self.button.setText("UE 重绘")
            if self.running:
                self.button.setEnabled(False)
                self.grace.start()
            return
        try:
            world = self.panel.scene["world"]
            self.site = world["crop"]["site"]
            target = self.target.currentData()
            if target == "local" and not (os.getenv("VISUAL_SIM_UE") and os.getenv("VISUAL_SIM_UE_DATA")):
                raise ValueError("本机观察需配置 VISUAL_SIM_UE 和 VISUAL_SIM_UE_DATA，可单独选择 HZ 观察")
            # The local process never competes with a surviving HZ tunnel for the same socket.
            port = PORT if target == "hz" else 0
            if target == "external":
                port = int(os.environ["VISUAL_SIM_UE_PORT"])
            if not 0 <= port <= 65535 or port == 18786:
                raise ValueError("请指定 UE 可执行文件或有效回环端口")
            self.asset = checked_asset(world, "hall")
            self._prepare()
            if not self.listen(QHostAddress.SpecialAddress.LocalHost, port):
                raise OSError(self.errorString())
            self.button.setText(f"UE 等待 {self.serverPort()}")
            if target == "local":
                binary = os.environ["VISUAL_SIM_UE"]
                data = Path(os.environ["VISUAL_SIM_UE_DATA"]).expanduser().resolve()
                if not data.is_dir():
                    raise ValueError(f"UE 资产目录不存在  {data}")
                args = [*LOCAL_VIEWER_FLAGS, f"-StatePort={self.serverPort()}", f"-Farm={self.site}",
                        f"-FarmData={data}"]
                if observer_data(data, self.site, self.panel.scene.get("layout_hash"), world=world,
                                 recorded=self.identity or None):
                    args.extend(["-Detail", "-FarmProfile=Live"])
                elif self.panel.scene.get("layout_hash"):
                    # Full halls otherwise render every rack light on every observation.
                    # Use the native 04 lighting grid without changing camera resolution.
                    args.extend(["-Mega", "-LightDownsample=1"])
                self.process.start(str(Path(binary).expanduser().resolve()), args)
        except (ImportError, KeyError, OSError, ValueError, TypeError, RuntimeError) as exc:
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
        elif code:
            self.panel.warning.emit(f"UE 观察窗收尾异常，退出码 {code}。请核查最后一批观察帧。")
        self.button.setEnabled(True)
        self.stopped.emit()

    def _connect(self):
        peer = self.nextPendingConnection()
        if not peer:
            return
        if self.peer or not self.isListening():
            peer.abort()
            peer.deleteLater()
            return
        self.peer = peer
        peer.setReadBufferSize(1)  # One-way display feed. No commands are read.
        peer.disconnected.connect(self._lost)
        peer.bytesWritten.connect(self._flush)
        self.button.setText("UE 已连")
        self.clear_warning.emit(RECONNECT_NOTICE)
        self.present()

    def _lost(self):
        if self.peer:
            self.peer.deleteLater()
        self.peer = self.pending = self.last = None
        if self.running:
            self.stop("UE 观察连接已断开，其他视图仍可使用。")
        elif self.isListening():
            self.button.setText(f"UE 待重连 {self.serverPort()}")
            self.panel.warning.emit(RECONNECT_NOTICE)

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
            record = panel.map.record
            if panel.demo.isChecked():
                rows = panel.samples
                source = "demo"
                self.motion.seek(rows, panel.clock)
            elif record is not None:
                rows = record.streams.get("drive") or record.streams.get(record.pose_stream, [])
                source = "sitl" if self.transport.is_live and self.transport.freeze.isChecked() else "replay"
                self.motion.seek(rows, panel.map.t)
            elif panel.live_drive is not None:
                rows = panel.live_drive
                source = "sitl"
                self.motion.seek(rows, panel.clock)
            else:
                source = "edit"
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
            context = self._context(source, row["t"])
            if record is not None:
                row = observed_pose(record, row, panel.map.t, context)
            if source in ("edit", "demo") and self.preview_rig:
                context["gimbals"] = self._joints(rows, index, row["pose"])
                context["gimbal_source_s"] = row.get("source_s", row["t"])
            key = (source, id(rows), index, row["t"], tuple(row["pose"]), context)
            if key != self.last:
                if not self.last or source != self.last[0]:
                    kind = {"edit": "编辑", "demo": "演示", "sitl": "实时", "replay": "回放"}[source]
                    self.button.setText(f"UE {kind}重绘")
                self.pending = state_packet(self.site, index, row, self.motion, observer=context)
                self.last = key
                self._flush()
        except (ImportError, KeyError, OSError, RuntimeError, ValueError, TypeError) as exc:
            self.stop(f"UE 状态不可用  {exc}")
