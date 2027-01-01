"""Qt worker for the station's one-way digital twin. No ROS or flight client.
The sole inherited value channel is fd 0. UE receives a separate loopback stream.
"""

import json
import os
import socket
import subprocess
import sys
import time
import traceback
from contextlib import ExitStack
from datetime import UTC, datetime
from uuid import uuid4

from PySide6.QtCore import QCoreApplication, QProcess, Qt, QTimer

from ground_station_core.qt_ui.twin_link import MAX_MESSAGE

from ..ue.observer import ObserverServer
from ..ue.StrawberrySim.Source import storage_guard

# Up to three launches share one lease. Runs contain no research images or video.
RUN_BUDGET = 768_000_000
SNAPSHOT_LIMIT = 192_000_000  # Stop only the optional hardware recording at this size.
RETRIES = 2  # Bound retries after a driver failure or a broken HZ link.


def check_display():
    """Reject known unsupported setups without requiring a system diagnostic utility."""
    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        raise ValueError("没有本机图形桌面，可改用杭州只读观察")
    try:
        result = subprocess.run(["vulkaninfo", "--summary"], stdin=subprocess.DEVNULL,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=5,
                                text=True, errors="replace", check=False)
    except (OSError, subprocess.TimeoutExpired):
        return  # UE performs the authoritative device check.
    if result.returncode and "ERROR_INCOMPATIBLE_DRIVER" in result.stdout:
        raise ValueError("没有可用的 Vulkan 驱动，可改用杭州只读观察")
    devices = [line.split("=")[-1].strip() for line in result.stdout.splitlines() if "deviceType" in line]
    if devices and all(device == "PHYSICAL_DEVICE_TYPE_CPU" for device in devices):
        raise ValueError("Vulkan 仅检测到软件渲染，可改用杭州只读观察")


class Viewer(ObserverServer):
    """Own either one Linux Shipping child or the existing HZ loopback-only tunnel."""

    def __init__(self, channel, stack):
        super().__init__()
        self.channel, self.stack = channel, stack
        self.request = self.source = self.root = self.output = self.program = None
        self.remote = self.stopping = self.retrying = False
        self.attempt = self.last_written = 0
        self.last_report = self.rate_start = self.send_hz = 0.
        self.package = {}
        self.record = self.record_origin = None
        self.record_warning = ""
        self.process.setStandardInputFile(QProcess.nullDevice())
        self.process.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        self.process.finished.connect(self.finished)
        self.process.errorOccurred.connect(self.failed)
        self.grace.timeout.connect(lambda: QTimer.singleShot(4000, self.process.kill))
        # Offer slightly more states than the 35 Hz viewport consumes, to avoid
        # beating between two independently scheduled timers.
        self.timer = QTimer(self, interval=27, timerType=Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start()

    def reply(self, **fields):
        try:
            self.channel.send(json.dumps(fields, ensure_ascii=False, allow_nan=False).encode())
        except BlockingIOError:
            pass
        except OSError:
            self.stop()

    def stop(self, error=""):
        """EOF disconnects UE. Only our own subprocess can receive a fallback signal."""
        if self.stopping:
            return
        self.stopping = True
        self.timer.stop()
        if error:
            self.reply(error=error)
        self.close_stream()
        if self.running:
            if self.remote:
                self.process.terminate()
            self.grace.start(12000)
        else:
            QCoreApplication.quit()

    def failed(self, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.stop(f"观察程序启动失败 · {self.process.errorString()}")

    def finished(self, code, status):
        self.grace.stop()
        if self.stopping:
            QCoreApplication.quit()
            return
        self.close_stream()
        if not self.remote and not code and status == QProcess.ExitStatus.NormalExit:
            self.reply(closed=True)
            self.stop()
        elif self.attempt <= RETRIES:
            self.retrying = True
            self.report("重试", f"观察进程异常退出，准备第 {self.attempt} 次重连")
            QTimer.singleShot(1200 * self.attempt, self.retry)
        else:
            reason = "HZ 专线或观察隧道不可用" if self.remote else "请核对 UE 资源、Vulkan 驱动和显存"
            self.stop(f"{reason} · 退出码 {code} · {self.output}")

    def retry(self):
        if not self.stopping:
            self.retrying = False
            self.tick()

    def joined(self):
        self.last_report = 0.
        self.rate_start, self.last_written, self.send_hz = time.monotonic(), 0, 0.
        self.source.joined(self.rate_start)

    def disconnected(self):
        self.last_report = self.rate_start = self.send_hz = 0.

    def prepare(self):
        from .assets import HOME, package
        from .source import Source

        self.remote = self.request["remote"]
        if not self.remote:
            self.program, self.package = package()
            check_display()
        self.root = HOME / "runs" / (datetime.now(UTC).strftime("%Y%m%d-%H%M%SZ-") + uuid4().hex[:10])
        self.stack.enter_context(storage_guard.reserve([(self.root, RUN_BUDGET)]))
        self.root.mkdir(parents=True)
        self.source = Source(self.request)

    def launch(self):
        from ..ue.bridge import LOCAL_VIEWER_FLAGS, PORT

        self.open_stream(PORT if self.remote else 0)
        self.attempt += 1
        self.output = self.root / str(self.attempt)
        self.output.mkdir()
        self.process.setStandardOutputFile(str(self.output / "viewer.log"))
        if self.remote:
            self.process.start(sys.executable, ["-B", "-m", "visual_simulation.ue.hz", "--observer-only"])
            return
        assets = self.source.assets
        args = [*LOCAL_VIEWER_FLAGS, "-DigitalTwin", f"-StatePort={self.serverPort()}", f"-Farm={assets.site}",
                f"-Airframe={assets.model}", f"-FarmData={assets.data}", f"-TwinBodyData={assets.body}",
                f"-FarmOutput={self.output}", f"-UserDir={self.output / 'user'}", "-vulkan", "-windowed",
                "-ResX=1920", "-ResY=1080", "-ForceRes", "-unattended", "-nosound", "-nosplash", "-NoCrashDialog"]
        if self.source.mode in ("hardware", "sitl"):
            # An unrestricted UE startup can saturate the host for seconds before
            # the first viewport tick. Size only this observer's worker pool.
            args.append("-corelimit=1")
        if assets.sketch:
            args.append(f"-TwinSketch={assets.sketch}")
        elif self.source.shared_gpu:
            # Keep the 1080p HUD, reduce only the cost of the observer's 3D view.
            args.extend(["-TwinShared", "-Mega", "-LightDownsample=2", "-Scale=50", "-LowQueue",
                         "-WorldShadows", "-NoReflections"])
        else:
            args.extend(["-Mega", "-LightDownsample=1"])
        if os.getenv("VISUAL_SIM_TWIN_CHECK") == "1":
            args.append("-TwinCheck")
            if os.getenv("VISUAL_SIM_TWIN_COUNTER") == "1":
                args.append("-TwinCounter")
            if os.getenv("VISUAL_SIM_TWIN_NO_SHOTS") == "1":
                args.append("-TwinNoShots")
        self.process.start(str(self.program), args)

    def snapshot(self):
        """Record only explicit hardware projections. A full or failed file never blocks viewing."""
        req = self.request
        if req["source"] != "hardware" or not req["record"] or self.record_warning:
            return
        try:
            if self.record is None:
                self.record = self.stack.enter_context((self.root / "telemetry.jsonl").open("xb"))
                self.record_origin = req["now"]
            packet = {k: req[k] for k in ("session_id", "now", "telemetry", "route", "tags", "path",
                                           "obstacles", "cloud") if k in req}
            packet.update(t=req["now"] - self.record_origin, **self.source.binding)
            # Admit an entire UTF-8 row or stop before it, keeping the last file replayable.
            line = (json.dumps(packet, separators=(",", ":"), allow_nan=False, ensure_ascii=False) + "\n").encode()
            if self.record.tell() + len(line) > SNAPSHOT_LIMIT:
                self.record_warning = "快照达到容量上限，已停录"
                return
            self.record.write(line)
            self.record.flush()
        except OSError as exc:
            self.record_warning = f"快照写入失败，已停录 · {exc}"

    def report(self, label="", status=""):
        now = time.monotonic()
        if not label and now - self.last_report < .25:
            return
        self.last_report = now
        metrics = {}
        if self.output and not self.remote:
            path = self.output / "twin-status.json"
            if path.is_file():
                metrics = json.loads(path.read_text(encoding="utf-8-sig"))
                if time.time() - path.stat().st_mtime > 3:
                    metrics.update(stale=True, valid=False)
        if self.source:
            s = self.source
            if self.rate_start and now - self.rate_start >= 1:
                self.send_hz = (self.packets_written - self.last_written) / (now - self.rate_start)
                self.last_written, self.rate_start = self.packets_written, now
            metrics.update(output=str(self.output), send_hz=self.send_hz, age_s=s.age, cursor=s.cursor,
                           camera_ids=s.assets.identity["camera_ids"], rig_hash=s.assets.rig.rig_hash,
                           package=self.package.get("build", "HZ"), attempt=self.attempt,
                           registration=s.registration.metrics())
            if not label:
                if not self.peer or (not self.remote and not metrics.get("received_frames")):
                    label, status = ("等待", "HZ 隧道 · 等待杭州只读窗口") if self.remote else ("启动", "正在加载 UE 场景")
                elif metrics.get("stale"):
                    label, status = "停更", "UE 暂未更新，飞行页与科研采集独立运行"
                else:
                    label = "预览" if s.mode == "edit" else "回放" if s.replay else "在线" if s.valid else "失效"
                    status = f"{'HZ' if self.remote else '本机'} · {s.label}"
                    if s.age >= 0:
                        status += f" · 样本年龄 {s.age * 1e3:.0f} ms"
                    if s.replay:
                        status += f" · {s.cursor:.1f} / {s.replay.duration:.1f} s"
                    if s.registration.reason:
                        status += f" · {s.registration.reason}"
                    if self.record_warning:
                        label, status = "停录", self.record_warning
                    elif self.record and self.request["record"]:
                        status += f" · 保存至 {self.root.name}/telemetry.jsonl"
        self.reply(label=label, status=status, connected=bool(self.peer), metrics=metrics,
                   pid=0 if self.remote else self.process.processId())

    def tick(self):
        try:
            self.update_frame()
        except Exception as exc:  # noqa: BLE001 - isolate all optional asset/driver/recording failures.
            if self.root and self.root.is_dir():
                try:
                    (self.root / "error.log").write_text(traceback.format_exc())
                except OSError:
                    pass
            self.stop(str(exc) or type(exc).__name__)

    def update_frame(self):
        fresh = False
        while True:
            try:
                message = self.channel.recv(MAX_MESSAGE)
            except BlockingIOError:
                break
            except ConnectionResetError:
                message = b""
            if not message:
                self.stop()
                return
            self.request = json.loads(message)
            fresh = True
        if not self.request:
            return
        if not self.source:
            if self.request["source"] == "sitl" and not self.request["ready"]:
                if fresh:
                    self.report("等待", "等待隔离仿真就绪")
                return
            self.prepare()
            # Asset verification may take seconds. Start recording on the first
            # fresh projection after that work, not on an already expired sample.
            fresh = False
        if fresh:
            self.snapshot()
        if self.retrying:
            return
        if not self.source.catch_up():
            if time.monotonic() - self.last_report > .3:
                self.report("同步", "正在按源时序还原本轮物理状态")
            return
        if not self.isListening():
            self.launch()
        if self.peer:
            self.pending = self.source.packet(self.request, time.monotonic())
            self._flush()
        self.report()


def main():
    app = QCoreApplication(sys.argv)
    with socket.socket(fileno=0) as channel, ExitStack() as stack:
        channel.setblocking(False)
        viewer = Viewer(channel, stack)
        code = app.exec()
        viewer.close_stream()
        # An AF_UNIX close with unread requests can reset the peer before it receives
        # our final diagnostic. Send EOF, then drain until the station releases its end.
        try:
            channel.shutdown(socket.SHUT_WR)
            channel.settimeout(.5)
            end = time.monotonic() + 1
            while time.monotonic() < end and channel.recv(MAX_MESSAGE):
                pass
        except OSError:
            pass
        return code


if __name__ == "__main__":
    sys.exit(main())
