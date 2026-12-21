"""Manage only our own CLI children. Display controls have no access to flight commands."""

from __future__ import annotations

import os
import signal
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml
from PySide6.QtCore import QProcess, QProcessEnvironment, Qt, Signal

from ..scene import save_scene
from .settings import PLATFORM, RUNS


def run_name():
    return datetime.now(timezone.utc).astimezone().strftime("%Y%m%d-%H%M%S-%f")


def prepare_run(scene, camera, mode, options, seed, parent=None, *, flight=None):
    """Keep GUI drafts separate from both the archived record and field configuration."""
    base = (Path(parent or RUNS) / run_name()).resolve()
    base.mkdir(parents=True)
    save_scene(scene, base/"scene.yaml")
    for name, values in (("camera", camera), ("experiment", options)):
        (base/f"{name}.yaml").write_text(
            yaml.safe_dump(values, allow_unicode=True, sort_keys=False), encoding="utf-8")
    output = base / "record"
    command = ["run", "--mode", mode]
    if flight:
        path, number = flight
        command = ["from-log", str(path), "--flight", str(number)]
    return output, [
        *command, "--scene", str(base/"scene.yaml"), "--camera", str(base/"camera.yaml"),
        "--experiment", str(base/"experiment.yaml"), "--output", str(output), "--seed", str(seed),
    ]


class Child(QProcess):
    """Run the public experiment command without a shell, and never attach to external services."""

    message = Signal(str)
    ended = Signal(int)

    def __init__(self, parent):
        super().__init__(parent)
        self.setWorkingDirectory(str(PLATFORM.parent))
        env = QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONUNBUFFERED", "1")
        self.setProcessEnvironment(env)
        self.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        self.readyReadStandardOutput.connect(self._read)
        self.finished.connect(self._finished)
        self.errorOccurred.connect(self._error)
        self.stopping = False
        self.last_line = ""

    @property
    def running(self):
        return self.state() != QProcess.ProcessState.NotRunning

    def launch(self, args):
        if self.running:
            raise RuntimeError("上一次进程仍在退出，请稍后再试")
        self.stopping = False
        self.last_line = ""
        self.start(sys.executable, ["-m", "visual_simulation", *args])

    def stop(self):
        """Let the CLI land its local model and reclaim its own children on SIGINT."""
        if not self.running or self.stopping:
            return
        self.stopping = True
        pid = self.processId()
        if pid > 0:
            try:
                os.kill(pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        else:
            # A stop can arrive between QProcess.start() and the started signal.
            self.stopping = False
            self.started.connect(self.stop, Qt.ConnectionType.SingleShotConnection)

    def _read(self):
        chunk = bytes(self.readAllStandardOutput()).decode("utf-8", "replace").strip()
        if chunk:
            self.last_line = chunk.splitlines()[-1]
            self.message.emit(chunk)

    def _error(self, error):
        if error == QProcess.ProcessError.FailedToStart:
            self.last_line = self.errorString()
            self.message.emit(self.last_line)
            self.ended.emit(-1)

    def _finished(self, code, _status):
        self._read()
        self.ended.emit(code)
