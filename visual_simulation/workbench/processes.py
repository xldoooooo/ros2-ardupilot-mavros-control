"""Manage our own CLI children and standalone UE explorer, without shell commands."""

from __future__ import annotations

import os
import signal
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml
from PySide6.QtCore import QProcess, QProcessEnvironment, Qt, Signal

from ..recording import write_json
from ..scene import save_scene
from .settings import PLATFORM, RUNS


def run_name():
    return datetime.now(timezone.utc).astimezone().strftime("%Y%m%d-%H%M%S-%f")


def explorer(scene, folder, *, freeze=False):
    """Launch only the UE exhibition menu. Never pass observation or sensor endpoints."""
    from ..layout import save_layout
    from ..ue.bridge import LOCAL_VIEWER_FLAGS

    program = os.getenv("VISUAL_SIM_UE_EXPLORE") or os.getenv("VISUAL_SIM_UE")
    if not program or not Path(program).is_file() or not os.access(program, os.X_OK):
        raise ValueError("请用 VISUAL_SIM_UE_EXPLORE 指定本机展示程序，或在 Windows 离线打开 Explore.cmd")
    args = ["-Explore", "-windowed", "-vulkan", "-NoSound", "-NoSplash", *LOCAL_VIEWER_FLAGS]
    if data := os.getenv("VISUAL_SIM_UE_EXPLORE_DATA"):
        if not Path(data).is_dir():
            raise ValueError("找不到 VISUAL_SIM_UE_EXPLORE_DATA 指定的展示数据")
        args.append(f"-FarmData={Path(data).resolve()}")
    if layout := scene.get("world", {}).get("layout"):
        path = Path(folder) / "layout.json"
        if freeze:
            save_layout(layout, path)
        args.append(f"-LayoutFile={path}")
    return str(Path(program).resolve()), args


def prepare_run(scene, camera, mode, options, seed, parent=None, *, flight=None):
    """Keep GUI drafts separate from both the archived record and field configuration."""
    base = (Path(parent or RUNS) / run_name()).resolve()
    base.mkdir(parents=True)
    if "layout" in scene.get("world", {}):
        # Editable L1 exports omit the mesh version. Hand the worker the checked scene.
        scene_file = base / "scene.json"
        write_json(scene_file, scene)
    else:
        scene_file = base / "scene.yaml"
        save_scene(scene, scene_file)
    inputs = {"experiment": options}
    if options["video"]["backend"] != "none":
        inputs["camera"] = camera
    for name, values in inputs.items():
        (base/f"{name}.yaml").write_text(
            yaml.safe_dump(values, allow_unicode=True, sort_keys=False), encoding="utf-8")
    output = base / "record"
    command = ["run", "--mode", mode]
    if flight:
        path, number, kind = (*flight, "ARM") if len(flight) == 2 else flight
        option = {"ARM": "--flight", "EV": "--segment"}[kind]
        command = ["from-log", str(path), option, str(number)]
    command.extend(["--scene", str(scene_file)])
    if "camera" in inputs:
        command.extend(["--camera", str(base / "camera.yaml")])
    return output, [*command, "--experiment", str(base / "experiment.yaml"), "--output", str(output),
                    "--seed", str(seed)]


class Child(QProcess):
    """Run the public experiment command without a shell, and never attach to external services."""

    message = Signal(str)
    ended = Signal(int)

    def __init__(self, parent):
        super().__init__(parent)
        self.setWorkingDirectory(str(PLATFORM.parent))
        self.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        self.readyReadStandardOutput.connect(self._read)
        self.finished.connect(self._finished)
        self.errorOccurred.connect(self._error)
        self.stopping = False
        self.last_line = ""

    @property
    def running(self):
        return self.state() != QProcess.ProcessState.NotRunning

    def launch(self, args, *, module="visual_simulation", executable=None):
        """Keep a headless batch independent of the workbench's display environment."""
        if self.running:
            raise RuntimeError("上一次进程仍在退出，请稍后再试")
        self.stopping = False
        self.last_line = ""
        self.explorer = executable is not None
        env = QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONUNBUFFERED", "1")
        if args[:1] == ["batch"]:
            env.remove("DISPLAY")
            env.remove("WAYLAND_DISPLAY")
        self.setProcessEnvironment(env)
        if executable:
            self.start(executable, args)
        else:
            self.start(sys.executable, ["-m", module, *args])

    def stop(self):
        """Let the CLI land its local model and reclaim its own children on SIGINT."""
        if not self.running or self.stopping:
            return
        self.stopping = True
        pid = self.processId()
        if pid > 0 and self.explorer:
            self.terminate()
        elif pid > 0:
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
