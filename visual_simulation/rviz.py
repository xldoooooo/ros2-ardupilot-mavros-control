"""Optional read-only RViz2 view. Input is a recording directory, never a vehicle."""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

from .recording import ROOT, Recording

ROS = Path("/opt/ros/jazzy")
# RViz has its own graph, with no command tools or network path to any flight graph.
_BOOT = """
ip link set lo up
mount -t tmpfs -o mode=1777 tmpfs /dev/shm
source /opt/ros/jazzy/setup.bash
exec "$1" -m visual_simulation.rviz_display "$2" "$3" "$4"
"""


def view_config(scene, output):
    """Fit the initial camera to this scene without touching any existing RViz profile."""
    from .scene import line_paths

    xy = [(p["x"], p["y"]) for p in scene["waypoints"] + scene["tags"]]
    for line in line_paths(scene):
        xy.extend(line.tolist())
    axes = list(zip(*(xy or [(0.0, 0.0)])))
    x, y = [(min(a) + max(a)) * 0.5 for a in axes]
    span = max(max(a) - min(a) for a in axes)
    z = float(scene["ground_z"])
    source = Path(__file__).with_name("visual.rviz")
    cfg = yaml.safe_load(source.read_text())
    manager = cfg["Visualization Manager"]
    view = manager["Views"]["Current"]
    view["Focal Point"] = {"X": x, "Y": y, "Z": z + 0.65}
    view["Distance"] = max(5.0, (span + 2.0) * 1.12)
    grid = manager["Displays"][0]
    grid.update(Offset={"X": round(x), "Y": round(y), "Z": z - 0.004})
    grid["Plane Cell Count"] = max(12, round(span) + 6)
    output.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")


def launch(path, cursor=None):
    """Run a private ROS publisher and RViz viewer, preserving only display settings."""
    if not all((ROS / name).is_file() for name in ("bin/rviz2", "setup.bash")):
        raise RuntimeError("未安装 ROS Jazzy RViz2，三维视图不可用")
    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        raise RuntimeError("无图形会话，三维视图不可用")
    record = Recording(path)
    with tempfile.TemporaryDirectory(prefix="visual-rviz2-") as folder:
        config = Path(folder) / "visual.rviz"
        view_config(record.manifest["scene"], config)
        env = {
            k: os.environ[k]
            for k in ("DISPLAY", "WAYLAND_DISPLAY", "XDG_RUNTIME_DIR", "XAUTHORITY", "LIBGL_ALWAYS_SOFTWARE")
            if k in os.environ
        }
        env.setdefault("XAUTHORITY", str(Path.home() / ".Xauthority"))
        env.update(
            HOME=folder,
            PATH="/usr/local/bin:/usr/bin:/bin",
            LANG="C.UTF-8",
            ROS_DOMAIN_ID="231",
            ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
            QT_X11_NO_MITSHM="1",
        )
        child = subprocess.Popen(
            [
                "unshare",
                "--map-root-user",
                "--net",
                "--ipc",
                "--mount",
                "--pid",
                "--fork",
                "--kill-child",
                "--mount-proc",
                "--",
                "bash",
                "-ec",
                _BOOT,
                "view",
                sys.executable,
                str(record.path),
                str(Path(cursor).resolve()) if cursor else "",
                str(config),
            ],
            cwd=ROOT,
            env=env,
            start_new_session=True,
        )
        try:
            return child.wait()
        except KeyboardInterrupt:
            child.kill()
            child.wait()
            return 0
