"""用真实 ROS launch 和临时节点验证旧版 RViz 预览的独立生命周期。"""

from contextlib import ExitStack
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import pytest

from ground_station_core.config import PROJECT_ROOT, SIMULATION_DOMAIN_ID, SIMULATION_DISCOVERY_RANGE
from ground_station_core.environment import EnvironmentInitializer
from ground_station_core.event_log import EventLog


@pytest.mark.integration
def test_closing_rviz_releases_preview_and_allows_reopen(tmp_path: Path, monkeypatch) -> None:
    """只关闭窗口，预览 launch 应回收其余节点，主会话保持原进程。"""
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (tmp_path / "share/guided_sim").symlink_to(PROJECT_ROOT / "src/guided_sim")
    markers = {}
    for package, name in (
        ("robot_state_publisher", "robot_state_publisher"),
        ("guided_sim", "pose_to_tf.py"),
        ("guided_sim", "avoidance_preview.py"),
        ("rviz2", "rviz2"),
    ):
        (index / package).touch()
        peer = tmp_path / "lib" / package / name
        peer.parent.mkdir(parents=True, exist_ok=True)
        markers[name] = Path(f"{peer}.ready")
        peer.write_text("""#!/usr/bin/env python3
from pathlib import Path
import signal, sys, time
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
ready = Path(__file__ + '.ready')
ready.touch()
try:
    while ready.exists():
        time.sleep(.02)
finally:
    ready.unlink(missing_ok=True)
""")
        peer.chmod(0o700)

    # 只允许解析临时包，避免加载真实 RViz、设备或其他工作区的安装版本。
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr("ground_station_core.environment.ros_setup_files", lambda: ())
    ros = SimpleNamespace(ready=True, domain_id=SIMULATION_DOMAIN_ID,
                          discovery_range=SIMULATION_DISCOVERY_RANGE, event_log=EventLog())
    environment = EnvironmentInitializer(ros)
    supervisor = environment.supervisor

    def open_preview():
        """等待四个替身均就绪，避免只验证 launch 进程存活。"""
        environment.ensure_waypoint_preview("simulation")
        preview = supervisor.get("rviz")
        deadline = time.monotonic() + 5
        while preview.running and time.monotonic() < deadline:
            if all(path.exists() for path in markers.values()):
                return preview
            time.sleep(.02)
        pytest.fail(preview.log_path.read_text())

    with ExitStack() as cleanup:
        main = supervisor.start("main_probe", [sys.executable, "-c", "import time; time.sleep(60)"])
        cleanup.callback(supervisor.terminate, "main_probe")
        cleanup.callback(supervisor.terminate, "rviz")
        first = open_preview()
        assert open_preview() is first
        markers["rviz2"].unlink()
        assert first.process.wait(timeout=10) == 0
        assert not any(path.exists() for path in markers.values())
        assert open_preview() is not first
        assert main.running and supervisor.get("main_probe") is main
