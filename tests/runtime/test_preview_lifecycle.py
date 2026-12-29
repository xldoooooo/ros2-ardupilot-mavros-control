"""用真实 ROS launch 和临时节点验证独立 guided_sim 预览工具的生命周期。"""

from contextlib import ExitStack
from pathlib import Path
import sys
import time

import pytest

from ground_station_core.config import PROJECT_ROOT, SIMULATION_DOMAIN_ID
from ground_station_core.process_manager import ProcessSupervisor
from ground_station_core.ros_controller import VEHICLE_POSE_TOPIC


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
import os, signal, sys, time
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
ready = Path(__file__ + '.ready')
try:
    # Capture the launch file's real parameter forwarding without creating a ROS participant.
    params = [Path(sys.argv[i + 1]).read_text() for i, arg in enumerate(sys.argv) if arg == '--params-file']
    ready.write_text(os.environ['ROS_DOMAIN_ID'] + ' ' + os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']
                     + ' ' + str(params))
    while ready.exists():
        time.sleep(.02)
finally:
    if Path(__file__).name == 'pose_to_tf.py':
        ready.with_suffix('.closing').touch()
        while ready.with_suffix('.hold').exists():
            time.sleep(.02)
    ready.unlink(missing_ok=True)
""")
        peer.chmod(0o700)

    # 只允许解析临时包，避免加载真实 RViz、设备或其他工作区的安装版本。
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr("ground_station_core.process_manager.LOG_DIRECTORY", tmp_path / "logs")
    supervisor = ProcessSupervisor()
    window_node = "__node:=ground_station_waypoint_preview_rviz"
    command = ("nice", "-n", "5", "ros2", "launch", "guided_sim", "visualize.launch.py")
    # 两种位姿话题都只测试参数传递，使用同一私有仿真域。
    transport = {"ROS_DOMAIN_ID": str(SIMULATION_DOMAIN_ID),
                 "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}

    def open_preview(pose_topic):
        """等待四个替身均就绪，避免只验证 launch 进程存活。"""
        preview = supervisor.start("rviz", (*command, f"pose_topic:={pose_topic}"),
                                   extra_environment=transport)
        deadline = time.monotonic() + 5
        while preview.running and time.monotonic() < deadline:
            if all(path.exists() and path.stat().st_size for path in markers.values()):
                assert preview.has_child_argument(window_node)
                assert all(path.read_text().startswith(f"{SIMULATION_DOMAIN_ID} LOCALHOST ")
                           for path in markers.values())
                assert pose_topic in markers["pose_to_tf.py"].read_text()
                return preview
            time.sleep(.02)
        pytest.fail(preview.log_path.read_text())

    with ExitStack() as cleanup:
        main = supervisor.start("main_probe", [sys.executable, "-c", "import time; time.sleep(60)"])
        cleanup.callback(supervisor.terminate, "main_probe")
        cleanup.callback(supervisor.terminate, "rviz")
        first = open_preview("/mavros/local_position/pose")
        with pytest.raises(RuntimeError, match="已在运行"):
            open_preview("/mavros/local_position/pose")
        assert supervisor.get("rviz") is first
        # 阻住一个辅助节点收尾，区分仍有窗口和只剩启动器的两个时刻。
        hold = markers["pose_to_tf.py"].with_suffix(".hold")
        hold.touch()
        cleanup.callback(hold.unlink, missing_ok=True)
        markers["rviz2"].unlink()
        closing = hold.with_suffix(".closing")
        deadline = time.monotonic() + 5
        while not closing.exists() and first.running and time.monotonic() < deadline:
            time.sleep(.02)
        assert closing.exists() and first.running and not first.has_child_argument(window_node)
        with pytest.raises(RuntimeError, match="已在运行"):
            open_preview(VEHICLE_POSE_TOPIC)
        hold.unlink()
        assert first.process.wait(timeout=10) == 0
        assert not any(path.exists() for path in markers.values())
        reopened = open_preview(VEHICLE_POSE_TOPIC)
        assert reopened is not first
        markers["rviz2"].unlink()
        assert reopened.process.wait(timeout=10) == 0
        assert not any(path.exists() for path in markers.values())
        assert main.running and supervisor.get("main_probe") is main
