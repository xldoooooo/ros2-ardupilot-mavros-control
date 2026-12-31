"""未手动 source 工作空间时的地面站入口自动引导回归测试。"""

from __future__ import annotations

import os
import signal
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import ground_station
from ground_station_core import bootstrap
import ground_station_core.config as project_config
from ground_station_core.config import PROJECT_ROOT
from ground_station_core.qt_ui.application import _install_termination_signal_handlers, _TERMINATION_SIGNALS


def test_terminal_signals_are_forwarded_and_handlers_are_restored() -> None:
    """终端关闭、Ctrl+C 与 TERM 必须进入 GUI 生命周期而非直接杀死进程。"""
    received: list[str] = []
    original = {
        signum: signal.getsignal(signum)
        for signum in _TERMINATION_SIGNALS
    }
    restore = _install_termination_signal_handlers(received.append)
    try:
        for signum in original:
            handler = signal.getsignal(signum)
            assert callable(handler)
            handler(signum, None)
    finally:
        restore()

    assert received == ["SIGHUP", "SIGINT", "SIGQUIT", "SIGTERM"]
    assert all(signal.getsignal(signum) == value for signum, value in original.items())


@pytest.mark.integration
def test_direct_launcher_bootstraps_workspace_from_clean_environment() -> None:
    """用户直接运行 ground_station.py 时应自动找到生成的接口包。"""
    clean_environment = {
        "HOME": os.environ["HOME"],
        "PATH": os.environ["PATH"],
        "LANG": os.environ.get("LANG", "C.UTF-8"),
        "ROS_DOMAIN_ID": "231",
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    }
    completed = subprocess.run(
        [
            sys.executable,
            str(PROJECT_ROOT / "ground_station.py"),
            "--check-environment",
        ],
        cwd=PROJECT_ROOT,
        env=clean_environment,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=20.0,
        check=False,
    )

    assert completed.returncode == 0, completed.stdout
    assert "workspace environment OK" in completed.stdout
    assert "No module named 'guided_interfaces'" not in completed.stdout


def test_retired_cleanup_argument_cannot_reopen_the_station(monkeypatch) -> None:
    """升级前的启动壳退出时不得重新开窗、加载 ROS 或扫描本机进程。"""
    monkeypatch.setattr(sys, "argv", ["ground_station.py", "--cleanup-local-processes"])
    monkeypatch.setattr(ground_station, "ensure_workspace_environment", lambda _: pytest.fail("loaded workspace"))
    monkeypatch.setattr(ground_station, "_configure_wayland_window_decorations", lambda: pytest.fail("created GUI"))
    ground_station.main()


def test_environment_check_forces_local_simulation_domain(monkeypatch) -> None:
    """从现场域启动诊断也必须在本机仿真域创建只读客户端。"""
    monkeypatch.setenv("ROS_DOMAIN_ID", "37")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    monkeypatch.setattr(sys, "argv", ["ground_station.py", "--check-environment"])
    monkeypatch.setattr(ground_station, "ensure_workspace_environment", lambda _: None)
    messages = SimpleNamespace()
    monkeypatch.setitem(sys.modules, "guided_interfaces", SimpleNamespace(msg=messages))
    monkeypatch.setitem(sys.modules, "guided_interfaces.msg", messages)
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace())
    controller = Mock(ready=True)
    monkeypatch.setitem(sys.modules, "ground_station_core.ros_controller",
                        SimpleNamespace(GroundStationRosController=lambda **kwargs: controller))
    ground_station.main()
    controller.start.assert_called_once_with(timeout=5.0, domain_id=231, discovery_range="LOCALHOST")
    controller.enable_control.assert_not_called()
    controller.stop.assert_called_once_with()


def test_missing_workspace_points_to_ground_setup(monkeypatch, tmp_path) -> None:
    """修复提示复用宿主构建入口，避免递归发现隔离副本。"""
    monkeypatch.setattr(bootstrap, "_interfaces_available", lambda: False)
    monkeypatch.setattr(bootstrap, "INSTALL_SETUP", tmp_path / "missing.bash")
    with pytest.raises(bootstrap.WorkspaceBootstrapError, match="bash scripts/ground/setup_ground_station.sh"):
        bootstrap.ensure_workspace_environment()


def test_python_runtime_selects_an_installed_humble_underlay(monkeypatch, tmp_path) -> None:
    """未预先 source 时，22.04 部署可由安装根目录自动选择 Humble。"""
    ros_root = tmp_path / "ros"
    setup = ros_root / "humble" / "setup.bash"
    setup.parent.mkdir(parents=True)
    setup.touch()
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    monkeypatch.setenv("ROS_INSTALL_ROOT", str(ros_root))

    assert project_config.detect_ros_distro() == "humble"
    assert project_config.ros_setup_file() == setup
