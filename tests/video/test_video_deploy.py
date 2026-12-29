"""独立视频服务的安装、依赖与生命周期边界。"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from tests.support.stack_processes import stop_stack

# Deployment checks do not require the ground station Python package.
PROJECT_ROOT = Path(__file__).resolve().parents[2]


INTEGRATED_START = PROJECT_ROOT / "scripts/onboard/start_onboard_control.sh"


VIDEO_LAUNCHER = PROJECT_ROOT / "scripts/onboard/start_onboard_video.sh"


VIDEO_STOPPER = PROJECT_ROOT / "scripts/onboard/stop_onboard_video.sh"


VIDEO_INSTALLER = (
    PROJECT_ROOT / "video_service" / "deploy" / "install_onboard_video_service.sh"
)


VIDEO_SERVICE_UNIT = (
    PROJECT_ROOT / "system" / "systemd" / "video-service.service"
)


REMOVED_BUNDLED_MEDIAMTX = (
    PROJECT_ROOT / "video_service" / "bin" / "mediamtx" / "mediamtx"
)


@pytest.mark.parametrize("entry", ["camera_service", "ground_media", "ground_relay"])
def test_video_cli_outside_checkout_and_legacy_module(tmp_path, entry):
    """独立脚本、视频目录裸模块和项目包模块都能在各自进程解析参数。"""
    video = PROJECT_ROOT / "video_service"
    for cwd, args in (
        (tmp_path, [video / f"{entry}.py"]),
        (video, ["-m", entry]),
        (PROJECT_ROOT, ["-m", f"video_service.{entry}"]),
    ):
        result = subprocess.run(
            [sys.executable, *args, "--help"], cwd=cwd, capture_output=True, text=True, timeout=15,
        )
        assert result.returncode == 0, result.stderr
        assert "--help" in result.stdout


@pytest.mark.parametrize("bare", [False, True], ids=["script", "bare"])
def test_ground_config_belongs_to_the_launched_checkout(tmp_path, bare):
    """另一份源码已在 PYTHONPATH 前面时，配置仍相对本次启动的工程查找。"""
    video = PROJECT_ROOT / "video_service"
    older = tmp_path / "previous"
    (older / "video_service").mkdir(parents=True)
    shutil.copyfile(video / "relay_config.py", older / "video_service" / "relay_config.py")
    missing = "nonexistent-ground-fixture.json"
    assert not (PROJECT_ROOT / missing).exists()
    args = ["-m", "ground_media"] if bare else [video / "ground_media.py"]
    result = subprocess.run(
        [sys.executable, *args, "--config", missing], cwd=video if bare else tmp_path,
        env=dict(os.environ, PYTHONPATH=os.pathsep.join((str(older), str(PROJECT_ROOT)))),
        capture_output=True, text=True, timeout=15,
    )
    assert result.returncode != 0 and "FileNotFoundError" in result.stderr
    assert str(PROJECT_ROOT / missing) in result.stderr


@pytest.mark.parametrize("entry", [
    "camera_panel", "camera_service", "ground_media", "ground_relay", "camera_app.config", "onboard_video_node",
])
def test_video_entry_import_order_without_starting_services(tmp_path, entry):
    """只运行入口的导入部分。显式脚本和裸模块优先本树，包导入保留调用方顺序。"""
    video = PROJECT_ROOT / "video_service"
    older = tmp_path / "previous"
    camera = older / "video_service" / "camera_app"
    camera.mkdir(parents=True)
    for path in (camera / "__init__.py", older / "project_configuration.py"):
        path.write_text("raise AssertionError('imported from previous checkout')\n")
    search = [str(older), str(PROJECT_ROOT), os.environ.get("PYTHONPATH", "")]
    environment = dict(os.environ, PYTHONPATH=os.pathsep.join(filter(None, search)))
    probe = """
import importlib, runpy, sys
mode, name, root = sys.argv[1:]
prior = sys.path.copy()
if mode == 'package':
    importlib.import_module('video_service.' + name)
    assert sys.path == prior, sys.path
else:
    if mode == 'script':
        runpy.run_path(name)
    else:
        runpy.run_module(name)
    assert sys.path[0] == root and sys.path.count(root) == prior.count(root), sys.path
"""
    script = video.joinpath(*entry.split(".")).with_suffix(".py")
    for mode, name, cwd in (("script", script, tmp_path), ("bare", entry, video), ("package", entry, PROJECT_ROOT)):
        result = subprocess.run(
            [sys.executable, "-c", probe, mode, name, PROJECT_ROOT], cwd=cwd,
            env=environment, capture_output=True, text=True, timeout=15,
        )
        assert result.returncode == 0, (mode, result.stderr)


def test_video_service_installer_is_one_command_and_preserves_isolation() -> None:
    """一键安装器应收拢系统配置，同时不得管理飞控 unit。"""
    assert os.access(VIDEO_INSTALLER, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(VIDEO_INSTALLER)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    help_result = subprocess.run(
        [str(VIDEO_INSTALLER), "--help"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert help_result.returncode == 0, help_result.stderr
    assert "enable and start" in help_result.stdout
    assert "--install-only" in help_result.stdout

    installer = VIDEO_INSTALLER.read_text(encoding="utf-8")
    for required in (
        "load_onboard_settings().mediamtx_binary",
        "project_config_load",
        "system/systemd/video-service.service",
        "ardupilot-media/cache/images",
        "systemctl enable --now",
    ):
        assert required in installer
    assert "ros2-ardupilot-onboard.service" not in installer
    assert "apt-get" not in installer
    assert "github.com/bluenviron" not in installer
    assert "/etc/ros2-ardupilot" not in installer


def test_mediamtx_is_a_system_dependency_not_a_repository_binary() -> None:
    """架构相关大文件不得回到 Git，默认路径必须指向系统安装。"""
    assert not REMOVED_BUNDLED_MEDIAMTX.exists()
    config_source = (
        PROJECT_ROOT / "video_service" / "camera_app" / "config.py"
    ).read_text(encoding="utf-8")
    onboard_config = (
        PROJECT_ROOT / "config" / "aircraft" / "simulation" / "video" / "camera.conf"
    ).read_text(encoding="utf-8")
    assert "/usr/local/bin/mediamtx" in config_source
    assert 'bin" / "mediamtx' not in config_source
    assert "mediamtx_binary = /usr/local/bin/mediamtx" in onboard_config


def test_video_service_has_an_independent_lifecycle() -> None:
    """视频启动器和 unit 不得成为飞行四进程的共同故障域。"""
    integrated_start = INTEGRATED_START.read_text(encoding="utf-8")
    launcher = VIDEO_LAUNCHER.read_text(encoding="utf-8")
    service = VIDEO_SERVICE_UNIT.read_text(encoding="utf-8")
    stopper = VIDEO_STOPPER.read_text(encoding="utf-8")
    active_directives = [
        line.strip()
        for line in service.splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]

    assert os.access(VIDEO_LAUNCHER, os.X_OK)
    assert os.access(VIDEO_STOPPER, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(VIDEO_LAUNCHER)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr
    stop_syntax = subprocess.run(
        ["bash", "-n", str(VIDEO_STOPPER)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert stop_syntax.returncode == 0, stop_syntax.stderr
    stop_help = subprocess.run(
        [str(VIDEO_STOPPER), "--help"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert stop_help.returncode == 0, stop_help.stderr
    assert "--restart" in stop_help.stdout
    assert "never stops or restarts ros2-ardupilot-onboard.service" in stop_help.stdout
    assert "stop_onboard_control.sh" not in stopper
    assert 'systemctl stop "${SERVICE_NAME}"' in stopper
    assert "ros2-ardupilot-onboard.service" not in stopper.replace(
        "This script never stops or restarts ros2-ardupilot-onboard.service.", ""
    )
    assert "video_service" not in integrated_start
    assert "project_config_load" in launcher
    assert "/etc/ros2-ardupilot" not in launcher
    assert "/etc/ros2-ardupilot" not in service
    assert "runtime_wait_for_lan_ipv4" in launcher
    assert not any(
        line.startswith(("Requires=", "PartOf=", "BindsTo="))
        for line in active_directives
    )
    assert "User=ONBOARD_USER" in service
    assert "WorkingDirectory=ONBOARD_WORKSPACE_PATH" in service
    assert "Environment=ONBOARD_WORKSPACE=ONBOARD_WORKSPACE_PATH" in service
    assert "${ONBOARD_WORKSPACE}/scripts/onboard/start_onboard_video.sh" in service
    assert "systemd-time-wait-sync.service" not in service
    assert "time-sync.target" not in service
    assert "Wants=network-online.target" in service
    assert "After=network-online.target" in service


def test_video_stop_signals_only_the_local_video_tree(tmp_path):
    """双摄与端口占用不是归属凭证，重启只操作本目录的视频服务和真实后代。"""
    result, calls = stop_stack(VIDEO_STOPPER, tmp_path, "--restart")
    assert result.returncode == 0, result.stderr
    assert calls[0] == "stop video-service.service"
    assert sorted(calls[1:-1]) == ["-INT 11101", "-INT 11102", "-INT 11107", "-TERM 11102"]
    assert calls[-1] == "start video-service.service"


def test_video_stop_does_not_manage_another_checkout(tmp_path):
    """同名系统服务来自其他工作区时不得停止或重启。"""
    result, calls = stop_stack(VIDEO_STOPPER, tmp_path, "--restart", other_unit=True)
    assert result.returncode != 0
    assert not any(call.startswith(("start ", "stop ")) for call in calls)


def test_video_stop_rejects_flight_unit_override(tmp_path):
    """同目录中的飞控 unit 不能通过视频入口的环境覆盖被停止。"""
    result, calls = stop_stack(VIDEO_STOPPER, tmp_path, video_unit="ros2-ardupilot-onboard.service")
    assert result.returncode != 0 and not calls
