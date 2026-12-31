#!/usr/bin/env python3
"""ROS2-ArduPilot PySide6/Qt 地面站单文件入口。"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from ground_station_core.bootstrap import (
    WorkspaceBootstrapError,
    ensure_workspace_environment,
)


def _configure_wayland_window_decorations() -> None:
    """在原生 Wayland 会话中选用带阴影留边的 Qt Adwaita 装饰。"""
    if (
        os.environ.get("XDG_SESSION_TYPE", "").casefold() == "wayland"
        and os.environ.get("WAYLAND_DISPLAY")
    ):
        # 尊重操作者显式指定的 Qt Wayland 装饰插件；只修复默认 bradient
        # 在 GNOME Wayland 下没有边框阴影的兼容差异。
        os.environ.setdefault("QT_WAYLAND_DECORATION", "adwaita")


def _select_ui(arguments: list[str]) -> tuple[str, list[str]]:
    """统一默认入口，旧启动命令仍打开同一窗口，其他参数原样交给 Qt。"""
    from ground_station_core.startup import APP_NAME

    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument("--ui", choices=(APP_NAME,), default=APP_NAME,
                        type=lambda name: APP_NAME if name == "v5" else name)
    options, qt_arguments = parser.parse_known_args(arguments)
    return options.ui, qt_arguments


def main() -> None:
    """自动加载工作空间后创建 Qt 应用和地面站主窗口。"""
    # 升级前已启动的旧壳在退出时还会调用此参数，不能因此重新开窗或连接现场。
    if "--cleanup-local-processes" in sys.argv[1:]:
        return

    try:
        ensure_workspace_environment(Path(__file__))
    except WorkspaceBootstrapError as error:
        print(f"[GS] {error}", file=sys.stderr, flush=True)
        raise SystemExit(2) from error

    # 该只读诊断入口供安装检查和未 source shell 回归使用，不创建窗口。
    if "--check-environment" in sys.argv[1:]:
        import guided_interfaces.msg  # noqa: F401
        import rclpy

        from ground_station_core.config import SIMULATION_DISCOVERY_RANGE, SIMULATION_DOMAIN_ID
        from ground_station_core.ros_controller import GroundStationRosController

        controller = GroundStationRosController(source_id="environment-check")
        controller.start(timeout=5.0, domain_id=SIMULATION_DOMAIN_ID, discovery_range=SIMULATION_DISCOVERY_RANGE)
        if not controller.ready:
            error = controller.error or "ROS 2 客户端未就绪"
            controller.stop()
            print(f"[GS] workspace environment check failed: {error}", file=sys.stderr)
            raise SystemExit(3)
        controller.stop()
        rclpy_version = (
            rclpy.__version__ if hasattr(rclpy, "__version__") else "available"
        )
        print(
            "[GS] workspace environment OK: "
            f"guided_interfaces + rclpy {rclpy_version}"
        )
        return

    # Qt 在 QApplication 构造时选择 Wayland 客户端装饰，必须提前设置。
    _configure_wayland_window_decorations()
    try:
        from PySide6.QtGui import QIcon
        from PySide6.QtWidgets import QApplication
    except ModuleNotFoundError as error:
        print(
            "[GS] 缺少 PySide6。请执行："
            "python3 -m pip install -r requirements-gui.txt",
            file=sys.stderr,
            flush=True,
        )
        raise SystemExit(4) from error

    from ground_station_core.startup import DESKTOP_ID, ICON_PATH

    name, qt_arguments = _select_ui(sys.argv[1:])
    # 内嵌校准页与独立脚本加载同一份源码，避免误用旧 ROS overlay 中的面板。
    sys.path.insert(0, str(Path(__file__).resolve().parent / "correction_service"))
    from ground_station_core.qt_ui import GroundStationWindow, active_theme
    from ground_station_core.qt_ui.application import run_station

    isolated = "--isolated-simulation" in qt_arguments
    if isolated:
        qt_arguments.remove("--isolated-simulation")
    application = QApplication([sys.argv[0], *qt_arguments])
    application.setApplicationName(name)
    application.setOrganizationName("ros2-ardupilot-mavros-control")
    application.setDesktopFileName(DESKTOP_ID)
    application.setWindowIcon(QIcon(str(ICON_PATH)))
    active_theme.apply_theme(application)
    window = GroundStationWindow(isolated_start=isolated)
    print(f"[GS] {name} 已启动", flush=True)
    # 高缩放笔记本按可用逻辑尺寸启动，避免右侧降落按钮落在桌面外。
    window.resize(window.size().boundedTo(window.screen().availableGeometry().size()))
    raise SystemExit(run_station(application, window))


if __name__ == "__main__":
    main()
