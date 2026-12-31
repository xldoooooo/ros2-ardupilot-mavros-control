"""地面站本机启动偏好与 Ubuntu 桌面/登录自启入口。"""

from __future__ import annotations

import json
import logging
import math
import os
import stat
from pathlib import Path
from tempfile import TemporaryDirectory

from .config import PROJECT_ROOT


# 窗口、启动菜单和显式命令行选项共用同一名称。沿用无版本号的桌面和自启文件 ID。
APP_NAME = "ground_station"
DESKTOP_ID = "ros2-ardupilot-ground-station"
# 使用项目内矢量图标，桌面与 Qt 窗口保持一致。
ICON_PATH = PROJECT_ROOT / "ground_station_core" / "qt_ui" / "assets" / "ground-station.svg"
# JSON 属于主机本地偏好，已由 config/ground/*.json 的既有规则忽略。
PREFERENCES_PATH = PROJECT_ROOT / "config" / "ground" / "startup.json"


def load_preferences(path: Path = PREFERENCES_PATH) -> dict[str, object]:
    """读取连接、原点和独立窗口偏好；未创建文件时使用既有手动启动行为。"""
    if not path.exists():
        return {}
    preferences = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(preferences, dict):
        raise ValueError("启动偏好必须是 JSON 对象")
    origin = preferences.get("origin")
    if origin is None:
        preferences.pop("origin", None)
    else:
        if not isinstance(origin, list) or len(origin) != 3:
            raise ValueError("启动偏好中的原点必须包含纬度、经度、高度")
        origin = tuple(float(value) for value in origin)
        if not all(map(math.isfinite, origin)) or not (
            -90 <= origin[0] <= 90 and -180 <= origin[1] <= 180
        ):
            raise ValueError("启动偏好中的原点坐标无效")
        preferences["origin"] = origin
    return preferences


def save_preferences(
    auto_connect: bool, origin: tuple[float, float, float], path: Path = PREFERENCES_PATH,
    *, detached_pages: tuple[str, ...] = (), virtual_sticks: bool = False,
) -> None:
    """原子保存连接、原点、独立窗口和手操布局偏好。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(
        json.dumps({
            "auto_connect_aircraft": auto_connect, "origin": origin, "detached_pages": detached_pages,
            "virtual_sticks": virtual_sticks,
        }, indent=2)
        + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def autostart_path() -> Path:
    """返回当前桌面用户的 XDG 登录自启入口。"""
    config_home = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return config_home / "autostart" / f"{DESKTOP_ID}.desktop"


def _desktop_contents(
    name: str = APP_NAME, launcher: str = "start_ground_station.sh", wm_class: str = APP_NAME,
    *, simulation_action: bool = True,
) -> str:
    """生成与本工作区绑定的桌面入口，交给既有完整启动脚本。"""
    script = str(PROJECT_ROOT / "scripts" / "ground" / launcher)
    # Exec 由桌面规范解析；双引号内四个保留字符须转义，百分号须写成 %% 。
    escaped = script
    for character in ("\\", '"', "`", "$"):
        escaped = escaped.replace(character, "\\" + character)
    escaped = escaped.replace("%", "%%")
    entry = (
        "[Desktop Entry]\nType=Application\nVersion=1.0\n"
        f"Name={name}\nComment=ROS 2 ArduPilot Ground Station\n"
        f'Exec=/bin/bash "{escaped}"\nIcon={ICON_PATH}\n'
        "Terminal=false\nCategories=Science;Robotics;\n"
        f"StartupWMClass={wm_class}\nX-GNOME-Autostart-enabled=true\n"
    )
    if launcher != "start_ground_station.sh" or not simulation_action:
        return entry
    # 默认启动和登录自启仍使用原入口，显式选择后才禁用现场连接。
    return entry + (
        "Actions=IsolatedSimulation;\n\n[Desktop Action IsolatedSimulation]\n"
        "Name=隔离仿真\n"
        f'Exec=/bin/bash "{escaped}" --isolated-simulation\n'
    )


def _versioned_shortcut() -> bytes:
    """旧版带版本号的独立菜单只在内容完全匹配时才可删除。"""
    return _desktop_contents(
        "ArduPilot 地面站（新版 V5）", "start_ground_v5.sh", f"{DESKTOP_ID}-v5"
    ).encode()


def _managed_shortcuts() -> tuple[bytes, ...]:
    """按完整内容识别本工作区的当前入口和现场已有的历史入口。"""
    return (
        _desktop_contents().encode(),
        _desktop_contents(simulation_action=False).encode(),
        _desktop_contents("ArduPilot 地面站", "start_ground_all.sh", DESKTOP_ID).encode(),
        _desktop_contents("ArduPilot 地面站（旧版）", "start_ground_all.sh", DESKTOP_ID).encode(),
        _versioned_shortcut(),
    )


def _check_shortcut(path: Path, allowed: tuple[bytes, ...]) -> bytes | None:
    """只接受本用户的独立常规文件。改过、跨工作区或链接的入口不归安装器维护。"""
    try:
        info = path.lstat()
    except FileNotFoundError:
        return None
    if (stat.S_ISREG(info.st_mode) and info.st_uid == os.getuid() and info.st_nlink == 1
            and info.st_size in {len(data) for data in allowed}):
        data = path.read_bytes()
        if data in allowed:
            return data
    raise FileExistsError(f"已保留非本工作区管理的桌面入口 {path}，请检查后手动处理")


def _write_shortcut(path: Path, data: bytes, *, previous: bytes | None = None) -> None:
    """先写完整的临时文件。初装独占创建，只有已确认的旧入口才可换入。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as folder:
        temporary = Path(folder) / path.name
        temporary.write_bytes(data)
        if previous is None:
            path.hardlink_to(temporary)
        elif _check_shortcut(path, (previous,)) is not None:
            temporary.replace(path)


def install_desktop_launcher() -> Path:
    """先安装统一菜单，再更新已启用的登录项并移除本树原样生成的重复菜单。"""
    data_home = Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local" / "share"))
    path = data_home / "applications" / f"{DESKTOP_ID}.desktop"
    allowed = _managed_shortcuts()
    contents = allowed[0]
    previous = _check_shortcut(path, allowed)
    if previous != contents:
        _write_shortcut(path, contents, previous=previous)
    login = autostart_path()
    try:
        previous = _check_shortcut(login, allowed)
        if previous is not None and previous != contents:
            _write_shortcut(login, contents, previous=previous)
    except OSError as error:
        logging.warning("无法更新登录自启项：%s", error)
    duplicate = path.with_name(f"{DESKTOP_ID}-v5.desktop")
    try:
        if _check_shortcut(duplicate, (_versioned_shortcut(),)) is not None:
            duplicate.unlink()
    except OSError as error:
        logging.warning("已保留旧菜单：%s", error)
    return path


def _login_shortcut() -> tuple[Path, bytes, bytes | None]:
    """界面读取和切换共用同一归属判断，兼容重装前的旧登录项。"""
    path = autostart_path()
    allowed = _managed_shortcuts()
    return path, allowed[0], _check_shortcut(path, allowed)


def login_autostart_enabled() -> bool:
    """其他用户入口或修改过的文件均不表示本树已开启自动启动。"""
    try:
        return _login_shortcut()[2] is not None
    except OSError as error:
        logging.warning("无法确认本工作区的登录自启项：%s", error)
        return False


def set_login_autostart(enabled: bool) -> None:
    """只安装或移除本项目的用户登录自启项，不修改系统登录方式。"""
    path, contents, previous = _login_shortcut()
    if enabled:
        if previous != contents:
            _write_shortcut(path, contents, previous=previous)
    elif previous is not None:
        path.unlink(missing_ok=True)


if __name__ == "__main__":
    try:
        print(install_desktop_launcher())
    except FileExistsError as exc:
        logging.warning("未安装应用菜单，仍可从项目脚本启动地面站。%s", exc)
