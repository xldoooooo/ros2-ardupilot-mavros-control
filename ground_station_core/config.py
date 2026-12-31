"""地面站薄客户端、共享接口和本地 SITL 环境配置。"""

from __future__ import annotations

import math
import os
import shutil
import sys
from pathlib import Path
from typing import Iterable


# 仓库根目录；所有项目内路径均从此处推导，避免依赖启动目录。
PROJECT_ROOT = Path(__file__).resolve().parent.parent
INSTALL_SETUP = PROJECT_ROOT / "install" / "setup.bash"
# SITL always uses its own profile, regardless of this host's aircraft selector.
ONBOARD_PARAM_FILE = PROJECT_ROOT / "config" / "aircraft" / "simulation" / "control.yaml"

# 实机 domain 可按地面主机设置；仿真固定使用本机隔离 domain。
SIMULATION_DOMAIN_ID = 231
try:
    HARDWARE_DOMAIN_ID = int(os.environ.get("GROUND_STATION_HARDWARE_DOMAIN_ID", "0"))
except ValueError as exc:
    raise ValueError("GROUND_STATION_HARDWARE_DOMAIN_ID 必须为整数") from exc
if not 0 <= HARDWARE_DOMAIN_ID <= 232 or HARDWARE_DOMAIN_ID == SIMULATION_DOMAIN_ID:
    raise ValueError("GROUND_STATION_HARDWARE_DOMAIN_ID 必须在 0～232 且不能为仿真 domain 231")
HARDWARE_DISCOVERY_RANGE = "SUBNET"
SIMULATION_DISCOVERY_RANGE = "LOCALHOST"

# GUI 只产生高层意图；所有连续控制参数均在机载 C++ 参数文件中维护。
VELOCITY_SCALE = 0.2  # 每次按键发送的速度增量，单位 m/s（偏航为 rad/s）。
TAKEOFF_ALTITUDE = 0.3  # 默认起飞高度，单位 m。
TAKEOFF_SPEED = 2.5  # 本机 ArduPilot WP_SPD_UP 默认值，单位 m/s。
LAND_SPEED = 0.5  # 本机 ArduPilot LAND_SPD_MS 默认值，单位 m/s。
INTERFACE_PREFIX = os.environ.get("GROUND_STATION_INTERFACE_PREFIX", "/onboard_control")
COMMAND_TTL_MS = 1500  # 高层离散命令和按键意图的网络有效期。
LEASE_DURATION_MS = 1500  # 控制权需由 5 Hz 心跳持续续租。
HEARTBEAT_PERIOD_SECONDS = 0.2
# 巡线需三类飞行接口与机载能力同时匹配，不能只看策略枚举值。
INTERFACE_VERSION = "3.11"
LINE_FOLLOW_PROTOCOL = 1
# 只有本次航线明确允许额外移动时，才随航点请求发送该协议号。
TAG_SEARCH_PROTOCOL = 1
# 视频服务使用独立接口，不能随飞行协议升级而失配。
VIDEO_INTERFACE_VERSION = "3.3"

# 可选后端主动启动/板卡检测的异步等待上限，不增加默认 CPU 启动耗时。
AVOIDANCE_BACKEND_SWITCH_TIMEOUT_SECONDS = 30.0

# 实机整组电池低电压阈值（V），共用于落地起飞门控与上位机告警。
HARDWARE_LOW_VOLTAGE = 22.2

# 手动操纵状态块的可调告警阈值；展示层不再散落硬编码数值。
STATUS_RATE_TARGET_HZ = 10.0
STATUS_RATE_TOLERANCE_HZ = 1.0
HARDWARE_BATTERY_WARNING_VOLTAGE = 22.5
HARDWARE_BATTERY_GOOD_VOLTAGE = 23.5
SIMULATION_BATTERY_WARNING_PERCENTAGE = 0.25
SIMULATION_BATTERY_GOOD_PERCENTAGE = 0.50

# 航点编辑与文件导入共用的数值边界；数量上限与机载执行器保持一致，
# 防止 GUI 接受机载端必然拒绝的超长任务。
MAX_WAYPOINT_COUNT = 256
WAYPOINT_HORIZONTAL_LIMIT_METERS = 10000.0
WAYPOINT_Z_MIN_METERS = -1000.0
WAYPOINT_Z_MAX_METERS = 10000.0
WAYPOINT_YAW_LIMIT_DEGREES = 180.0

def _default_gps_origin() -> tuple[float, float, float]:
    """读取本机默认实机原点；连接前仍可在 GUI 中人工确认和修改。"""
    value = os.environ.get("GROUND_STATION_GPS_ORIGIN", "30.2489634,120.2052342,488.0")
    try:
        latitude, longitude, altitude = (float(item.strip()) for item in value.split(","))
    except ValueError as exc:
        raise ValueError("GROUND_STATION_GPS_ORIGIN 必须为纬度,经度,高度") from exc
    if not all(map(math.isfinite, (latitude, longitude, altitude))) or not (
        -90 <= latitude <= 90 and -180 <= longitude <= 180
    ):
        raise ValueError("GROUND_STATION_GPS_ORIGIN 坐标超出范围")
    return latitude, longitude, altitude


# 完整实机连接时使用的默认虚拟原点；本地 SITL 与 Wi-Fi 通讯检测不使用。
DEFAULT_GPS_ORIGIN = _default_gps_origin()


def detect_ros_distro() -> str:
    """按显式环境、Ubuntu 版本和已安装目录依次选择 Humble/Jazzy。"""
    requested = os.environ.get("ROS_DISTRO", "").strip()
    if requested:
        return requested

    ros_root = Path(os.environ.get("ROS_INSTALL_ROOT", "/opt/ros"))
    os_version = ""
    try:
        for line in Path("/etc/os-release").read_text(encoding="utf-8").splitlines():
            if line.startswith("VERSION_ID="):
                os_version = line.partition("=")[2].strip().strip('"')
                break
    except OSError:
        pass

    preferred = {"22.04": "humble", "24.04": "jazzy"}.get(os_version)
    candidates = tuple(item for item in (preferred, "humble", "jazzy") if item)
    for candidate in candidates:
        if (ros_root / candidate / "setup.bash").is_file():
            return candidate
    # 保留原开发环境默认值，让缺失提示仍给出确定路径。
    return preferred or "jazzy"


def ros_setup_file() -> Path:
    """返回当前主机自动选择的 ROS underlay setup。"""
    ros_root = Path(os.environ.get("ROS_INSTALL_ROOT", "/opt/ros"))
    return ros_root / detect_ros_distro() / "setup.bash"


def ros_discovery_environment(discovery_range: str) -> dict[str, str]:
    """生成当前 ROS 发行版支持的 DDS 发现环境变量。"""
    normalized = discovery_range.strip().upper()
    if detect_ros_distro() == "humble":
        return {"ROS_LOCALHOST_ONLY": "1" if normalized == "LOCALHOST" else "0"}
    return {"ROS_AUTOMATIC_DISCOVERY_RANGE": normalized}


def ros_setup_files(extra: Iterable[Path] = ()) -> tuple[Path, ...]:
    """返回子进程需要依次 source 的 ROS/工作空间 setup 文件。"""
    candidates = [ros_setup_file()]
    if INSTALL_SETUP.is_file():
        candidates.append(INSTALL_SETUP)
    candidates.extend(Path(item).expanduser() for item in extra)

    # 保序去重，防止同一工作空间被重复 source。
    result: list[Path] = []
    for candidate in candidates:
        if candidate not in result:
            result.append(candidate)
    return tuple(result)


def find_sim_vehicle() -> Path | None:
    """从环境变量、PATH 和常见源码位置自动定位 sim_vehicle.py。"""
    configured = os.environ.get("GROUND_STATION_SIM_VEHICLE")
    if configured:
        path = Path(configured).expanduser()
        return path if path.is_file() else None
    located = shutil.which("sim_vehicle.py")
    if located:
        return Path(located).resolve()

    candidates = (
        PROJECT_ROOT.parent / "ardupilot" / "Tools" / "autotest" / "sim_vehicle.py",
        Path.home() / "ardupilot" / "Tools" / "autotest" / "sim_vehicle.py",
        Path.home() / "ArduPilot" / "Tools" / "autotest" / "sim_vehicle.py",
        Path("/opt/ardupilot/Tools/autotest/sim_vehicle.py"),
        Path("/usr/local/src/ardupilot/Tools/autotest/sim_vehicle.py"),
    )
    return next((path.resolve() for path in candidates if path.is_file()), None)


def find_mavproxy() -> Path | None:
    """定位 sim_vehicle.py 启动链需要的可执行 MAVProxy 入口。"""
    configured = os.environ.get("GROUND_STATION_MAVPROXY")
    if configured:
        path = Path(configured).expanduser()
        return path.resolve() if path.is_file() and os.access(path, os.X_OK) else None

    located = shutil.which("mavproxy.py")
    if located:
        return Path(located).resolve()

    # 项目安装环境与 ArduPilot 官方常见独立 venv 都可能没有被加入
    # 启动终端 PATH；找到后由仿真编排器只为 SITL 子进程补入对应 bin。
    candidates = (
        Path(sys.executable).resolve().parent / "mavproxy.py",
        PROJECT_ROOT / ".venv" / "bin" / "mavproxy.py",
        Path.home() / "venv-ardupilot" / "bin" / "mavproxy.py",
        Path.home() / "ardupilot" / "venv" / "bin" / "mavproxy.py",
    )
    return next(
        (
            path.resolve()
            for path in candidates
            if path.is_file() and os.access(path, os.X_OK)
        ),
        None,
    )


def ardupilot_root(sim_vehicle: Path) -> Path:
    """根据 Tools/autotest/sim_vehicle.py 推导 ArduPilot 源码根目录。"""
    try:
        return sim_vehicle.resolve().parents[2]
    except IndexError:
        return sim_vehicle.resolve().parent


def mavros_apm_config() -> Path:
    """Return the project-managed MAVROS configuration used by local SITL."""
    return PROJECT_ROOT / "config" / "aircraft" / "simulation" / "mavros" / "apm_config.yaml"
