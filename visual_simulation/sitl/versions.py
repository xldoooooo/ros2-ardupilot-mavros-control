"""Read-only SITL overlay diagnostics. Preflight never imports a second ROS stack."""

from __future__ import annotations

import ast
import inspect
import json
import os
import shutil
import subprocess
import sys
from importlib.machinery import EXTENSION_SUFFIXES
from pathlib import Path
from xml.etree import ElementTree

from ..recording import ROOT, file_digest

# These are the two native programs launched by Stack.start_ros, not the field services.
ONBOARD = "install/onboard_control/lib/onboard_control/onboard_control_node"
EXTNAV = "build/test-extnav/install/extnav_bridge/lib/extnav_bridge/extnav_to_vision_pose_native"
# write_configs reads only the simulation profile in the selected snapshot.
PROFILE = Path("config/aircraft/simulation")
PYTHON_SITE = Path(f"lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages")


def host_issues():
    """Check obvious host incompatibilities. The worker still verifies its private namespaces."""
    from ..mavlink_io import BUILD, load
    from .isolation import local_env

    missing = []
    if not Path("/opt/ros/jazzy/setup.bash").is_file():
        missing.append("隔离 SITL 需要 ROS 2 Jazzy")
    if not os.access("/opt/ros/jazzy/lib/mavros/mavros_node", os.X_OK):
        missing.append("缺少 Jazzy 的 MAVROS 节点")
    worker = ROOT / ".venv/bin/python"
    if not worker.is_file() or not os.access(worker, os.X_OK):
        missing.append("隔离工作进程需要项目 .venv/bin/python")
    elif Path(sys.prefix).resolve() != (ROOT / ".venv").resolve():
        # GROUND_STATION_PYTHON can select a different UI environment from the worker's.
        try:
            probe = subprocess.run(
                [worker, "-B", "-c", "from visual_simulation.mavlink_io import load; load()"],
                cwd=ROOT, env=local_env(),
                capture_output=True, text=True, check=False,
            )
            if probe.returncode:
                missing.append(f"隔离工作进程 {worker} 无法加载 libmavconn 遥测桥，请运行 {BUILD}")
        except OSError as exc:
            missing.append(f"隔离工作进程解释器不可用 · {exc}")
    else:
        try:
            load()
        except RuntimeError as exc:
            missing.append(str(exc))
    for tool in ("unshare", "mount", "ip", "ss"):
        if not shutil.which(tool, path="/usr/local/bin:/usr/bin:/bin"):
            missing.append(f"缺少 {tool}，请检查 util-linux、mount 和 iproute2")
    for limit in (Path("/proc/sys/kernel/unprivileged_userns_clone"), Path("/proc/sys/user/max_user_namespaces")):
        if limit.is_file() and os.access(limit, os.R_OK) and limit.read_text().strip() == "0":
            missing.append(f"用户命名空间不可用 · {limit} 为 0")
    if not Path("/dev/shm").is_dir():
        missing.append("缺少私有共享内存挂载点 /dev/shm")
    return missing


def _generated_fields(root):
    """Read rosidl's literal class dictionaries without executing an overlay in the GUI."""
    package = root / "install/guided_interfaces" / PYTHON_SITE / "guided_interfaces"
    result = {}
    for group in ("msg", "srv"):
        for path in (package / group).glob("_*.py"):
            if not path.resolve().is_relative_to(root):
                raise ValueError(f"生成消息链接超出所选隔离栈 {path}")
            try:
                tree = ast.parse(path.read_text())
            except SyntaxError as exc:
                raise ValueError(f"生成消息损坏 {path}") from exc
            for cls in tree.body:
                if not isinstance(cls, ast.ClassDef):
                    continue
                for row in cls.body:
                    if not (isinstance(row, ast.Assign) and isinstance(row.targets[0], ast.Name)
                            and row.targets[0].id == "_fields_and_field_types"):
                        continue
                    try:
                        fields = ast.literal_eval(row.value)
                        if not isinstance(fields, dict):
                            raise TypeError(cls.name)
                    except (TypeError, ValueError) as exc:
                        raise ValueError(f"生成消息字段损坏 {path}") from exc
                    result[cls.name] = fields
    return result


def _missing_files(root, paths):
    """Report a missing or unreadable file in the selected snapshot, never a host fallback."""
    return [str(path) for path in paths if not (root / path).is_file() or not os.access(root / path, os.R_OK)]


def visual_issues(root, options, *, manual):
    """Check only the consumers selected by write_configs, Stack.start_ros and Feed."""
    if options["video"]["backend"] == "none":
        return []
    required = [PROFILE / "correction/general_settings.yaml"]
    # Manual visual sessions preload line vision even if takeoff later selects straight.
    line = options["strategy"] == "line" or (manual and not options["native_planner"])
    correction = options["correction"] != "off"
    shared = options["shared_camera"]
    if line:
        required.extend(Path("line_follow") / name for name in (
            "__init__.py", "worker.py", "config.py", "geometry.py", "detector.py"))
        if shared:
            required.append("line_follow/camera.py")
    if correction:
        required.append("correction_service/correction_service/node.py")
    if correction or shared:
        required.append("correction_service/correction_service/shared_camera.py")
    missing = _missing_files(root, required)
    if correction or shared or line:
        native = root / "install/correction_native" / PYTHON_SITE
        if not any((native / f"_correction_native{suffix}").is_file() for suffix in EXTENSION_SUFFIXES):
            missing.append("_correction_native")
    issues = []
    if missing:
        issues.append(f"隔离栈 {root} 缺少 {', '.join(missing)} · 请运行 bash visual_simulation/build_sitl.sh")
    adapter = ROOT / "visual_simulation/line/ros_input.py"
    if line and (not adapter.is_file() or not os.access(adapter, os.X_OK)):
        issues.append(f"请检查虚拟巡线入口及执行权限 {adapter}")
    return issues


def _require_tracking_guard(fields):
    """The observer distinguishes guard indications from actual longitudinal overrides."""
    for name, kind in (("motion_guard", "uint8"), ("motion_guard_state", "uint8"),
                       ("along_track_braking", "boolean")):
        if fields.get(name) != kind:
            raise ValueError(f"TrackingSample.{name} 缺少运动保护字段或类型不兼容")


def check_stack(root):
    """Validate the selected overlay before leaving a working session, without a subprocess."""
    from ground_station_core.config import INTERFACE_VERSION
    from ground_station_core.ros_connection import require_flight_interfaces

    if not (root / "install/local_setup.bash").is_file():
        raise ValueError("缺少 install/local_setup.bash")
    for name in ("guided_interfaces", "onboard_control"):
        manifest = root / f"install/{name}/share/{name}/package.xml"
        try:
            package = ElementTree.parse(manifest)
        except ElementTree.ParseError as exc:
            raise ValueError(f"无效包清单 {manifest}") from exc
        version = package.findtext("version", "")
        if package.findtext("name") != name or version.rpartition(".")[0] != INTERFACE_VERSION:
            raise ValueError(f"{name} {version} 与宿主飞行接口 {INTERFACE_VERSION} 不匹配")
    fields = _generated_fields(root)
    require_flight_interfaces(fields)
    _require_tracking_guard(fields.get("TrackingSample", {}))
    if fields.get("VideoCapture", {}).get("lease_generation") != "uint64":
        raise ValueError("VideoCapture 缺少任务持权代次")
    missing = _missing_files(root, (PROFILE / "control.yaml", PROFILE / "mavros/apm_config.yaml"))
    if missing:
        raise ValueError(f"缺少仿真配置 {', '.join(missing)}")
    binaries = []
    for relative in (ONBOARD, EXTNAV):
        program = root / relative
        if not program.is_file() or not os.access(program, os.X_OK):
            raise ValueError(f"缺少可执行文件 {relative}")
        if not program.resolve().is_relative_to(root) or program.resolve().name != program.name:
            raise ValueError(f"程序来源异常 {program} → {program.resolve()}")
        binaries.append(f"{file_digest(program)}  {relative}")
    if (root / "flight.sha256").read_text().splitlines() != binaries:
        raise ValueError("机载程序或 extnav 与本次隔离构建不匹配")
    # Ignore changes to the UI, docs and long-running research scripts.
    for name in ("config.py", "models.py", "ros_connection.py", "ros_controller.py", "ros_session.py",
                 "command_codec.py", "command_results.py", "command_transport.py", "service_telemetry.py", "vehicle_telemetry.py",
                 "waypoint_submission.py"):
        relative = Path("ground_station_core") / name
        if file_digest(root / relative) != file_digest(ROOT / relative):
            raise ValueError(f"{relative} 与宿主控制客户端不匹配")


def loaded_stack(root):
    """Check the actual imports and type support inside the selected overlay, before ROS init."""
    from rclpy.type_support import check_for_type_support

    from correction_interfaces.msg import ExtnavCorrectionStatus
    from ground_station_core.config import INTERFACE_VERSION
    from ground_station_core.ros_connection import require_flight_interfaces
    from ground_station_core.ros_controller import GroundStationRosController
    from guided_interfaces.msg import ControlStatus, TrackingSample, VideoCapture
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand

    require_flight_interfaces()
    _require_tracking_guard(TrackingSample.get_fields_and_field_types())
    modules = {}
    for kind in (GroundStationRosController, ControlStatus, FlightCommand, ExecuteWaypoints, TrackingSample,
                 VideoCapture, ExtnavCorrectionStatus):
        source = Path(inspect.getfile(kind)).resolve()
        package = kind.__module__.split(".")[0]
        # A local --symlink-install resolves the generated modules under build/.
        prefixes = (root / package,) if package == "ground_station_core" else (
            root / "install" / package, root / "build" / package)
        if not any(source.is_relative_to(path) for path in prefixes):
            raise RuntimeError(f"{kind.__name__} 来源异常 {source}，应来自 {root}")
        if kind is not GroundStationRosController:
            check_for_type_support(kind)
        modules[kind.__name__] = str(source)
    return {"interface": INTERFACE_VERSION, "modules": modules,
            "controller_sha256": file_digest(modules["GroundStationRosController"])}


def _probe(root):
    """Load the matching Python modules in a clean interpreter, without creating a ROS node."""
    from .isolation import local_env

    command = """
source /opt/ros/jazzy/setup.bash
source "$VISUAL_SIM_STACK/install/local_setup.bash"
export PYTHONPATH="$VISUAL_SIM_STACK:$VISUAL_SIM_STACK/correction_service:$PWD:$PYTHONPATH"
exec "$1" -BP -c 'from visual_simulation.sitl.versions import loaded_stack, json
from visual_simulation.sitl.isolation import workspace
print(json.dumps(loaded_stack(workspace())))'
"""
    env = dict(local_env(), VISUAL_SIM_STACK=str(root), PYTHONDONTWRITEBYTECODE="1")
    python = sys.executable if root == ROOT else ROOT / ".venv/bin/python"
    result = subprocess.run(["bash", "-ec", command, "probe", python], cwd=ROOT,
                            env=env, text=True, capture_output=True, check=False)
    if result.returncode:
        lines = result.stderr.strip().splitlines()
        raise RuntimeError(lines[-1] if lines else f"诊断退出码 {result.returncode}")
    return json.loads(result.stdout)


def main():
    """Print the host and selected stack, including the actual flight executables and defaults."""
    from ground_station_core.config import INTERFACE_VERSION

    from .isolation import probe_namespace, runtime_paths

    base, paths, missing = runtime_paths("none")
    stack = Path(paths["VISUAL_SIM_STACK"])
    print(f"宿主 {ROOT} · 飞行接口 {INTERFACE_VERSION} · {sys.executable}")
    try:
        probe_namespace()
    except (OSError, RuntimeError) as exc:
        missing.append(str(exc))
    else:
        print("私有用户、网络、IPC、PID、挂载命名空间和 /dev/shm 检查通过")
    for name, root in (("宿主", ROOT), ("隔离栈", stack)):
        print(f"{name} {root}")
        try:
            print(json.dumps(_probe(root), ensure_ascii=False, indent=2))
        except (OSError, ValueError, RuntimeError) as exc:
            missing.append(f"{name} · {exc}")
    revision = stack / "revision"
    if revision.is_file():
        print(f"源码 {revision.read_text().strip()}")
    for path in (stack / ONBOARD, stack / EXTNAV, base / "build/sitl/bin/arducopter",
                 base / "Tools/autotest/default_params/copter.parm"):
        if path.is_file():
            print(f"{path} · sha256 {file_digest(path)}")
    for item in missing:
        print(f"缺项 · {item}", file=sys.stderr)
    return int(bool(missing))


if __name__ == "__main__":
    sys.exit(main())
