"""机载最小部署脚本、Humble/Jazzy 兼容配置与硬件隔离护栏测试。"""

from __future__ import annotations

import os
import shlex
import subprocess
import textwrap
from xml.etree import ElementTree

import pytest
import yaml
from packaging.requirements import Requirement

from ground_station_core.config import PROJECT_ROOT
from tests.support.stack_processes import stop_stack

DEPLOY_DIR = PROJECT_ROOT / "src" / "onboard_control" / "deploy"
WORKSPACE_SCRIPT = DEPLOY_DIR / "onboard_workspace.sh"
DEPLOYMENT_GUIDE = DEPLOY_DIR / "ONBOARD_DEPLOYMENT.md"
DRONE_START_DIRECTORY = PROJECT_ROOT / "scripts/onboard/components"
INTEGRATED_START = PROJECT_ROOT / "scripts/onboard/start_onboard_control.sh"
INTEGRATED_STOP = PROJECT_ROOT / "scripts/onboard/stop_onboard_control.sh"
GROUND_START = PROJECT_ROOT / "scripts/ground/start_ground_station.sh"
GROUND_SETUP = PROJECT_ROOT / "scripts/ground/setup_ground_station.sh"
ONBOARD_BUILD = DEPLOY_DIR / "build_onboard_control.sh"
RUNTIME_HELPERS = PROJECT_ROOT / "scripts/lib/runtime_common.bash"
ONBOARD_INSTALLER = DEPLOY_DIR / "install_onboard_service.sh"


def run_bash(script: str, environment: dict[str, str] | None = None):
    """在隔离 bash 中调用可移植发现函数。"""
    return subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", script],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )


@pytest.mark.parametrize("scenario", ["delayed", "offline", "localhost"])
def test_lan_wait_handles_cold_start_without_blocking_offline(scenario, tmp_path) -> None:
    """等待后出现的路由可被发现；离线超时继续，LOCALHOST 不查询网络。"""
    environment = dict(os.environ, RUNTIME_HELPERS=str(RUNTIME_HELPERS), SCENARIO=scenario,
                       PROBE_COUNTER=str(tmp_path / "attempts"))
    result = run_bash('''
set -euo pipefail
source "$RUNTIME_HELPERS"
export ROS_LOCALHOST_ONLY=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
[[ "$SCENARIO" != localhost ]] || export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ip() {
  # A physical LAN address is not present yet; only the third route probe succeeds.
  [[ "$*" == '-4 route show default' ]] || return 0
  local count=0
  [[ ! -f "$PROBE_COUNTER" ]] || read -r count < "$PROBE_COUNTER"
  count=$((count + 1))
  printf '%s\\n' "$count" > "$PROBE_COUNTER"
  if [[ "$SCENARIO" == delayed && "$count" -ge 3 ]]; then
    printf 'default via 192.168.1.1 dev wlan0 src 192.168.1.186\\n'
  fi
}
sleep() { :; }
timeout_seconds=0
[[ "$SCENARIO" != delayed ]] || timeout_seconds=1
runtime_wait_for_lan_ipv4 "$timeout_seconds"
printf 'launcher-continued\\n'
''', environment)
    assert result.returncode == 0, result.stderr
    assert "launcher-continued" in result.stdout
    if scenario == "delayed":
        assert "LAN IPv4 ready: 192.168.1.186" in result.stdout
        assert (tmp_path / "attempts").read_text().strip() == "3"
    elif scenario == "offline":
        assert "continuing offline" in result.stderr
    else:
        assert not (tmp_path / "attempts").exists()


@pytest.mark.parametrize("missing_json,update_failure", [(False, False), (True, False), (True, True)])
def test_control_build_dependencies_install_only_missing_packages(
    tmp_path, missing_json: bool, update_failure: bool,
) -> None:
    """Installed hosts need no sudo; missing JSON is installed and apt failure stops the build."""
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    call_log = tmp_path / "apt.log"
    stubs = {
        "dpkg-query": '''#!/usr/bin/env bash
if [[ "$MISSING_JSON" == 1 && "${@: -1}" == nlohmann-json3-dev ]]; then exit 1; fi
printf 'install ok installed'
''',
        "sudo": '#!/usr/bin/env bash\nexec "$@"\n',
        "apt-get": '''#!/usr/bin/env bash
printf '%s\\n' "$*" >> "$CALL_LOG"
if [[ "$1" == update && "$UPDATE_FAILURE" == 1 ]]; then exit 42; fi
''',
    }
    for name, content in stubs.items():
        stub = bin_dir / name
        stub.write_text(content, encoding="utf-8")
        stub.chmod(0o755)
    environment = dict(
        os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", CALL_LOG=str(call_log),
        MISSING_JSON=str(int(missing_json)), UPDATE_FAILURE=str(int(update_failure)),
        BUILD_HELPER=str(PROJECT_ROOT / "scripts/lib/build_dependencies.bash"),
    )
    result = run_bash('set -eu; source "$BUILD_HELPER"; build_ensure_control_dependencies', environment)
    calls = call_log.read_text().splitlines() if call_log.exists() else []
    if not missing_json:
        assert result.returncode == 0, result.stderr
        assert calls == []
    elif update_failure:
        assert result.returncode != 0
        assert calls == ["update"]
    else:
        assert result.returncode == 0, result.stderr
        assert calls == ["update", "install -y --no-upgrade nlohmann-json3-dev"]


def test_onboard_workspace_script_has_valid_shell_and_help() -> None:
    """脚本必须可执行、语法有效，并公开全部非破坏性部署阶段。"""
    assert os.access(WORKSPACE_SCRIPT, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(WORKSPACE_SCRIPT)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    help_result = subprocess.run(
        [str(WORKSPACE_SCRIPT), "--help"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert help_result.returncode == 0, help_result.stderr
    for command in ("update", "deps-check", "build", "test", "smoke", "verify"):
        assert command in help_result.stdout


def test_onboard_service_installer_builds_and_installs_integrated_unit() -> None:
    """飞控安装器须一键构建和部署四组件 unit，且不含飞行命令。"""
    assert os.access(ONBOARD_INSTALLER, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(ONBOARD_INSTALLER)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    help_result = subprocess.run(
        [str(ONBOARD_INSTALLER), "--help"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert help_result.returncode == 0, help_result.stderr
    assert "--install-only" in help_result.stdout
    installer = ONBOARD_INSTALLER.read_text(encoding="utf-8")
    for required in (
        "build_onboard_control.sh\" --verify",
        "project_config_load",
        "system/systemd/ros2-ardupilot-onboard.service",
        "scripts/onboard/start_onboard_control.sh\" --check",
        "systemctl enable --now",
        "systemctl is-active",
        "it was not enabled or started",
        "rerun this installer without --install-only",
    ):
        assert required in installer
    for forbidden in ("/cmd/arming", "/cmd/takeoff", "COMMAND_TAKEOFF"):
        assert forbidden not in installer


def test_onboard_service_install_only_skips_hardware_and_service_start(tmp_path) -> None:
    """仅安装模式须实际完成软件安装阶段，并停在硬件检查和启动之前。"""
    if os.geteuid() == 0:
        pytest.skip("sudo interception requires an unprivileged test user")
    if not os.access("/opt/ros/jazzy/setup.bash", os.R_OK):
        pytest.skip("ROS 2 Jazzy setup is unavailable")

    workspace = tmp_path / "workspace"
    deploy = workspace / "src" / "onboard_control" / "deploy"
    deploy.mkdir(parents=True)
    for source in (
        ONBOARD_INSTALLER,
        PROJECT_ROOT / "system/systemd/ros2-ardupilot-onboard.service",
        PROJECT_ROOT / "system/systemd/ros2-ardupilot-navigation-switch@.service",
        PROJECT_ROOT / "system/polkit/49-ros2-ardupilot-navigation.rules",
        PROJECT_ROOT / "scripts/onboard/switch_navigation_mode.sh",
        PROJECT_ROOT / "system/udev/99-odin-usb.rules",
        PROJECT_ROOT / "scripts/lib/project_config.bash",
        PROJECT_ROOT / "scripts/lib/runtime_common.bash",
        PROJECT_ROOT / "config/aircraft/simulation/onboard.env",
    ):
        target = workspace / source.relative_to(PROJECT_ROOT)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(source.read_bytes())
        target.chmod(0o755 if source == ONBOARD_INSTALLER else 0o644)

    call_log = tmp_path / "calls.log"
    for name in ("build_onboard_control.sh", "scripts/onboard/start_onboard_control.sh"):
        stub = (deploy if name == "build_onboard_control.sh" else workspace) / name
        stub.parent.mkdir(parents=True, exist_ok=True)
        stub.write_text(
            '#!/usr/bin/env bash\nprintf "%s %s\\n" "$(basename "$0")" "$*" >> "$CALL_LOG"\n',
            encoding="utf-8",
        )
        stub.chmod(0o755)

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    (fake_bin / "systemctl").write_text(
        "#!/usr/bin/env bash\n"
        'printf "systemctl %s\\n" "$*" >> "$CALL_LOG"\n'
        '[[ "${1:-}" == "is-active" ]] && exit 3\n'
        '[[ "$4" == "User" ]] && id -un\n'
        '[[ "$4" == "WorkingDirectory" ]] && echo "$UNIT_WORKSPACE"\n'
        "exit 0\n",
        encoding="utf-8",
    )
    (fake_bin / "sudo").write_text(
        '#!/usr/bin/env bash\nprintf "sudo %s\\n" "$*" >> "$CALL_LOG"\n',
        encoding="utf-8",
    )
    (fake_bin / "systemctl").chmod(0o755)
    (fake_bin / "sudo").chmod(0o755)

    environment = os.environ.copy()
    environment.update(
        CALL_LOG=str(call_log),
        PATH=f"{fake_bin}:{environment['PATH']}",
    )
    result = subprocess.run(
        [str(deploy / ONBOARD_INSTALLER.name), "--install-only"],
        check=False,
        capture_output=True,
        text=True,
        env=environment,
    )

    assert result.returncode == 0, result.stderr
    calls = call_log.read_text(encoding="utf-8")
    assert "build_onboard_control.sh --verify" in calls
    assert "sudo install -m 0644" in calls
    assert "/etc/systemd/system/ros2-ardupilot-onboard.service" in calls
    assert "/etc/systemd/system/ros2-ardupilot-navigation-switch@.service" in calls
    assert "/etc/polkit-1/rules.d/49-ros2-ardupilot-navigation.rules" in calls
    assert "sudo systemctl daemon-reload" in calls
    assert "/etc/udev/rules.d/99-odin-usb.rules" in calls
    assert "sudo udevadm control --reload-rules" in calls
    assert "start_onboard_control.sh --check" not in calls
    assert "systemctl enable --now" not in calls
    assert "it was not enabled or started" in result.stdout

    # 在役飞机可单独安装重启入口，先校验服务归属，不能重装或启停原飞行栈。
    command = [str(deploy / ONBOARD_INSTALLER.name), "--install-restart-worker"]
    for directory in (tmp_path, workspace):
        call_log.write_text("")
        result = subprocess.run(command, env=dict(environment, UNIT_WORKSPACE=str(directory)),
                                capture_output=True, text=True, check=False)
        calls = call_log.read_text()
        if directory != workspace:
            assert result.returncode != 0
            assert "sudo" not in calls
            continue
        assert result.returncode == 0, result.stderr
        assert "ros2-ardupilot-navigation-switch@.service" in calls
        assert "49-ros2-ardupilot-navigation.rules" in calls
        assert "systemctl daemon-reload" in calls
        for forbidden in ("build_onboard_control", "udevadm", "systemctl start", "systemctl stop",
                          "systemctl enable", "/etc/systemd/system/ros2-ardupilot-onboard.service"):
            assert forbidden not in calls


def test_onboard_build_entry_is_portable_and_safe() -> None:
    """部署目录构建入口须复用部署助手，并明确不管理服务或发送飞行命令。"""
    assert os.access(ONBOARD_BUILD, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(ONBOARD_BUILD)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    help_result = subprocess.run(
        [str(ONBOARD_BUILD), "--help"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert help_result.returncode == 0, help_result.stderr
    assert "./src/onboard_control/deploy/build_onboard_control.sh" in help_result.stdout
    assert "--verify" in help_result.stdout

    script = ONBOARD_BUILD.read_text(encoding="utf-8")
    assert "src/onboard_control/deploy/onboard_workspace.sh" in script
    assert 'export ONBOARD_WORKSPACE="${project_root}"' in script
    assert "command=build" in script
    assert "command=verify" in script
    for forbidden in (
        "systemctl",
        "/cmd/arming",
        "/cmd/takeoff",
        "COMMAND_TAKEOFF",
    ):
        assert forbidden not in script


def test_runtime_discovery_resolves_ros_python_and_unique_serial(tmp_path) -> None:
    """常规 22.04/Humble 布局应无需编辑绝对路径即可被唯一解析。"""
    ros_root = tmp_path / "ros"
    humble_setup = ros_root / "humble" / "setup.bash"
    humble_setup.parent.mkdir(parents=True)
    humble_setup.write_text("export ROS_DISTRO=humble\n", encoding="utf-8")

    project_root = tmp_path / "checkout"
    project_python = project_root / ".venv" / "bin" / "python3"
    project_python.parent.mkdir(parents=True)
    project_python.write_text("#!/usr/bin/env sh\n", encoding="utf-8")
    project_python.chmod(0o755)

    dev_root = tmp_path / "dev"
    serial_target = dev_root / "ttyACM0"
    serial_target.parent.mkdir()
    serial_target.touch()
    stable_device = dev_root / "serial" / "by-id" / "flight-controller"
    stable_device.parent.mkdir(parents=True)
    stable_device.symlink_to(serial_target)

    command = textwrap.dedent(
        f"""
        source {RUNTIME_HELPERS!s}
        runtime_detect_ros_setup humble
        runtime_detect_python {project_root!s}
        runtime_detect_fcu_device
        """
    )
    environment = os.environ.copy()
    environment.update(
        ROS_INSTALL_ROOT=str(ros_root),
        RUNTIME_DEV_ROOT=str(dev_root),
    )
    result = run_bash(command, environment)

    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [
        str(humble_setup),
        str(project_python),
        str(stable_device),
    ]


def test_runtime_rejects_stale_onboard_install_versions(tmp_path) -> None:
    """源码接口升级后，启动器不得继续运行旧 install 中的二进制。"""
    project_root = tmp_path / "checkout"
    source_manifest = project_root / "src" / "guided_interfaces" / "package.xml"
    installed_manifest = (
        project_root
        / "install"
        / "guided_interfaces"
        / "share"
        / "guided_interfaces"
        / "package.xml"
    )
    source_manifest.parent.mkdir(parents=True)
    installed_manifest.parent.mkdir(parents=True)
    source_manifest.write_text(
        "<package><version>3.1.0</version></package>\n", encoding="utf-8"
    )
    installed_manifest.write_text(
        "<package><version>2.2.0</version></package>\n", encoding="utf-8"
    )

    command = (
        f"source {RUNTIME_HELPERS!s}; "
        f"runtime_verify_workspace_package_install {project_root!s} guided_interfaces"
    )
    stale = run_bash(command)
    assert stale.returncode != 0
    assert "source=3.1.0, installed=2.2.0" in stale.stderr

    installed_manifest.write_text(
        "<package><version>3.1.0</version></package>\n", encoding="utf-8"
    )
    current = run_bash(command)
    assert current.returncode == 0, current.stderr


def test_runtime_environment_file_exports_aircraft_overrides(tmp_path) -> None:
    """分步启动器读取的现场变量必须能被后续 ROS 子进程继承。"""
    environment_file = tmp_path / "onboard.env"
    environment_file.write_text(
        "ODIN_CV_BRIDGE_SETUP=/fixture/cv_bridge/local_setup.bash\n"
        "EXTNAV_OVERLAY_SETUP=/fixture/extnav/setup.bash\n"
        "ROS_DOMAIN_ID=42\n",
        encoding="utf-8",
    )
    command = textwrap.dedent(
        f"""
        set -u
        source {RUNTIME_HELPERS!s}
        runtime_source_environment_file {environment_file!s}
        bash -c 'printf "%s|%s|%s\\n" "$ODIN_CV_BRIDGE_SETUP" "$EXTNAV_OVERLAY_SETUP" "$ROS_DOMAIN_ID"'
        """
    )
    result = run_bash(command)

    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == (
        "/fixture/cv_bridge/local_setup.bash|/fixture/extnav/setup.bash|42"
    )


def test_ubuntu_2204_prefers_humble_when_both_distros_are_installed(
    tmp_path,
) -> None:
    """师兄的 22.04 主机即使残留另一发行版，也应自动使用 Humble。"""
    ros_root = tmp_path / "ros"
    for distro in ("humble", "jazzy"):
        setup = ros_root / distro / "setup.bash"
        setup.parent.mkdir(parents=True)
        setup.touch()
    os_release = tmp_path / "os-release"
    os_release.write_text('VERSION_ID="22.04"\n', encoding="utf-8")

    environment = os.environ.copy()
    environment.update(
        ROS_INSTALL_ROOT=str(ros_root),
        RUNTIME_OS_RELEASE_FILE=str(os_release),
        ROS_DISTRO="jazzy",
    )
    result = run_bash(
        f"source {RUNTIME_HELPERS!s}; runtime_detect_ros_setup",
        environment,
    )

    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == str(ros_root / "humble" / "setup.bash")


def test_runtime_discovery_rejects_ambiguous_serial_devices(tmp_path) -> None:
    """多个串口候选时必须安全失败，禁止自动猜测飞控。"""
    dev_root = tmp_path / "dev"
    stable_root = dev_root / "serial" / "by-id"
    stable_root.mkdir(parents=True)
    for name in ("controller-a", "controller-b"):
        target = dev_root / f"tty-{name}"
        target.touch()
        (stable_root / name).symlink_to(target)

    environment = os.environ.copy()
    environment["RUNTIME_DEV_ROOT"] = str(dev_root)
    result = run_bash(
        f"source {RUNTIME_HELPERS!s}; runtime_detect_fcu_device",
        environment,
    )

    assert result.returncode != 0
    assert "multiple stable serial devices" in result.stderr
    assert "refusing to guess" in result.stderr


def test_runtime_package_prefix_tracks_overlay_changes_without_ros_cli(tmp_path) -> None:
    """重复包优先采用当前 overlay；切换环境后不使用旧缓存，缺包返回失败。"""
    prefixes = [tmp_path / "overlay", tmp_path / "underlay"]
    for prefix in prefixes:
        marker = prefix / "share/ament_index/resource_index/packages/fixture_package"
        marker.parent.mkdir(parents=True)
        marker.touch()
    environment = dict(os.environ, AMENT_PREFIX_PATH=":".join(map(str, prefixes)))
    result = run_bash(
        f"source {RUNTIME_HELPERS!s}; "
        "ros2() { return 99; }; "
        "runtime_package_prefix fixture_package; "
        f"export AMENT_PREFIX_PATH={prefixes[1]}; "
        "runtime_package_prefix fixture_package; "
        "! runtime_package_prefix fixture_missing",
        environment,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == list(map(str, prefixes))


def test_runtime_discovery_finds_the_overlay_that_owns_a_package(tmp_path) -> None:
    """外部包应由 ament 索引反查 overlay，不依赖用户名或工作区名称。"""
    prefix = tmp_path / "renamed-workspace" / "install"
    marker = (
        prefix
        / "share"
        / "ament_index"
        / "resource_index"
        / "packages"
        / "fixture_portable_package"
    )
    marker.parent.mkdir(parents=True)
    marker.touch()
    setup = prefix / "setup.bash"
    setup.write_text("true\n", encoding="utf-8")

    environment = os.environ.copy()
    environment["RUNTIME_OVERLAY_SEARCH_ROOTS"] = str(tmp_path)
    result = run_bash(
        f"source {RUNTIME_HELPERS!s}; "
        "runtime_find_package_setup fixture_portable_package",
        environment,
    )

    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == str(setup)


def test_onboard_checkout_and_smoke_test_are_hardware_isolated() -> None:
    """轻量静态清单检查；运行时隔离由独立烟雾测试验证。"""
    script = WORKSPACE_SCRIPT.read_text(encoding="utf-8")

    for sparse_path in (
        "/.gitignore",
        "/src/guided_interfaces/",
        "/src/onboard_control/",
        "/drivers/",
        "/video_service/",
        "/scripts/onboard/start_onboard_correction.sh",
        "/scripts/onboard/stop_onboard_correction.sh",
        "/scripts/onboard/start_onboard_video.sh",
        "/scripts/onboard/stop_onboard_video.sh",
        "/scripts/onboard/components/",
        "/scripts/lib/",
        "/scripts/diagnostics/",
        "/scripts/onboard/start_onboard_control.sh",
        "/scripts/onboard/stop_onboard_control.sh",
    ):
        assert sparse_path in script
    assert "video_service/deploy/install_onboard_video_service.sh" in script
    assert "src/onboard_control/deploy/install_onboard_service.sh" in script
    assert '"${WORKSPACE_ROOT}/drivers/odin/build.sh"' in script
    assert "/ground_station_core/" not in script
    assert "/src/guided_sim/" not in script
    assert "/scripts/ground/start_ground_all.sh" not in script
    assert "/scripts/ground/start_ground_station.sh" not in script
    assert "sparse-checkout set --no-cone" not in script

    assert 'DEFAULT_SMOKE_DOMAIN_ID="231"' in script
    assert "SMOKE_DOMAIN_ID >= 1" in script
    assert "ROS_LOCALHOST_ONLY=1" in script
    assert "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" in script
    assert 'SMOKE_MAVROS_PREFIX="/_task08_smoke_mavros"' in script
    assert "^armed: false$" in script
    assert "setpoint_messages=0" in script

    # 部署助手不得包含解锁、起飞、强制覆盖或系统安装操作。
    for forbidden in (
        "/cmd/arming",
        "/cmd/takeoff",
        "COMMAND_TAKEOFF",
        "git reset",
        "git clean",
        "rm -rf",
        "sudo apt",
    ):
        assert forbidden not in script


@pytest.mark.parametrize("active,requested", [
    ("", "humble"), ("jazzy", "humble"), ("humble", "jazzy"),
])
def test_workspace_dependencies_use_resolved_distribution(tmp_path, active, requested):
    """Capture the actual build dependency list without installing or sourcing ROS."""
    for distro in ("humble", "jazzy"):
        (tmp_path / distro).mkdir()
        (tmp_path / distro / "setup.bash").write_text("exit 99\n")
    result = run_bash('''
source "$WORKSPACE_SCRIPT" --help >/dev/null
build_ensure_apt_packages() { printf '%s\\n' "$*"; }
build_ensure_correction_dependencies
''', dict(ONBOARD_WORKSPACE=str(tmp_path), WORKSPACE_SCRIPT=str(WORKSPACE_SCRIPT),
          ROS_INSTALL_ROOT=str(tmp_path), ROS_DISTRO=active, ONBOARD_ROS_DISTRO=requested))
    assert result.returncode == 0, result.stderr
    assert result.stdout.split() == ["pybind11-dev", f"ros-{requested}-pybind11-vendor"]


def test_build_and_test_include_the_same_native_interface_consumers(tmp_path) -> None:
    """以替身执行现有 build/test 函数，核对包集合而非源码缩进或出现次数。"""
    calls = tmp_path / "calls.log"
    for relative in ("drivers/odin/build.sh", ".venv/bin/python"):
        stub = tmp_path / relative
        stub.parent.mkdir(parents=True, exist_ok=True)
        stub.write_text('#!/bin/bash\n[[ "$TEST_PLANNER_READY" == 1 ]] || exit 1\n'
                        + ('[[ "$ONBOARD_ROS_DISTRO" == jazzy ]] || exit 1\n'
                           if relative.startswith("drivers/") else "")
                        + 'printf "%s\\n" "$*" >> "$CALL_LOG"\n')
        stub.chmod(0o755)
    environment = dict(os.environ, ONBOARD_WORKSPACE=str(tmp_path),
                       WORKSPACE_SCRIPT=str(WORKSPACE_SCRIPT), CALL_LOG=str(calls),
                       ONBOARD_ROS_DISTRO="jazzy")
    result = run_bash('''
set -e
source "$WORKSPACE_SCRIPT" --help >/dev/null
# All external operations are replaced before invoking the original functions.
export ONBOARD_ROS_DISTRO=not-the-resolved-distro
source_underlay() { export TEST_PLANNER_READY=0; }
source_planner_overlay() { export TEST_PLANNER_READY=1; }
source_overlay() { :; }
require_command() { :; }
validate_workspace_layout() { :; }
build_ensure_control_dependencies() { :; }
build_ensure_correction_dependencies() { :; }
colcon() { printf '%s\\n' "$*" >> "$CALL_LOG"; }
build_workspace
test_workspace
''', environment)
    assert result.returncode == 0, result.stderr
    commands = [shlex.split(line) for line in calls.read_text().splitlines()]
    consumers = {}
    for command in commands:
        if command[:2] != ["-m", "colcon"]:
            continue
        start = command.index("--packages-select") + 1
        stop = next((i for i in range(start, len(command))
                     if command[i].startswith("--")), len(command))
        consumers[command[2]] = set(command[start:stop])
        base = command.index("--base-paths") + 1
        assert {"src", "correction_service"} <= set(command[base:start - 1])
    expected = {"guided_interfaces", "correction_interfaces", "correction_native",
                "onboard_control", "correction_service", "avoidance_bridge"}
    assert consumers["build"] == consumers["test"]
    assert expected <= consumers["build"]
    # Freeze original order, option boundaries and result invocation before sharing the lists.
    selection = ("--base-paths src correction_service --packages-select guided_interfaces "
                 "correction_interfaces correction_native onboard_control correction_service "
                 "avoidance_bridge").split()
    assert commands == [
        [],  # Odin builder has no arguments.
        ["-m", "colcon", "build", *selection, "--cmake-force-configure", "--cmake-args",
         "-DCMAKE_BUILD_TYPE=Release", "-DAMENT_CMAKE_SYMLINK_INSTALL=OFF",
         f"-DPython3_EXECUTABLE={tmp_path}/.venv/bin/python"],
        ["-m", "colcon", "test", *selection, "--event-handlers", "console_direct+"],
        ["test-result", "--verbose"],
    ]


def test_onboard_dependency_error_stops_before_ros_probes(tmp_path):
    """A missing development library must stop the original full check at its first failure."""
    result = run_bash('''
source "$WORKSPACE_SCRIPT" --help >/dev/null
source_underlay() { :; }
require_command() { :; }
pkg-config() { echo "$*"; return 9; }
ros2() { exit 99; }
check_dependencies
''', dict(os.environ, ONBOARD_WORKSPACE=str(tmp_path), WORKSPACE_SCRIPT=str(WORKSPACE_SCRIPT)))
    assert result.returncode == 1
    assert result.stdout == "--exists opencv4 pcl_common yaml-cpp libusb-1.0 openssl\n"
    assert result.stderr == ("[onboard-workspace] ERROR: Odin development libraries are missing; "
                             "run setup_onboard_dependencies.sh\n")


def test_independent_bridge_build_uses_two_workspaces_in_order(tmp_path):
    """Run only temporary shell substitutes for ROS, dependency installation and colcon."""
    planner = tmp_path / "planner"
    library = tmp_path / "scripts/lib"
    library.mkdir(parents=True)
    (library / "runtime_common.bash").write_text(textwrap.dedent("""
        runtime_detect_ros_setup() { echo fake; }
        runtime_source_setup() { echo "setup $1"; }
        dpkg-query() { echo 'install ok installed'; }
        colcon() { echo "$PWD $*"; }
    """))
    (library / "build_dependencies.bash").write_text(
        (PROJECT_ROOT / "scripts/lib/build_dependencies.bash").read_text())

    def invoke():
        return subprocess.run(
            ["/bin/bash", DEPLOY_DIR / "build_avoidance.sh"], text=True, capture_output=True,
            env={"ONBOARD_WORKSPACE": str(tmp_path), "AVOIDANCE_WORKSPACE": str(planner),
                 "PATH": str(tmp_path)},
        )

    missing = invoke()
    assert missing.returncode == 1
    assert missing.stdout == "setup fake\n"
    assert missing.stderr == f"Missing standalone planner checkout: {planner}\n"
    for package in ("path_planning", "path_searching"):
        (planner / package).mkdir(parents=True)
    result = invoke()
    assert result.returncode == 0, result.stderr
    flags = ("--parallel-workers 2 --cmake-force-configure --cmake-args "
             "-DCMAKE_BUILD_TYPE=Release -DAMENT_CMAKE_SYMLINK_INSTALL=OFF")
    assert result.stdout.splitlines() == [
        "setup fake",
        f"{planner} build --base-paths path_searching path_planning "
        f"--packages-select path_searching path_planning {flags}",
        f"setup {planner}/install/setup.bash",
        f"{tmp_path} build --base-paths src --packages-select guided_interfaces "
        f"correction_interfaces avoidance_bridge onboard_control guided_sim {flags}",
        "Native avoidance and consuming controller build complete; no component was started.",
    ]


@pytest.mark.integration
def test_onboard_smoke_stays_disconnected_and_emits_no_setpoint() -> None:
    """执行真实隔离节点，验证未连接、未解锁且没有姿态输出消息。"""
    environment = dict(os.environ, ONBOARD_WORKSPACE=str(PROJECT_ROOT),
                       ONBOARD_ROS_DISTRO="jazzy", ONBOARD_SMOKE_DOMAIN_ID="231")
    result = subprocess.run(
        ["bash", str(WORKSPACE_SCRIPT), "smoke"], env=environment,
        capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "fcu_connected=false, armed=false, setpoint_messages=0" in result.stdout


def test_onboard_runtime_dependencies_and_service_template_are_portable() -> None:
    """运行依赖必须声明，生产模板须执行四组件入口且不写死用户路径。"""
    package_root = ElementTree.parse(
        PROJECT_ROOT / "src" / "onboard_control" / "package.xml"
    ).getroot()
    runtime_dependencies = {
        node.text for node in package_root.findall("exec_depend")
    }
    assert {"ament_index_python", "launch", "launch_ros"} <= runtime_dependencies

    service = (PROJECT_ROOT / "system/systemd/ros2-ardupilot-onboard.service").read_text(
        encoding="utf-8"
    )
    assert "User=ONBOARD_USER" in service
    assert "/opt/ros/jazzy" not in service
    assert "WorkingDirectory=ONBOARD_WORKSPACE_PATH" in service
    assert '${ONBOARD_WORKSPACE}/scripts/onboard/start_onboard_control.sh' in service
    assert "mavros.service" not in service
    assert "systemd-time-wait-sync.service" not in service
    assert "time-sync.target" not in service
    assert "After=network-online.target" in service
    assert "/etc/ros2-ardupilot" not in service


def test_integrated_start_supervises_all_four_components_without_flight_commands() -> None:
    """一键入口须复用实机参数、拒绝重复进程并只做只读就绪检查。"""
    assert os.access(INTEGRATED_START, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(INTEGRATED_START)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    script = INTEGRATED_START.read_text(encoding="utf-8")
    for command in (
        'ros2 launch "${mavros_launch}"',
        "ros2 launch odin_ros_driver odin1_ros2.launch.py",
        "ros2 run extnav_bridge extnav_to_vision_pose",
        "ros2 launch onboard_control control.launch.py",
    ):
        assert command in script
    for parameter in (
        "runtime_detect_fcu_device",
        "MAVROS_FCU_BAUD:-460800",
        '--params-file "${ODIN_EXTRINSICS_FILE}"',
    ):
        assert parameter in script

    extrinsics = yaml.safe_load((PROJECT_ROOT / "config/aircraft/simulation/odin_extrinsics.yaml").read_text())
    assert extrinsics["/**"]["ros__parameters"] == {
        "auto_installation": False,
        "roll_cam": 0.0, "pitch_cam": 0.0, "yaw_cam": 0.0,
        "odin_x": 0.10, "odin_y": -0.04, "odin_z": 0.05,
    }
    assert extrinsics["/extnav_to_vision_pose"]["ros__parameters"] == {
        "vision_rate_hz": 40.0, "ctrl_rate_hz": 100.0,
        "odom_topic": "/odin1/odometry_highfreq",
    }

    assert 'export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"' in script
    assert "runtime_detect_ros_setup" in script
    assert 'odin_source_project_overlay "${project_root}"' in script
    assert '"config_file:=${odin_config_file}"' in script
    assert "runtime_ensure_package odin_ros_driver" not in script
    assert "runtime_ensure_package extnav_bridge" in script
    assert 'project_config_load "${project_root}"' in script
    assert "/etc/ros2-ardupilot" not in script
    assert "--check" in script
    assert "refusing to create duplicate flight-stack processes" in script
    assert "kill -INT -- \"-${pid}\"" in script
    assert "m.message_rates_configured" in script
    assert "m.local_position_valid" in script
    assert "runtime_verify_workspace_package_install" in script
    assert "--no-daemon" in script
    assert "--qos-reliability best_effort" in script
    assert "guided_interfaces/msg/ControlStatus" in script

    for forbidden in (
        "/home/xld",
        "/dev/ttyTHS1",
        'humble_setup="/opt/ros/humble',
        "/cmd/arming",
        "/cmd/takeoff",
        "COMMAND_TAKEOFF",
        "set_gp_origin",
        "FlightCommand",
    ):
        assert forbidden not in script


@pytest.mark.parametrize("options", [(), ("--skip-service",)], ids=["operator", "manual-navigation"])
def test_integrated_stop_cleans_managed_and_manual_flight_stack_processes(tmp_path, options) -> None:
    """停止旧飞行栈和私有后代，保留手工导航切换任务、日志进程和停机脚本自身。"""
    assert os.access(INTEGRATED_STOP, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(INTEGRATED_STOP)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    script = INTEGRATED_STOP.read_text(encoding="utf-8")
    result, calls = stop_stack(INTEGRATED_STOP, tmp_path, *options)
    assert result.returncode == 0, result.stderr
    if not options:
        assert calls.pop(0) == "stop ros2-ardupilot-onboard.service"
    assert sorted(calls) == [
        "-INT 11201", "-INT 11202", "-INT 11203", "-INT 11207", "-INT 11208",
        "-INT 11209", "-INT 11210", "-INT 11219", "-INT 11220", "-INT 11222",
        "-KILL 11202", "-TERM 11202",
    ]
    for forbidden in (
        "/cmd/arming",
        "/cmd/takeoff",
        "COMMAND_TAKEOFF",
        "pkill -f ros2",
    ):
        assert forbidden not in script


def test_synced_split_launchers_and_local_ground_launcher_are_well_scoped() -> None:
    """分步脚本须完整，地面一键入口不得包含机载或飞行操作。"""
    assert {
        path.name for path in DRONE_START_DIRECTORY.glob("*.sh")
    } == {
        "start_link.sh",
        "start_mavros.sh",
        "start_odin.sh",
        "start_extnav.sh",
    }

    for launcher_name in ("start_odin.sh", "start_extnav.sh"):
        launcher = DRONE_START_DIRECTORY / launcher_name
        assert os.access(launcher, os.X_OK)
        text = launcher.read_text(encoding="utf-8")
        assert 'project_config_load "${project_root}"' in text
        assert "ROS_AUTOMATIC_DISCOVERY_RANGE" in text

    for obsolete_name in (
        "start_all.sh",
        "start_drone.sh",
        "start_ground.sh",
        "check.sh",
        "start_drone_all.sh",
        "stop_onboard_service.sh",
        "setup_project.sh",
    ):
        assert not (PROJECT_ROOT / obsolete_name).exists()

    assert os.access(GROUND_START, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(GROUND_START)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    script = GROUND_START.read_text(encoding="utf-8")
    assert 'GROUND_STATION_HARDWARE_DOMAIN_ID:-0' in script
    assert 'export ROS_DOMAIN_ID="$((10#${hardware_domain}))"' in script
    assert "unset ROS_LOCALHOST_ONLY" in script
    assert "ROS_AUTOMATIC_DISCOVERY_RANGE" in script
    assert 'ground_station.py" "$@"' in script
    assert "runtime_detect_ros_setup" in script
    assert "runtime_detect_python" in script
    assert "/home/nvidia" not in script
    assert "/opt/ros/jazzy" not in script
    for forbidden in (
        "/dev/ttyTHS1",
        "mavros apm.launch",
        "odin_ros_driver",
        "extnav_bridge",
        "/cmd/arming",
        "/cmd/takeoff",
    ):
        assert forbidden not in script


def test_ground_setup_is_checkout_relative_and_never_contacts_hardware() -> None:
    """完整地面站入口应自动构建本检出，且不接触 MAVROS、串口或飞行命令。"""
    assert os.access(GROUND_SETUP, os.X_OK)
    syntax = subprocess.run(
        ["bash", "-n", str(GROUND_SETUP)],
        check=False,
        capture_output=True,
        text=True,
    )
    assert syntax.returncode == 0, syntax.stderr

    script = GROUND_SETUP.read_text(encoding="utf-8")
    assert "runtime_detect_ros_setup" in script
    assert 'project_root}/.venv' in script
    assert '"${GROUND_BUILD_PACKAGES[@]}"' in script
    assert "onboard_workspace.sh" not in script
    assert "--symlink-install" not in script
    assert "ground_station.py --check-environment" in script
    assert "[ground-setup]" in script
    for media_dependency in (
        "ffmpeg",
        "ffprobe",
        "v4l2-ctl",
        "/usr/local/bin/mediamtx",
        '"${mediamtx_binary}" --version',
        "video_service/README.md",
    ):
        assert media_dependency in script
    for forbidden in (
        "/home/nvidia",
        "/home/xld",
        "/opt/ros/jazzy",
        "/opt/ros/humble",
        "mavros apm.launch",
        "/cmd/arming",
        "/cmd/takeoff",
        "systemctl enable",
        "install_onboard_service.sh",
        "install_onboard_video_service.sh",
    ):
        assert forbidden not in script


def test_ground_station_separates_sitl_telemetry_dependencies() -> None:
    """隔离遥测随 SITL 原生构建，不额外安装 Python 协议库。"""
    def packages(path):
        lines = (PROJECT_ROOT / path).read_text().splitlines()
        return {Requirement(line).name.lower() for line in lines if line and not line.startswith("#")}

    assert packages("requirements-gui.txt") == {"pyside6", "websockets", "pyyaml", "av"}
    assert not (PROJECT_ROOT / "visual_simulation/sitl/requirements.txt").exists()


def test_ground_setup_only_needs_built_in_preview_dependencies(tmp_path) -> None:
    """用命令替身区分无 Git 宿主部署和按需构建的隔离飞行栈。"""
    def write_script(relative: str, content: str):
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("#!/bin/bash\n" + textwrap.dedent(content), encoding="utf-8")
        path.chmod(0o755)
        return path

    setup = write_script("scripts/ground/setup_ground_station.sh", GROUND_SETUP.read_text())
    preview_build = "scripts/ground/build_free_flight.sh"
    write_script(preview_build, (PROJECT_ROOT / preview_build).read_text())
    write_script("scripts/lib/runtime_common.bash", """
        runtime_source_environment_file() { :; }
        runtime_detect_ros_setup() { echo fake; }
        runtime_source_setup() { export ROS_DISTRO="$DISTRO"; }
        dpkg-query() { echo 'install ok installed'; }
        ros2() {
            echo "$3" >> "$PROBES"
            [[ "$3" != "$MISSING" ]]
        }
    """)
    write_script("scripts/lib/build_dependencies.bash",
                 (PROJECT_ROOT / "scripts/lib/build_dependencies.bash").read_text() + """
        build_ensure_apt_packages() { echo "apt $*"; }
    """)
    python = write_script(".venv/bin/python3", """
        set -e
        if [[ "$*" == "ground_station.py --check-environment" ]]; then
            [[ "$ROS_DOMAIN_ID" == 231 && "$ROS_AUTOMATIC_DISCOVERY_RANGE" == LOCALHOST ]]
        else
            [[ "$ROS_DOMAIN_ID" == 37 && "$ROS_AUTOMATIC_DISCOVERY_RANGE" == SUBNET ]]
        fi
        [[ "$GROUND_STATION_HARDWARE_DOMAIN_ID" == 37 ]]
        echo "$*"
        if [[ "$*" == "-m colcon test "* && "$*" == *" --return-code-on-test-failure "* ]]; then
            exit "$TEST_STATUS"
        fi
    """)
    (python.parent / "python").symlink_to(python)
    write_script("visual_simulation/build_sitl.sh", 'echo "build_sitl.sh $*"')
    # 限定 PATH，确保测试不会调用真实安装器、系统 Python 或 ROS。
    commands = tmp_path / "bin"
    commands.mkdir()
    (commands / "dirname").symlink_to("/usr/bin/dirname")
    (commands / "bash").symlink_to("/bin/bash")
    write_script("bin/nproc", "echo 6")
    for name in ("colcon", "cmake", "g++", "python3", "ffmpeg", "ffprobe", "v4l2-ctl", "mediamtx"):
        (commands / name).symlink_to("/bin/true")

    probes = tmp_path / "probes"

    def run_setup(*args: str, missing: str = "", distro: str = "jazzy", test_status: int = 0):
        probes.write_text("")
        return subprocess.run(
            ["/bin/bash", str(setup), *args], capture_output=True, text=True, check=False,
            env={"PATH": str(commands), "PROBES": str(probes), "MISSING": missing, "DISTRO": distro,
                 "TEST_STATUS": str(test_status),
                 "ROS_DOMAIN_ID": "37", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET",
                 "GROUND_STATION_HARDWARE_DOMAIN_ID": "37"},
        )

    result = run_setup("--ui", "ground_station", missing="rviz2")
    assert result.returncode == 0, result.stderr
    ground = set(probes.read_text().splitlines())
    assert {"tf2_ros", "tf2_geometry_msgs", "geographic_msgs", "visualization_msgs"} <= ground
    assert ground.isdisjoint({"rviz2", "pcl_conversions", "mavros", "mavros_extras", "libmavconn"})
    assert "libeigen3-dev" in result.stdout and "pybind11-dev" in result.stdout
    assert "nlohmann-json3-dev" not in result.stdout and "iproute2" not in result.stdout
    assert "ground_station.py --check-environment" in result.stdout
    assert "build_sitl.sh" not in result.stdout
    assert "sitl/requirements.txt" not in result.stdout
    isolated = run_setup("--with-sitl")
    assert isolated.returncode == 0, isolated.stderr
    assert "sitl/requirements.txt" not in isolated.stdout and "pymavlink" not in isolated.stdout
    flight = set(probes.read_text().splitlines()) - ground
    assert {"libmavconn", "mavros", "mavros_extras", "mavros_msgs"} <= flight
    assert "pcl_conversions" not in flight
    assert "nlohmann-json3-dev" in isolated.stdout and "iproute2" in isolated.stdout
    assert "build_sitl.sh --source\n-m visual_simulation.sitl.versions\n" in isolated.stdout
    failed = run_setup("--with-sitl", test_status=1)
    assert failed.returncode == 1
    assert "ground_station.py --check-environment" not in failed.stdout and "build_sitl.sh" not in failed.stdout
    assert "start_ground_station.sh" in result.stdout and "v5" not in result.stdout.lower()
    assert run_setup("--with-sitl", missing="mavros").returncode == 1
    assert run_setup("--with-sitl", distro="humble").returncode == 1
    assert run_setup("--ui", "v5", missing="tf2_ros").returncode == 1
    default = run_setup(missing="mavros", distro="humble")
    assert default.returncode == 0, default.stderr
    assert set(probes.read_text().splitlines()) == ground
    missing = run_setup(missing="tf2_ros")
    assert missing.returncode == 1
    assert missing.stderr.splitlines() == [
        "[ground-setup] missing ROS packages: tf2_ros",
        "[ground-setup] install their jazzy packages after review, then rerun",
    ]
    assert run_setup("--ui", "legacy").returncode == 2
    assert not probes.read_text()
    selection = ("--base-paths src correction_service "
                 "--packages-select guided_interfaces correction_interfaces guided_sim "
                 "correction_native correction_service")
    for completed in (result, default, isolated):
        assert "-m pip install -r requirements-gui.txt" in completed.stdout
        assert "-m visual_simulation.flight_log.build" in completed.stdout
        assert [line for line in completed.stdout.splitlines() if line.startswith("-m colcon")] == [
            f"-m colcon build {selection} --parallel-workers 6 --cmake-args "
            f"-DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE={tmp_path}/.venv/bin/python3",
            f"-m colcon test {selection} --return-code-on-test-failure --event-handlers console_direct+",
        ]
    assert run_setup("--ui", "unknown").returncode == 2
    assert not probes.read_text()

    package = ElementTree.parse(PROJECT_ROOT / "src/guided_sim/package.xml")
    dependencies = {node.text for node in package.findall("exec_depend")}
    assert {"tf2_ros", "sensor_msgs", "visualization_msgs"} <= dependencies
    assert dependencies.isdisjoint({"robot_state_publisher", "rviz2"})
