"""Exercise the offline build plans and source diagnostics without launching ROS."""

from pathlib import Path
import shlex
import shutil
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[2]
PLAN = ROOT / "scripts/diagnostics/runtime_plan.sh"


@pytest.mark.parametrize("role,selection", [
    ("ground", "guided_interfaces correction_interfaces guided_sim"),
    ("onboard", "guided_interfaces correction_interfaces onboard_control"),
    ("bridge", "guided_interfaces correction_interfaces avoidance_bridge"),
    ("camera", "correction_interfaces correction_native correction_service"),
    ("full", "guided_interfaces correction_interfaces correction_native onboard_control "
             "correction_service avoidance_bridge"),
])
def test_offline_roles_print_only_matching_build_and_test_commands(tmp_path, role, selection):
    """No provisioned checkout, planner, apt, colcon, hardware or active ROS is required."""
    (tmp_path / "dirname").symlink_to("/usr/bin/dirname")
    env = {"PATH": str(tmp_path), "HOME": str(tmp_path), "ROS_DISTRO": "jazzy"}
    result = subprocess.run(["/bin/bash", PLAN, role, "--ros-distro", "humble"], env=env,
                            cwd=tmp_path, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert set(tmp_path.iterdir()) == {tmp_path / "dirname"}
    commands = [shlex.split(line) for line in result.stdout.splitlines() if not line.startswith("#")]
    base_paths = ["src"] if role not in {"camera", "full"} else ["src", "correction_service"]
    for action, command in zip(("build", "test"), commands, strict=True):
        assert command[:5] == [str(ROOT / ".venv/bin/python"), "-m", "colcon", action, "--base-paths"]
        assert command[5:command.index("--packages-select")] == base_paths
        start = command.index("--packages-select") + 1
        assert command[start:command.index("--cmake-force-configure" if action == "build"
                                           else "--event-handlers")] == selection.split()
    assert ("path_planning" in result.stdout) == (role in {"bridge", "full"})
    assert ("tf2_ros" in result.stdout) == (role == "ground")
    assert "rviz2" not in result.stdout and "robot_state_publisher" not in result.stdout
    assert ("ros-humble-pybind11-vendor" in result.stdout) == (role in {"camera", "full"})
    assert "ros-jazzy-pybind11-vendor" not in result.stdout


@pytest.mark.parametrize("ubuntu,distro", [("22.04", "humble"), ("24.04", "jazzy")])
def test_detection_precedes_dependency_selection_without_sourcing_setups(tmp_path, ubuntu, distro):
    """The ROS version must come from the final choice, even in a fresh shell."""
    release = tmp_path / "os-release"
    release.write_text(f'VERSION_ID="{ubuntu}"\n')
    for name in ("jazzy", "humble"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "setup.bash").write_text("echo unexpected >&2; exit 99\n")
    result = subprocess.run(
        ["/bin/bash", PLAN, "camera"], capture_output=True, text=True,
        env={"ROS_INSTALL_ROOT": str(tmp_path), "RUNTIME_OS_RELEASE_FILE": str(release)},
    )
    assert result.returncode == 0, result.stderr
    assert f"ros-{distro}-pybind11-vendor" in result.stdout
    assert not result.stderr


@pytest.mark.parametrize("role,variable", [("ground", "GROUND_STATION_ROS_DISTRO"),
                                           ("full", "ONBOARD_ROS_DISTRO")])
def test_role_distribution_precedes_host_default_but_not_explicit_option(tmp_path, role, variable):
    """Print a Humble plan on a Jazzy-default host without evaluating either setup."""
    release = tmp_path / "os-release"
    release.write_text('VERSION_ID="24.04"\n')
    for name in ("jazzy", "humble"):
        write(tmp_path / name / "setup.bash", "exit 99\n")
    for flags, expected in [((), "humble"), (("--ros-distro", "jazzy"), "jazzy")]:
        result = subprocess.run(
            ["/bin/bash", PLAN, role, *flags], capture_output=True, text=True,
            env={"ROS_INSTALL_ROOT": str(tmp_path), "RUNTIME_OS_RELEASE_FILE": str(release),
                 variable: "humble"},
        )
        assert result.returncode == 0, result.stderr
        assert f"ROS={expected} " in result.stdout


@pytest.mark.parametrize("args", [[], ["other"], ["full", "--ros-distro"], ["bridge", "--apply"],
                                 ["camera", "--ros-distro", "unknown"]])
def test_invalid_plan_never_prints_a_command(args):
    """Unknown roles and flags cannot fall through to the full build."""
    result = subprocess.run(["/bin/bash", PLAN, *args], text=True, capture_output=True)
    assert result.returncode == 2
    assert "Usage:" in result.stderr
    assert not result.stdout


@pytest.fixture
def checkout(tmp_path):
    """No overlay, Python module, tool or service in the fake checkout may be executed."""
    root = tmp_path / "custom home" / "checkout"
    for relative in ("scripts/diagnostics/runtime_plan.sh", "scripts/diagnostics/runtime_sources.py",
                     "scripts/lib/build_dependencies.bash", "scripts/lib/runtime_common.bash"):
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / relative, path)
    binary = root / ".venv/bin"
    binary.mkdir(parents=True)
    (binary / "python").symlink_to(ROOT / ".venv/bin/python")
    (binary / "dirname").symlink_to("/usr/bin/dirname")
    for command in ("mediamtx", "ffmpeg", "ffprobe", "v4l2-ctl"):
        executable(binary / command)
    for module in ("sitecustomize", "PySide6", "rclpy"):
        write(root / "trap" / f"{module}.py", "raise RuntimeError('module executed')")
    return root


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(data)


def executable(path):
    write(path, "#!/bin/bash\necho unexpected > \"$HOME/launched\"; exit 98\n")
    path.chmod(0o755)


def package(root, name, *, install="install", version="1.2.3"):
    """Make a real ament marker and representative generated module, never an active overlay."""
    prefix = root / install / name
    write(prefix / "share/ament_index/resource_index/packages" / name, "")
    write(prefix / "share" / name / "package.xml",
          f"<package><name>{name}</name><version>{version}</version></package>")
    source = root / "src" / name
    if name == "correction_service":
        source = root / name
    write(source / "package.xml", f"<package><name>{name}</name><version>1.2.3</version></package>")
    message = {"guided_interfaces": "_control_status", "correction_interfaces": "_correction_status"}
    if name in message:
        for relative in ("__init__.py", "msg/__init__.py", f"msg/{message[name]}.py"):
            write(prefix / "python" / name / relative, "raise RuntimeError('module executed')")
    return prefix


def check(root, role, prefixes, *, python_paths=None, **extra):
    paths = [p / "python" for p in prefixes] if python_paths is None else python_paths
    result = subprocess.run(
        ["/bin/bash", root / "scripts/diagnostics/runtime_plan.sh", role, "--check"],
        cwd=root, text=True, capture_output=True,
        env={"HOME": str(root), "PATH": str(root / ".venv/bin"), "ROS_DISTRO": "jazzy",
             "AMENT_PREFIX_PATH": ":".join(map(str, prefixes)),
             "PYTHONPATH": ":".join(map(str, [root / "trap", *paths])),
             "PRIVATE_TOKEN": "unrelated-secret", **extra},
    )
    assert "unrelated-secret" not in result.stdout + result.stderr
    assert "module executed" not in result.stdout + result.stderr
    assert not (root / "launched").exists()
    return result


def test_ground_checks_selected_prefix_and_generated_python_independently(checkout):
    """A same-version overlay and a stale Python path are separate failures."""
    packages = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "guided_sim", "tf2_ros")]
    good = check(checkout, "ground", packages)
    assert good.returncode == 0, good.stderr
    assert f"{packages[0]}/python/guided_interfaces/msg/_control_status.py" in good.stdout
    assert "odin" not in good.stdout
    assert "rviz2" not in good.stdout and "robot_state_publisher" not in good.stdout
    shadow = package(checkout, "guided_interfaces", install="other")
    wrong = check(checkout, "ground", [shadow, *packages])
    assert wrong.returncode == 1
    assert "guided_interfaces" in wrong.stderr and "prefix" in wrong.stderr
    wrong_python = check(checkout, "ground", [*packages, shadow],
                         python_paths=[p / "python" for p in [shadow, *packages]])
    assert wrong_python.returncode == 1
    assert "_control_status" in wrong_python.stderr
    absent = check(checkout, "ground", packages[:-1])
    assert absent.returncode == 1 and "tf2_ros" in absent.stderr
    other = check(checkout, "ground", packages, GROUND_STATION_PYTHON="/usr/bin/python3")
    assert other.returncode == 1 and "GROUND_STATION_PYTHON" in other.stderr


def test_bridge_reports_missing_planner_without_running_build(checkout):
    """Only the dedicated bridge role needs a planner for this narrow package set."""
    packages = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "avoidance_bridge")]
    executable(packages[-1] / "lib/avoidance_bridge/avoidance_bridge_node")
    missing = check(checkout, "bridge", packages)
    assert missing.returncode == 1
    assert missing.stderr.splitlines() == ["[runtime-sources] path_planning: missing ament prefix"]
    packages.append(package(checkout, "path_planning", install="planner/install"))
    found = check(checkout, "bridge", packages, AVOIDANCE_WORKSPACE=str(checkout / "planner"))
    assert found.returncode == 0, found.stderr
    mismatch = check(checkout, "bridge", packages, ONBOARD_ROS_DISTRO="humble")
    assert mismatch.returncode == 1 and "ONBOARD_ROS_DISTRO" in mismatch.stderr


def test_explicit_bridge_and_identity_fallback_are_visible(checkout):
    """An existing unrelated overlay must not hide a different selected bridge."""
    prefixes = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "onboard_control", "mavros")]
    prefixes.append(package(checkout, "odin_ros_driver", install="drivers/odin/install"))
    bridge = package(checkout, "extnav_bridge", install="independent/install")
    prefixes.append(bridge)
    for prefix, name in [(prefixes[2], "onboard_control_node"), (prefixes[3], "mavros_node"),
                         (prefixes[4], "host_sdk_sample"), (bridge, "extnav_to_vision_pose"),
                         (bridge, "extnav_to_vision_pose_identity")]:
        executable(prefix / "lib" / prefix.name / name)
    selected = bridge.parent / "setup.bash"
    executable(selected)
    result = check(checkout, "onboard", prefixes, EXTNAV_OVERLAY_SETUP=str(selected))
    assert result.returncode == 0, result.stderr
    assert "identity-only" in result.stdout and "path_planning" not in result.stdout
    assert str(prefixes[2] / "lib/onboard_control/onboard_control_node") in result.stdout
    other = checkout / "other/install/setup.bash"
    executable(other)
    wrong = check(checkout, "onboard", prefixes, EXTNAV_OVERLAY_SETUP=str(other))
    assert wrong.returncode == 1 and "extnav_bridge" in wrong.stderr
    missing = check(checkout, "onboard", prefixes, EXTNAV_OVERLAY_SETUP=str(selected.parent / "absent"))
    assert missing.returncode == 1 and "unreadable EXTNAV_OVERLAY_SETUP" in missing.stderr
    executable(bridge / "lib/extnav_bridge/extnav_to_vision_pose_native")
    native = check(checkout, "onboard", prefixes, EXTNAV_OVERLAY_SETUP=str(selected))
    assert native.returncode == 0 and "dynamic dependencies unverified" in native.stdout
    stale = package(checkout, "onboard_control", version="0.0.1")
    assert stale in prefixes
    result = check(checkout, "onboard", prefixes)
    assert result.returncode == 1 and "0.0.1" in result.stderr and "1.2.3" in result.stderr


def test_camera_reports_each_reader_and_native_source_without_imports(checkout):
    """Source and installed readers can resolve different camera modules under one interpreter."""
    prefixes = [package(checkout, name) for name in (
        "correction_interfaces", "correction_native", "correction_service")]
    executable(prefixes[2] / "lib/correction_service/correction_node")
    native = prefixes[1] / "python/_correction_native.so"
    write(native, "not loadable")
    installed = prefixes[2] / "python/correction_service"
    source = checkout / "correction_service/correction_service"
    for directory in (installed, source):
        write(directory / "__init__.py", "raise RuntimeError('module executed')")
        write(directory / "shared_camera.py", "raise RuntimeError('module executed')")
    result = check(checkout, "camera", prefixes)
    assert result.returncode == 0, result.stderr
    assert f"reader=correction module={installed}/shared_camera.py" in result.stdout
    for reader in ("line_follow", "downcam", "record_downcam"):
        assert f"reader={reader} module={source}/shared_camera.py" in result.stdout
    assert result.stdout.count(f"native={native}") == 4
    write(installed / "shared_camera.py", "# older installed version")
    stale = check(checkout, "camera", prefixes)
    assert stale.returncode == 1 and "shared_camera.py" in stale.stderr
    native.unlink()
    missing = check(checkout, "camera", prefixes)
    assert missing.returncode == 1 and "_correction_native" in missing.stderr
