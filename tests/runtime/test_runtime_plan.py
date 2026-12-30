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
    elif name == "odin_ros_driver":
        source = root / "drivers/odin/src" / name
    elif name == "path_planning":
        source = prefix.parent.parent / name
    write(source / "package.xml", f"<package><name>{name}</name><version>1.2.3</version></package>")
    interfaces = {
        "guided_interfaces": [("msg", "ControlStatus", "_control_status"),
                              ("msg", "AvoidanceResult", "_avoidance_result"),
                              ("srv", "ExecuteWaypoints", "_execute_waypoints"),
                              ("srv", "SetVideoState", "_set_video_state")],
        "correction_interfaces": [("msg", "CorrectionStatus", "_correction_status"),
                                  ("msg", "TagObservation", "_tag_observation"),
                                  ("srv", "SetCorrection", "_set_correction"),
                                  ("srv", "ConfigureTags", "_configure_tags")],
    }
    for kind, interface, module in interfaces.get(name, []):
        write(source / kind / f"{interface}.{kind}", "# synthetic")
        for relative in ("__init__.py", f"{kind}/__init__.py", f"{kind}/{module}.py"):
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
    assert f"{packages[0]}/python/guided_interfaces/srv/_execute_waypoints.py" in good.stdout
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
    for relative in ("msg/_avoidance_result.py", "srv/_execute_waypoints.py", "srv/_set_video_state.py"):
        (packages[0] / "python/guided_interfaces" / relative).unlink()
    missing = check(checkout, "ground", packages)
    assert missing.returncode == 1
    for required in ("_execute_waypoints", "_avoidance_result", "_set_video_state"):
        assert required in missing.stderr


@pytest.mark.parametrize("relative", [
    "__init__.py", "msg/__init__.py", "srv/__init__.py", "msg/_control_status.py",
])
def test_generated_initializers_and_leaf_links(checkout, relative):
    """An installed link may resolve into its own build but never a foreign workspace."""
    prefixes = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "guided_sim", "tf2_ros")]
    interface = prefixes[0] / "python/guided_interfaces" / relative
    interface.unlink()
    missing = check(checkout, "ground", prefixes)
    assert missing.returncode == 1 and "guided_interfaces" in missing.stderr
    for package_root, expected in [
        (checkout / "other/install/guided_interfaces", 1),
        (checkout / "build/correction_interfaces", 1),
        (checkout / "build/guided_interfaces", 0),
    ]:
        target = package_root / "rosidl_generator_py/guided_interfaces" / relative
        write(target, "raise RuntimeError('module executed')")
        interface.symlink_to(target)
        result = check(checkout, "ground", prefixes)
        assert result.returncode == expected, result.stdout + result.stderr
        interface.unlink()


def test_foreign_package_directory_link_cannot_authorize_itself(checkout):
    """Valid manifest, markers and declarations cannot make a foreign tree local."""
    prefixes = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "guided_sim", "tf2_ros")]
    foreign = checkout / "other/install/guided_interfaces"
    foreign.parent.mkdir(parents=True)
    prefixes[0].rename(foreign)
    prefixes[0].symlink_to(foreign, target_is_directory=True)
    result = check(checkout, "ground", prefixes)
    assert result.returncode == 1 and "unexpected prefix" in result.stderr


def test_ground_entry_detects_shadow_package_in_script_directory(checkout):
    """Running ground_station.py puts its script directory ahead of PYTHONPATH."""
    prefixes = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "guided_sim", "tf2_ros")]
    write(checkout / "guided_interfaces/__init__.py", "raise RuntimeError('module executed')")
    result = check(checkout, "ground", prefixes)
    assert result.returncode == 1 and "guided_interfaces" in result.stderr


def test_bridge_reports_missing_planner_without_running_build(checkout):
    """Only the dedicated bridge role needs a planner for this narrow package set."""
    packages = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "avoidance_bridge")]
    executable(packages[-1] / "lib/avoidance_bridge/avoidance_bridge_node")
    executable(packages[-1] / "lib/avoidance_bridge/avoidance_backend_manager.py")
    write(packages[-1] / "share/avoidance_bridge/launch/avoidance.launch.py", "raise SystemExit(98)")
    missing = check(checkout, "bridge", packages)
    assert missing.returncode == 1
    assert missing.stderr.splitlines() == ["[runtime-sources] path_planning: missing ament prefix"]
    planner = checkout / "planner"
    prefix = package(checkout, "path_planning", install=planner / "install")
    packages.append(prefix)
    incomplete = check(checkout, "bridge", packages, AVOIDANCE_WORKSPACE=str(planner))
    assert incomplete.returncode == 1
    for required in ("path_planning_node", "PlanMotion", "SetGoal", "PlanResult", "parameter_config.py"):
        assert required in incomplete.stderr
    complete_planner(prefix)
    found = check(checkout, "bridge", packages, AVOIDANCE_WORKSPACE=str(planner))
    assert found.returncode == 0, found.stderr
    alias = checkout / "planner-link"
    alias.symlink_to(planner, target_is_directory=True)
    linked = check(checkout, "bridge", [*packages[:-1], alias / "install/path_planning"],
                   AVOIDANCE_WORKSPACE=str(alias))
    assert linked.returncode == 0, linked.stderr
    shadowed = check(checkout, "bridge", packages)
    assert shadowed.returncode == 1 and "unexpected prefix" in shadowed.stderr
    assert "dyn_small_obs_avoidance-ros2" in shadowed.stderr
    default = checkout.parent / "dyn_small_obs_avoidance-ros2"
    packages[-1] = package(checkout, "path_planning", install=default / "install")
    complete_planner(packages[-1])
    good = check(checkout, "bridge", packages)
    assert good.returncode == 0, good.stderr
    mismatch = check(checkout, "bridge", packages, ONBOARD_ROS_DISTRO="humble")
    assert mismatch.returncode == 1 and "ONBOARD_ROS_DISTRO" in mismatch.stderr
    (packages[-2] / "lib/avoidance_bridge/avoidance_backend_manager.py").unlink()
    missing = check(checkout, "bridge", packages)
    assert missing.returncode == 1 and "avoidance_backend_manager.py" in missing.stderr


def complete_planner(prefix):
    """Provide the planner's native entry, interface definitions and launch helper."""
    executable(prefix / "lib/path_planning/path_planning_node")
    for relative in ("srv/SetGoal.srv", "srv/PlanMotion.srv", "msg/PlanResult.msg",
                     "launch/parameter_config.py"):
        write(prefix / "share/path_planning" / relative, "# synthetic")


@pytest.mark.parametrize("role", ["bridge", "onboard", "full"])
def test_external_sources_and_selected_root_must_match(checkout, role):
    """Even an incomplete full environment should report independent source conflicts."""
    planner = checkout / "planner"
    prefixes = [package(checkout, "path_planning", install=planner / "install", version="3.0.0"),
                package(checkout, "odin_ros_driver", install="drivers/odin/install", version="4.5.6")]
    result = check(checkout, role, prefixes, ONBOARD_WORKSPACE=str(checkout / "other"),
                   AVOIDANCE_WORKSPACE=str(planner))
    assert result.returncode == 1 and "ONBOARD_WORKSPACE" in result.stderr
    if role != "onboard":
        assert "path_planning: source version=1.2.3, installed=3.0.0" in result.stderr
        assert "path_planning_node" in result.stderr and "PlanMotion" in result.stderr
    if role != "bridge":
        assert "odin_ros_driver: source version=1.2.3, installed=4.5.6" in result.stderr


def onboard_prefixes(checkout):
    """Prepare a complete synthetic onboard role with an independent identity-only bridge."""
    prefixes = [package(checkout, name) for name in (
        "guided_interfaces", "correction_interfaces", "onboard_control", "mavros")]
    prefixes.append(package(checkout, "odin_ros_driver", install="drivers/odin/install"))
    bridge = package(checkout, "extnav_bridge", install="independent/install")
    prefixes.append(bridge)
    for prefix, name in [(prefixes[2], "onboard_control_node"), (prefixes[3], "mavros_node"),
                         (prefixes[4], "host_sdk_sample"), (bridge, "extnav_to_vision_pose"),
                         (bridge, "extnav_to_vision_pose_identity")]:
        executable(prefix / "lib" / prefix.name / name)
    return prefixes


@pytest.mark.parametrize("name,override", [
    ("extnav_bridge", "EXTNAV_OVERLAY_SETUP"), ("mavros", "MAVROS_OVERLAY_SETUP"),
])
@pytest.mark.parametrize("layout", ["workspace", "package", "linked-directory", "linked-file"])
def test_diagnostic_matches_explicit_overlay_roots(checkout, name, override, layout):
    """Accept the launcher's setup forms while rejecting a same-version foreign prefix."""
    prefixes = onboard_prefixes(checkout)
    prefix = next(path for path in prefixes if path.name == name)
    directory = prefix / "share" / name if layout == "package" else prefix.parent
    setup = directory / "local_setup.bash"
    executable(setup)
    alias = checkout / "configured overlay"
    if layout == "linked-directory":
        alias.symlink_to(directory, target_is_directory=True)
        setup = alias / setup.name
    elif layout == "linked-file":
        alias.symlink_to(setup)
        setup = alias
    result = check(checkout, "onboard", prefixes, **{override: str(setup)})
    assert result.returncode == 0, result.stderr
    shadow = package(checkout, name, install="other/install")
    wrong = check(checkout, "onboard", [shadow, *prefixes], **{override: str(setup)})
    assert wrong.returncode == 1
    assert f"{name}: unexpected prefix {shadow}" in wrong.stderr


def test_explicit_bridge_and_identity_fallback_are_visible(checkout):
    """An existing unrelated overlay must not hide a different selected bridge."""
    prefixes = onboard_prefixes(checkout)
    bridge = prefixes[-1]
    selected = bridge.parent / "setup.bash"
    executable(selected)
    result = check(checkout, "onboard", prefixes, EXTNAV_OVERLAY_SETUP=str(selected))
    assert result.returncode == 0, result.stderr
    assert "identity-only" in result.stdout and "path_planning" not in result.stdout
    assert str(prefixes[2] / "lib/onboard_control/onboard_control_node") in result.stdout
    driver = prefixes[4] / "lib/odin_ros_driver/host_sdk_sample"
    target = checkout / "drivers/odin/build/odin_ros_driver/host_sdk_sample"
    executable(target)
    driver.unlink()
    driver.symlink_to(target)
    linked = check(checkout, "onboard", prefixes)
    assert linked.returncode == 0 and str(target) in linked.stdout
    control = prefixes[2] / "lib/onboard_control/onboard_control_node"
    foreign = checkout / "other/install/onboard_control/lib/onboard_control/onboard_control_node"
    executable(foreign)
    control.unlink()
    control.symlink_to(foreign)
    linked = check(checkout, "onboard", prefixes)
    assert linked.returncode == 1 and str(foreign) in linked.stdout
    control.unlink()
    executable(control)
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


def check_onboard_start(root, *, standalone_mavros=False, supervisor_exit=None, **extra):
    """Run the selected entry with synthetic overlays, a fake serial file and a stub ROS CLI."""
    for library in ("odin_runtime.bash", "project_config.bash"):
        shutil.copyfile(ROOT / "scripts/lib" / library, root / "scripts/lib" / library)
    write(root / "config/aircraft/simulation/odin/odom.yaml", "custom_map_mode: 0\n")
    for path in ("serial", "config/mavros/aircraft.launch.xml", "config/mavros/aircraft_plugins.yaml"):
        write(root / path, "")
    binary = root / ".venv/bin"
    executable(binary / "ros2")
    (binary / "pgrep").symlink_to("/bin/false")
    packages = [package(root, name) for name in ("guided_interfaces", "onboard_control")]
    packages.append(package(root, "extnav_bridge", install="old/install"))
    original = package(root, "mavros", install="old/install")
    if not extra.get("MAVROS_OVERLAY_SETUP"):
        packages.append(original)
    driver = package(root, "odin_ros_driver", install="drivers/odin/install")
    entry = [ROOT / "scripts/onboard/start_onboard_control.sh", "--check"]
    underlay = "export ROS_DISTRO=jazzy\n"
    if standalone_mavros:
        entry = [ROOT / "scripts/onboard/components/start_mavros.sh"]
        # Only record the package observed by the launch child. Never probe a clock or serial link.
        underlay += '''
ros2() { [[ "$1" == launch ]] && runtime_package_prefix mavros > "$HOME/actual-mavros"; }
runtime_ensure_mavros_timesync() { :; }
'''
    if supervisor_exit:
        entry.pop()  # Exercise the real supervisor with private replacement children.
        underlay += 'runtime_ensure_mavros_timesync() { :; }\n'
        extra.update(FAIL_COMPONENT=supervisor_exit, ONBOARD_LOG_ROOT=str(root / "logs"))
        write(binary / "ros2", '''#!/usr/bin/env python
import os, signal, sys, time
from pathlib import Path

home = Path.home()
failed = os.environ["FAIL_COMPONENT"]
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
if sys.argv[1] == "topic":
    query = sys.argv[sys.argv.index("--filter") + 1]
    if "m.on_ground" not in query:
        (home / "checking").touch()
        if failed == "odin_ros_driver":
            time.sleep(6)
        sys.exit(0)
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    assert "not m.armed" in query and "m.fcu_connected" in query
    time.sleep(.3)
    for name in ("mavros", "onboard_control"):
        os.kill(int((home / name).read_text()), 0)
    (home / "control-preserved").touch()
    print("on_ground: true")
    sys.exit(0)
name = "mavros" if sys.argv[2].endswith(".xml") else sys.argv[2]
(home / name).write_text(str(os.getpid()))
if name == failed:
    for _ in range(100):
        if (home / "checking").exists():
            break
        time.sleep(.02)
    if name != "odin_ros_driver":
        time.sleep(.35)
    sys.exit(7)
time.sleep(6)
''')
    write(root / "ros/jazzy/setup.bash", underlay)
    write(root / "install/setup.bash", 'export AMENT_PREFIX_PATH="$PACKAGES:$AMENT_PREFIX_PATH"\n')
    # Model a later overlay reintroducing an older dependency after bridge selection.
    write(driver.parent / "local_setup.bash",
          'export AMENT_PREFIX_PATH="$DRIVER:$LATE_PREFIX:$AMENT_PREFIX_PATH"\n'
          'runtime_package_prefix mavros > "$HOME/actual-mavros"\n')
    result = subprocess.run(
        ["/bin/bash", *entry],
        cwd=root, capture_output=True, text=True,
        env={"HOME": str(root), "PATH": f"{binary}:/usr/bin:/bin", "ONBOARD_WORKSPACE": str(root),
             "MAVROS_FCU_DEVICE": str(root / "serial"), "ROS_INSTALL_ROOT": str(root / "ros"),
             "RUNTIME_OVERLAY_SEARCH_ROOTS": str(root / "empty"),
             "PACKAGES": ":".join(map(str, packages)), "DRIVER": str(driver), **extra},
    )
    assert not (root / "launched").exists()
    return result


@pytest.mark.parametrize("component", ["odin_ros_driver", "extnav_bridge", "mavros"])
def test_supervisor_preserves_control_until_local_ground_report(checkout, component):
    """Cover localization loss during and after readiness, and an ordinary core failure."""
    result = check_onboard_start(checkout, supervisor_exit=component)
    assert result.returncode != 0
    assert "components stopped" in result.stdout
    assert (checkout / "control-preserved").exists() == (component != "mavros"), result.stderr
    if component != "mavros":
        assert "confirmed disarmed on ground" in result.stdout
        assert ("[startup] READY" in result.stdout) == (component != "odin_ros_driver")


@pytest.mark.parametrize("standalone", [False, True])
@pytest.mark.parametrize("scenario", ["default", "listed", "explicit-only", "no-op"])
def test_mavros_selected_by_both_launchers(checkout, standalone, scenario):
    """A configured fix must win even if its colcon hook skips an already listed prefix."""
    original = checkout / "old/install/mavros"
    selected = package(checkout, "mavros", install="fixed/install")
    setup = selected.parent / "local_setup.bash"
    write(setup, ":\n" if scenario == "no-op" else '''
case ":${AMENT_PREFIX_PATH}:" in
    *":${SELECTED}:"*) ;;
    *) export AMENT_PREFIX_PATH="$SELECTED:$AMENT_PREFIX_PATH" ;;
esac
''')
    result = check_onboard_start(
        checkout, standalone_mavros=standalone,
        AMENT_PREFIX_PATH="" if scenario == "explicit-only" else f"{original}:{selected}",
        SELECTED=str(selected), MAVROS_OVERLAY_SETUP="" if scenario == "default" else str(setup),
    )
    observed = checkout / "actual-mavros"
    if scenario == "no-op":
        assert result.returncode != 0 and "mavros" in result.stderr
        assert not observed.exists()
    else:
        assert result.returncode == 0, result.stderr
        expected = original if scenario == "default" else selected
        assert observed.read_text().strip() == str(expected)
        if not standalone:
            assert f"[startup] mavros={expected}\n" in result.stdout


def test_start_checks_explicit_mavros_after_odin(checkout):
    """The driver overlay cannot reselect an old MAVROS after the fix was loaded."""
    selected = package(checkout, "mavros", install="fixed/install")
    setup = selected.parent / "local_setup.bash"
    write(setup, 'export AMENT_PREFIX_PATH="$SELECTED:$AMENT_PREFIX_PATH"\n')
    old = checkout / "old/install/mavros"
    result = check_onboard_start(checkout, SELECTED=str(selected), MAVROS_OVERLAY_SETUP=str(setup),
                                 LATE_PREFIX=str(old))
    assert (checkout / "actual-mavros").read_text().strip() == str(old)
    assert result.returncode != 0 and str(old) in result.stderr


def test_start_keeps_visible_bridge_without_override(checkout):
    """An external bridge needs no correction package or explicit setup in the default case."""
    result = check_onboard_start(checkout)
    assert result.returncode == 0, result.stderr
    assert f"[startup] extnav={checkout / 'old/install/extnav_bridge'}\n" in result.stdout
    for name in ("guided_interfaces", "onboard_control"):
        assert f"package={name} prefix={checkout / 'install' / name} package_version=1.2.3" in result.stdout


@pytest.mark.parametrize("already_listed", [False, True])
def test_start_selects_explicit_external_bridge_over_visible_package(checkout, already_listed):
    """A colcon hook may skip an already-listed prefix even when it loses to an old copy."""
    selected = package(checkout, "extnav_bridge", install="external bridge/install")
    setup = selected.parent / "setup.bash"
    write(setup, '''
case ":${AMENT_PREFIX_PATH}:" in
    *":${SELECTED}:"*) ;;
    *) export AMENT_PREFIX_PATH="$SELECTED:$AMENT_PREFIX_PATH" ;;
esac
''')
    alias = checkout / "configured bridge"
    alias.symlink_to(setup.parent, target_is_directory=True)
    result = check_onboard_start(checkout, EXTNAV_OVERLAY_SETUP=str(alias / setup.name),
                                 SELECTED=str(selected),
                                 AMENT_PREFIX_PATH=str(selected) if already_listed else "")
    assert result.returncode == 0, result.stderr
    assert f"[startup] extnav={selected}\n" in result.stdout


@pytest.mark.parametrize("relative", ["setup.bash", "share/extnav_bridge/local_setup.bash"])
def test_start_accepts_external_merged_or_package_setup(checkout, relative):
    """Allow an owning external prefix, including a package-local ament hook."""
    selected = package(checkout, "extnav_bridge", install="external/install")
    setup = selected / relative
    write(setup, 'export AMENT_PREFIX_PATH="$SELECTED:$AMENT_PREFIX_PATH"\n')
    result = check_onboard_start(checkout, EXTNAV_OVERLAY_SETUP=str(setup), SELECTED=str(selected))
    assert result.returncode == 0, result.stderr
    assert f"[startup] extnav={selected}\n" in result.stdout


@pytest.mark.parametrize("failure", ["missing", "no-op", "shadowed"])
def test_start_cannot_silently_replace_an_explicit_bridge(checkout, failure):
    """Do not accept a different bridge just because it is visible before or after setup."""
    selected = package(checkout, "extnav_bridge", install="external bridge/install")
    setup = selected.parent / "setup.bash"
    if failure == "no-op":
        write(setup, ":\n")
    elif failure == "shadowed":
        write(setup, 'export AMENT_PREFIX_PATH="$SELECTED:$AMENT_PREFIX_PATH"\n')
    result = check_onboard_start(checkout, EXTNAV_OVERLAY_SETUP=str(setup), SELECTED=str(selected),
                                 LATE_PREFIX=str(checkout / "old/install/extnav_bridge"))
    assert result.returncode != 0
    assert "extnav_bridge" in result.stderr


@pytest.mark.parametrize("name", ["guided_interfaces", "onboard_control"])
def test_start_checks_actual_project_packages_after_last_overlay(checkout, name):
    """A valid local manifest must not authorize an equally versioned foreign package."""
    shadow = package(checkout, name, install="other/install")
    result = check_onboard_start(checkout, LATE_PREFIX=str(shadow))
    assert result.returncode != 0
    assert name in result.stderr and str(shadow) in result.stderr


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
    assert f"installed-correction module={installed}/shared_camera.py" in result.stdout
    for reader in ("correction", "line_follow", "downcam", "record_downcam"):
        assert f"reader={reader} module={source}/shared_camera.py" in result.stdout
    assert result.stdout.count(f"native={native}") == 4
    generated = prefixes[0] / "python/correction_interfaces"
    for relative in ("msg/_tag_observation.py", "srv/_set_correction.py"):
        (generated / relative).unlink()
    missing = check(checkout, "camera", prefixes)
    assert missing.returncode == 1
    assert "_tag_observation" in missing.stderr and "_set_correction" in missing.stderr
    package(checkout, "correction_interfaces")
    write(installed / "shared_camera.py", "# older installed version")
    stale = check(checkout, "camera", prefixes)
    assert stale.returncode == 1 and "shared_camera.py" in stale.stderr
    native.unlink()
    missing = check(checkout, "camera", prefixes)
    assert missing.returncode == 1 and "_correction_native" in missing.stderr
