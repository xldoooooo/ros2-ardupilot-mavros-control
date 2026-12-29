"""Exercise the offline build plans and source diagnostics without launching ROS."""

from pathlib import Path
import shlex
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
    assert ("rviz2" in result.stdout) == (role == "ground")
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


@pytest.mark.parametrize("args", [[], ["other"], ["full", "--ros-distro"], ["bridge", "--apply"],
                                 ["camera", "--ros-distro", "unknown"]])
def test_invalid_plan_never_prints_a_command(args):
    """Unknown roles and flags cannot fall through to the full build."""
    result = subprocess.run(["/bin/bash", PLAN, *args], text=True, capture_output=True)
    assert result.returncode == 2
    assert "Usage:" in result.stderr
    assert not result.stdout
