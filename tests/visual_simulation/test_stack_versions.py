"""Verify stale stack rejection before opening a ROS graph or changing the station."""

import os
import subprocess
import sys

import pytest

from ground_station_core.config import INTERFACE_VERSION
from visual_simulation.preflight import resources
from visual_simulation.sitl import isolation, versions


def _file(path, text="", *, executable=False):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    if executable:
        path.chmod(0o755)
    return path


def _manifest(root, package, version):
    _file(root / f"install/{package}/share/{package}/package.xml",
          f"<package><name>{package}</name><version>{version}.0</version></package>")


def test_stale_generated_lease_fields_fail_before_switch_without_imports(monkeypatch, tmp_path):
    """A relabelled 3.8 installation must still fail even if both package versions match."""
    monkeypatch.setenv("VISUAL_SIM_STACK", str(tmp_path))
    monkeypatch.setattr(isolation.subprocess, "Popen", lambda *a, **kw: pytest.fail("spawned a process"))
    spec = {"mode": "sitl", "scene": {}, "experiment": {"video": {"backend": "none"}, "native_planner": False}}
    _file(tmp_path / "install/local_setup.bash")
    _manifest(tmp_path, "guided_interfaces", "3.8")
    _manifest(tmp_path, "onboard_control", INTERFACE_VERSION)
    assert any("3.8" in row and "build_sitl.sh" in row and str(tmp_path) in row for row in resources(spec))

    _manifest(tmp_path, "guided_interfaces", INTERFACE_VERSION)
    version = f"python{sys.version_info.major}.{sys.version_info.minor}"
    package = tmp_path / f"install/guided_interfaces/lib/{version}/site-packages/guided_interfaces"
    generated = _file(package / "srv/_acquire_control.py", """
raise AssertionError("unexpected import")
class AcquireControl_Request:
    _fields_and_field_types = {'client_instance':'uint64', 'cancel_acquire_sequence':'uint64'}
""")
    missing = resources(spec)
    assert any("AcquireControl_Request.lease_generation" in row and "build_sitl.sh" in row for row in missing)
    assert not (generated.parent / "__pycache__").exists()


def test_missing_overlay_never_substitutes_the_host(monkeypatch, tmp_path):
    monkeypatch.delenv("VISUAL_SIM_STACK", raising=False)
    monkeypatch.setattr(isolation, "STACK", tmp_path / "missing")
    assert isolation.workspace() == tmp_path / "missing"
    assert any("build_sitl.sh" in item for item in isolation.runtime_paths("none")[2])


def test_station_ardupilot_path_default_parameters_and_explicit_override(monkeypatch, tmp_path):
    monkeypatch.setattr(versions, "check_stack", lambda _: None)
    monkeypatch.setattr(versions, "host_issues", list)
    monkeypatch.delenv("ARDUPILOT_ROOT", raising=False)
    vehicle = tmp_path / "Tools/autotest/sim_vehicle.py"
    monkeypatch.setenv("GROUND_STATION_SIM_VEHICLE", str(vehicle))
    _file(tmp_path / "build/sitl/bin/arducopter", executable=True)
    base, _, missing = isolation.runtime_paths("none")
    assert base == tmp_path and any("copter.parm" in row for row in missing)
    _file(tmp_path / "Tools/autotest/default_params/copter.parm")
    assert isolation.runtime_paths("none")[2] == []
    monkeypatch.setenv("ARDUPILOT_ROOT", str(tmp_path / "wrong"))
    base, _, missing = isolation.runtime_paths("none")
    assert base == tmp_path / "wrong" and any("ArduCopter SITL" in row for row in missing)


@pytest.mark.integration
def test_actual_overlay_types_and_no_ros_node():
    """Use this workspace's generated Python modules; an isolated SITL build is not required."""
    import rclpy

    active = rclpy.ok()
    result = versions.loaded_stack(versions.ROOT)
    assert result["interface"] == INTERFACE_VERSION
    assert {"GroundStationRosController", "ControlStatus", "VideoCapture", "ExtnavCorrectionStatus"} <= set(
        result["modules"])
    assert rclpy.ok() == active


@pytest.mark.integration
def test_source_build_in_a_gitless_deployment(tmp_path):
    """Exercise the real selection and release paths using a tiny, non-building fixture."""
    script = _file(tmp_path / "visual_simulation/build_sitl.sh",
                   (versions.ROOT / "visual_simulation/build_sitl.sh").read_text())
    for file in ("src/pkg/package.xml", "src/pkg/build/old", "config/aircraft/simulation/control.yaml",
                 "project_configuration.py", "correction_service/correction_service/node.py",
                 "correction_service/extnav_patch/package.xml", "line_follow/worker.py",
                 "ground_station_core/models.py", "ground_station_core/upstream/sequence.py",
                 "video_service/media_store.py", "video_service/camera_app/config.py",
                 "scripts/diagnostics/record_downcam.py"):
        _file(tmp_path / file)
    (tmp_path / ".venv/bin").mkdir(parents=True)
    (tmp_path / ".venv/bin/python").symlink_to(sys.executable)
    _file(tmp_path / "visual_simulation/ue/StrawberrySim/Source/storage_guard.py", """
import sys
from pathlib import Path
ledger = Path(__file__).parents[4] / "calls"
with ledger.open("a") as f:
    print(*sys.argv[1:3], file=f)
""")
    _file(tmp_path / "tests/build_native.sh", """
set -e
test "$*" = "--packages onboard_control correction_native extnav_bridge"
test -f ground_station_core/models.py
test -f ../../../calls
mkdir -p install/onboard_control/lib/onboard_control
touch install/onboard_control/lib/onboard_control/onboard_control_node
mkdir -p build/test-extnav/install/extnav_bridge/lib/extnav_bridge
touch build/test-extnav/install/extnav_bridge/lib/extnav_bridge/extnav_to_vision_pose_native
chmod +x build/test-extnav/install/extnav_bridge/lib/extnav_bridge/extnav_to_vision_pose_native
""")
    env = {key: os.environ[key] for key in ("HOME", "PATH", "USER")}
    subprocess.run(["bash", str(script)], cwd=tmp_path, env=env, check=True)
    target = tmp_path / "visual_simulation/local/stack"
    assert (target / "revision").read_text().strip() == "source"
    assert len((target / "flight.sha256").read_text().splitlines()) == 2
    assert not (target / "src/pkg/build").exists()
    claim, release = (tmp_path / "calls").read_text().splitlines()
    assert claim.startswith("--claim ") and release == claim.replace("--claim", "--release")
