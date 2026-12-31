"""Verify stale stack rejection before opening a ROS graph or changing the station."""

import os
import subprocess
import sys

import pytest

from ground_station_core.config import INTERFACE_VERSION
from visual_simulation.experiment import load_experiment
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


def test_custom_gui_python_does_not_mask_a_missing_worker_dependency(monkeypatch, tmp_path):
    monkeypatch.setattr(versions, "ROOT", tmp_path)
    worker = _file(tmp_path / ".venv/bin/python", "#!/bin/sh\nexit 1\n", executable=True)
    assert any(str(worker) in issue and "libmavconn" in issue and "mavlink_io.build" in issue
               for issue in versions.host_issues())
    _file(worker, "#!/bin/sh\nexit 0\n", executable=True)
    assert not any("libmavconn" in issue for issue in versions.host_issues())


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


def test_missing_flight_profiles_and_stale_transport_reject_setup(tmp_path, monkeypatch):
    """Both flight configurations come from the selected prefix, even with no camera."""
    root = tmp_path / "stack"
    _file(root / "install/local_setup.bash")
    for package in ("guided_interfaces", "onboard_control"):
        _manifest(root, package, INTERFACE_VERSION)
    monkeypatch.setattr("ground_station_core.ros_connection.require_flight_interfaces", lambda fields: None)
    fields = {"VideoCapture": {"lease_generation": "uint64"}}
    monkeypatch.setattr(versions, "_generated_fields", lambda _: fields)
    with pytest.raises(ValueError, match=r"TrackingSample\.motion_guard"):
        versions.check_stack(root)
    fields["TrackingSample"] = {"motion_guard": "uint8", "motion_guard_state": "uint8"}
    with pytest.raises(ValueError, match=r"TrackingSample\.along_track_braking"):
        versions.check_stack(root)
    fields["TrackingSample"]["along_track_braking"] = "boolean"
    with pytest.raises(ValueError, match=r"control\.yaml.*mavros/apm_config\.yaml"):
        versions.check_stack(root)
    for name in ("control.yaml", "mavros/apm_config.yaml"):
        _file(root / "config/aircraft/simulation" / name)
    checksums = []
    for name in (versions.ONBOARD, versions.EXTNAV):
        program = _file(root / name, executable=True)
        checksums.append(f"{versions.file_digest(program)}  {name}")
    _file(root / "flight.sha256", "\n".join(checksums))
    monkeypatch.setattr(versions, "ROOT", tmp_path / "host")
    for name in ("config.py", "models.py", "ros_connection.py", "ros_controller.py", "ros_session.py",
                 "command_codec.py", "command_results.py", "command_transport.py", "service_telemetry.py", "vehicle_telemetry.py",
                 "waypoint_submission.py"):
        _file(versions.ROOT / "ground_station_core" / name)
        _file(root / "ground_station_core" / name)
    versions.check_stack(root)
    for name in ("command_codec", "command_transport", "vehicle_telemetry"):
        stale = root / "ground_station_core" / f"{name}.py"
        stale.write_text("# stale")
        with pytest.raises(ValueError, match=name):
            versions.check_stack(root)
        stale.write_text("")


def test_manual_preflight_reports_permission_failure_without_launch(tmp_path, monkeypatch):
    def denied():
        raise RuntimeError("AppArmor denied")

    monkeypatch.setattr(isolation, "runtime_paths", lambda _: (None, {"VISUAL_SIM_STACK": str(tmp_path)}, []))
    monkeypatch.setattr(isolation, "probe_namespace", denied)
    spec = {"mode": "sitl", "scene": {}, "experiment": load_experiment("timed")}
    assert resources(spec, manual=True) == ["AppArmor denied"]


def test_only_selected_visual_consumers_require_camera_and_line_modules(tmp_path, monkeypatch):
    monkeypatch.setattr(isolation, "probe_namespace", lambda: None)
    monkeypatch.setattr(isolation, "runtime_paths", lambda _: (None, {"VISUAL_SIM_STACK": str(tmp_path)}, []))
    spec = {"mode": "sitl", "scene": {}, "experiment": load_experiment("timed")}
    assert not resources(spec, manual=True)
    spec["experiment"] = load_experiment({"correction": "off"})
    assert "correction/general_settings.yaml" in " ".join(resources(spec))
    _file(tmp_path / "config/aircraft/simulation/correction/general_settings.yaml")
    assert not resources(spec)
    manual = " ".join(resources(spec, manual=True))
    assert "line_follow/worker.py" in manual and "_correction_native" in manual
    spec["experiment"]["strategy"] = "line"
    assert "line_follow/worker.py" in " ".join(resources(spec))
    for name in ("__init__.py", "worker.py", "config.py", "geometry.py", "detector.py"):
        _file(tmp_path / "line_follow" / name)
    _file(tmp_path / "install/correction_native" / versions.PYTHON_SITE / "_correction_native.so")
    assert not resources(spec)
    spec["experiment"]["shared_camera"] = True
    assert "line_follow/camera.py" in " ".join(resources(spec))
    spec["experiment"] = load_experiment("multi")
    assert "correction_service/node.py" in " ".join(resources(spec))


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


def test_minimal_ardupilot_discovery_requires_one_complete_installation(monkeypatch, tmp_path):
    """Discover binary-only installations without mixing a vehicle with other defaults."""
    monkeypatch.delenv("ARDUPILOT_ROOT", raising=False)
    monkeypatch.delenv("GROUND_STATION_SIM_VEHICLE", raising=False)
    monkeypatch.setattr(isolation, "ROOT", tmp_path / "station")
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    sibling = tmp_path / "ardupilot"
    home = tmp_path / "home/ardupilot"
    system = tmp_path / "opt/ardupilot"
    monkeypatch.setattr(isolation, "_ARDUPILOT_SYSTEM_ROOTS", (system,))
    _file(sibling / "build/sitl/bin/arducopter", executable=True)
    _file(home / "Tools/autotest/default_params/copter.parm")
    base, issues = isolation._ardupilot_installation()
    assert base == sibling and any("copter.parm" in issue for issue in issues)
    _file(system / "build/sitl/bin/arducopter", executable=True)
    _file(system / "Tools/autotest/default_params/copter.parm")
    assert isolation._ardupilot_installation() == (system, [])
    binary = _file(home / "build/sitl/bin/arducopter")
    assert isolation._ardupilot_installation() == (system, [])
    binary.chmod(0o755)
    assert isolation._ardupilot_installation() == (home, [])
    _file(sibling / "Tools/autotest/default_params/copter.parm")
    assert isolation._ardupilot_installation() == (sibling, [])
    monkeypatch.setenv("GROUND_STATION_SIM_VEHICLE", "~/ardupilot/Tools/autotest/sim_vehicle.py")
    assert isolation._ardupilot_installation() == (home, [])


@pytest.mark.integration
def test_actual_overlay_types_and_no_ros_node():
    """Use this workspace's generated Python modules; an isolated SITL build is not required."""
    import rclpy

    active = rclpy.ok()
    result = versions.loaded_stack(versions.ROOT)
    assert result["interface"] == INTERFACE_VERSION
    assert {"GroundStationRosController", "ControlStatus", "FlightCommand", "ExecuteWaypoints", "TrackingSample",
            "VideoCapture", "ExtnavCorrectionStatus"} <= set(result["modules"])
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
    _file(tmp_path / "visual_simulation/mavlink_io/build.py",
          "from pathlib import Path\nPath('telemetry-built').touch()\n")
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
    assert (tmp_path / "telemetry-built").is_file()
    assert (target / "revision").read_text().strip() == "source"
    assert len((target / "flight.sha256").read_text().splitlines()) == 2
    assert not (target / "src/pkg/build").exists()
    claim, release = (tmp_path / "calls").read_text().splitlines()
    assert claim.startswith("--claim ") and release == claim.replace("--claim", "--release")
