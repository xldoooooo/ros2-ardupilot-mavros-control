"""Verify navigation selection, worker dispatch and restart safeguards without hardware."""
from __future__ import annotations

import os
from pathlib import Path
import shlex
import subprocess
import sys

import pytest
import yaml

# Resolve helpers from source so these tests do not need a ROS installation.
ROOT = Path(__file__).resolve().parents[2]
SWITCH = ROOT / "scripts/onboard/switch_navigation_mode.sh"


def run_helpers(command: str, environment: dict[str, str]) -> subprocess.CompletedProcess:
    """Run only the configuration helpers in an isolated shell."""
    setup = "; ".join(f"source {shlex.quote(str(ROOT / path))}" for path in (
        "scripts/lib/runtime_common.bash", "scripts/lib/odin_runtime.bash"))
    return subprocess.run(["bash", "-eu", "-c", f"{setup}; {command}"],
                          env=environment, text=True, capture_output=True, check=False)


@pytest.mark.parametrize("saved,options,expected", [
    (None, "", "odom"), ("map", "", "reloc"), ("odom", "", "odom"),
    ("map", "-c odom", "odom"),
])
def test_default_mode_uses_saved_selection_with_explicit_override(
    tmp_path: Path, saved: str | None, options: str, expected: str,
) -> None:
    """A ground switch survives restart, while operator -c remains authoritative."""
    environment_file = tmp_path / "navigation.env"
    if saved is not None:
        environment_file.write_text(f"NAVIGATION_MODE={saved}\n")
    environment = dict(os.environ, NAVIGATION_ENV_FILE=str(environment_file))
    environment.pop("NAVIGATION_MODE", None)
    result = run_helpers(f'odin_parse_options {options}; odin_default_selection; '
                         'printf "%s" "$odin_config_selection"', environment)
    assert result.returncode == 0, result.stderr
    assert result.stdout == expected


@pytest.mark.parametrize("helper", ["runtime_source_setup", "runtime_source_environment_file"])
@pytest.mark.parametrize("options", ["", "a", "u", "au"])
def test_conditional_source_preserves_status_and_options(tmp_path, helper, options):
    """Restore caller options on error, including when a conditional suppresses errexit."""
    path = tmp_path / "failed.env"
    path.write_text("set +au\nreturn 17")
    command = f"""
set +au
{f'set -{options}' if options else ':'}
before=$-
status=0
{helper} {shlex.quote(str(path))} || status=$?
[[ $before == "$-" ]] || exit 99
exit "$status"
"""
    assert run_helpers(command, os.environ.copy()).returncode == 17


@pytest.mark.parametrize("contents", [
    'NAVIGATION_MODE="map', "return 17", "NAVIGATION_MODE=",
    "NAVIGATION_MODE =map\nKEEP=1\n", "  export NAVIGATION_MODE = map\nKEEP=1",
    "NAVIGATION_MODE= map\nKEEP=1\n", "export NAVIGATION_MODE= map\nKEEP=1",
    'NAVIGATION_MODE=""\nKEEP=1', "NAVIGATION_MODE= # empty\nKEEP=1",
])
def test_broken_navigation_file_never_selects_an_implicit_default(tmp_path, contents):
    """A failed load must stop its consumer but must not override explicit -c."""
    path = tmp_path / "navigation.env"
    path.write_text(contents)
    # A stray space after '=' must not execute the word that follows it.
    calls = tmp_path / "calls"
    stub = tmp_path / "map"
    stub.write_text('#!/bin/bash\necho map >> "$CALLS"\n')
    stub.chmod(0o755)
    env = dict(PATH=f"{tmp_path}:/usr/bin", NAVIGATION_ENV_FILE=str(path), CALLS=str(calls))
    result = run_helpers('odin_parse_options; odin_default_selection || exit $?; echo started', env)
    assert not calls.exists()
    assert result.returncode != 0 and "started" not in result.stdout
    assert str(path) in result.stderr
    explicit = run_helpers('odin_parse_options -c odom; odin_default_selection; echo "$odin_config_selection"', env)
    assert explicit.returncode == 0 and explicit.stdout.strip() == "odom"
    assert not calls.exists()


@pytest.mark.parametrize("assignment", ['export NAVIGATION_MODE="${KEEP}"', "NAVIGATION_MODE='map'"])
def test_navigation_file_accepts_shell_expansions_and_comments(tmp_path, assignment):
    """Keep the existing shell interface for deployment-specific environment files."""
    path = tmp_path / "navigation.env"
    path.write_text(f"# NAVIGATION_MODE =wrong\n# NAVIGATION_MODE= map\nKEEP=map\n{assignment} # saved mode")
    env = dict(os.environ, NAVIGATION_ENV_FILE=str(path))
    result = run_helpers('odin_parse_options; odin_default_selection; echo "$odin_config_selection:$KEEP"', env)
    assert result.returncode == 0 and result.stdout.strip() == "reloc:map"


def test_relocation_map_is_checked_before_starting_components(tmp_path: Path) -> None:
    """Reject a missing map, then accept the same configuration once the map exists."""
    map_path = tmp_path / 'map with "quoted" path.bin'
    config = tmp_path / "reloc.yaml"
    config.write_text(yaml.safe_dump({"register_keys": {
        "custom_map_mode": 2, "relocalization_map_abs_path": str(map_path),
    }}))
    environment = dict(os.environ, ONBOARD_PYTHON=str(ROOT / ".venv/bin/python"))
    command = f"odin_validate_map_config {shlex.quote(str(ROOT))} {shlex.quote(str(config))}"
    missing = run_helpers(command, environment)
    assert missing.returncode != 0
    assert "existing nonempty map" in missing.stderr
    map_path.write_bytes(b"test map data")
    existing = run_helpers(command, environment)
    assert existing.returncode == 0, existing.stderr


@pytest.mark.parametrize("mode,denied,foreign,terminal", [
    ("odom", False, False, False), ("map", True, False, False), ("map", False, False, True),
    ("odom", False, True, False), ("map", False, True, True),
])
def test_navigation_dispatch_from_flight_unit(tmp_path, mode, denied, foreign, terminal):
    """Verify worker ownership before dispatch from a service cgroup or a terminal."""
    marker = tmp_path / "result"
    (tmp_path / "scripts").mkdir()
    (tmp_path / "scripts/lib").symlink_to(ROOT / "scripts/lib")
    for name, body in {
        "grep": '[[ "$TERMINAL" == 0 && "${@: -1}" == /proc/self/cgroup ]]',
        "systemctl": '''
case "$1" in
  show)
    if [[ "$2" == --property=WorkingDirectory ]]; then
      if [[ "$FOREIGN" == 1 ]]; then echo /other; else echo "$ONBOARD_WORKSPACE"; fi
    else
      echo "{ path=/bin/bash ; argv[]=/bin/bash scripts/onboard/switch_navigation_mode.sh --worker $MODE ; }"
    fi;;
  is-active) exit 0;;
  *) echo "$*"; if [[ "$DENIED" == 1 ]]; then echo "Access denied" >&2; exit 1; fi;;
esac''',
        "sudo": "exit 99",
    }.items():
        stub = tmp_path / name
        stub.write_text(f'#!/bin/bash\necho "{name} $*" >> "$CALLS"\n{body}\n')
        stub.chmod(0o755)
    result = subprocess.run(
        [SWITCH, mode], capture_output=True, text=True, check=False,
        env=dict(os.environ, PATH=f"{tmp_path}:/usr/bin", ONBOARD_WORKSPACE=str(tmp_path),
                 CALLS=str(tmp_path / "calls"), DENIED=str(int(denied)), MODE=mode,
                 FOREIGN=str(int(foreign)), TERMINAL=str(int(terminal)),
                 NAVIGATION_SWITCH_RESULT_FILE=str(marker)),
    )
    assert result.returncode == int(denied or foreign), result.stderr
    calls = (tmp_path / "calls").read_text()
    assert marker.exists() == (denied or foreign)
    if foreign:
        assert " start " not in calls
        return
    wait = "--wait " if terminal else ""
    assert calls.splitlines()[-1] == (
        f"systemctl --no-ask-password {wait}start ros2-ardupilot-navigation-switch@{mode}.service")
    if denied:
        assert "Access denied" in marker.read_text()


@pytest.mark.parametrize("scenario,stage", [
    ("idle", "success"), ("busy", "before"), ("tag", "before"),
    ("lost-position-map", "before"),
    ("idle-busy", "before"), ("busy-idle", "before"), ("two-tag", "before"),
    ("stale", "before"), ("no-control", "before"), ("two-drivers", "after"),
    ("split", "after"), ("bad-type", "after"), ("no-session", "after"),
    ("same-session", "after"), ("same-publisher", "after"),
    ("swapped-control", "before"), ("reconnected", "success"),
    ("bad-file", "configuration"), ("bad-assignment", "configuration"),
    ("right-space", "configuration"), ("export-right-space", "configuration"),
    ("empty-mode", "configuration"),
    ("unterminated-last-line", "success"),
    ("foreign-flight", "snapshot"), ("editor-only", "snapshot"),
    ("foreign-avoidance", "success"), ("manual-avoidance", "success"),
    ("service-avoidance", "success"),
    ("foreign-command", "snapshot"), ("editor-command", "snapshot"),
    ("wrong-env", "snapshot"), ("service-variable", "success"),
])
def test_navigation_worker_restarts_idle_flight_service(
    tmp_path: Path, scenario: str, stage: str,
) -> None:
    """Run both real evidence checks against fake publishers and record every restart."""
    (tmp_path / "scripts").mkdir()
    (tmp_path / "scripts/lib").mkdir()
    proc = tmp_path / "proc"
    for source in (ROOT / "scripts/lib").glob("*.*"):
        local = tmp_path / "scripts/lib" / source.name
        if source.name == "stack_processes.bash":
            local.write_text(source.read_text().replace("/proc/", f"{proc}/"))
        else:
            local.symlink_to(source)
    (tmp_path / "scripts/onboard").mkdir()
    profile = tmp_path / "config/aircraft/simulation"
    (profile / "odin").mkdir(parents=True)
    (profile / "odin/odom.yaml").write_text("custom_map_mode: 0\n")
    previous = {
        "bad-file": 'UNRELATED="broken', "bad-assignment": "NAVIGATION_MODE =map\nKEEP=1\n",
        "right-space": "NAVIGATION_MODE= map\nKEEP=1\n",
        "export-right-space": "export NAVIGATION_MODE= map\nKEEP=1\n",
        "empty-mode": 'NAVIGATION_MODE=""\nKEEP=1',
        "unterminated-last-line": "KEEP=old",
    }.get(scenario)
    if previous:
        (profile / "navigation.env").write_text(previous)
    for path in ("jazzy/setup.bash", "install/setup.bash"):
        (tmp_path / path).parent.mkdir()
        (tmp_path / path).touch()
    # A foreign launcher and an editor must never count as a local stack.
    for pid, workspace in ((99881, tmp_path / "other"), (99882, tmp_path), (99883, tmp_path)):
        entry = proc / str(pid)
        entry.mkdir(parents=True)
        config = workspace / "config/aircraft/simulation/avoidance/planner.yaml"
        args = ["python3", "/opt/ros/jazzy/bin/ros2", "launch", "avoidance_bridge",
                "avoidance.launch.py", f"config:={config}"]
        if pid == 99882:
            args = ["editor", str(workspace / "scripts/onboard/start_avoidance.sh")]
        (entry / "cmdline").write_text("\0".join(args) + "\0")
        (entry / "environ").write_text(f"ONBOARD_WORKSPACE={workspace}\0")
        (entry / "stat").write_text(f"{pid} (test) S 1 " + "0 " * 17 + "42\n")
    (tmp_path / "fake_signals").write_text('''
kill() {
  [[ "$1" != -0 ]] || return 0
  echo "signal $*" >> "$CALLS"
  rm -f "$ONBOARD_WORKSPACE/proc/$2/stat"
}
''')
    for path, body in {
        "systemctl": '''
case "$1" in
  is-active) [[ "$SCENARIO" != editor-only && "$3" == ros2-ardupilot-onboard.service ||
                  "$SCENARIO" == service-avoidance && "$3" == ros2-ardupilot-avoidance.service ]];;
  show)
    if [[ "$2" == --property=WorkingDirectory ]]; then
      if [[ "$SCENARIO" == foreign-flight ]]; then echo /other; else echo "$ONBOARD_WORKSPACE"; fi
    elif [[ "$2" == --property=Environment ]]; then
      if [[ "$SCENARIO" == wrong-env ]]; then echo ONBOARD_WORKSPACE=/other
      else echo "HOME=/tmp ONBOARD_WORKSPACE=$ONBOARD_WORKSPACE"; fi
    elif [[ "$SCENARIO" == foreign-command ]]; then
      echo "/other/scripts/onboard/start_onboard_control.sh"
    elif [[ "$SCENARIO" == editor-command ]]; then
      echo "/usr/bin/editor $ONBOARD_WORKSPACE/scripts/onboard/start_onboard_control.sh"
    elif [[ "$SCENARIO" == service-variable || "$SCENARIO" == wrong-env ]]; then
      echo '{ path=/bin/bash ; argv[]=/bin/bash -lc exec "${ONBOARD_WORKSPACE}/scripts/onboard/start_onboard_control.sh" ; }'
    elif [[ "${@: -1}" == ros2-ardupilot-avoidance.service ]]; then
      echo "$ONBOARD_WORKSPACE/scripts/onboard/start_avoidance.sh"
    else
      echo "$ONBOARD_WORKSPACE/scripts/onboard/start_onboard_control.sh"
    fi;;
  *) echo "$*" >> "$CALLS";;
esac''',
        "pgrep": '''
if [[ "$SCENARIO" == editor-only && "$*" == *onboard_control* ]]; then
  echo 9999999
elif [[ "$SCENARIO" == *-avoidance && "$*" == *avoidance_bridge* ]]; then
  echo 99881
  echo 99882
  if [[ "$SCENARIO" == manual-avoidance ]]; then echo 99883; fi
else
  exit 1
fi''',
        "map": 'echo map >> "$CALLS"',
        "ps": "exit 0",
        "setsid": 'echo "manual ${*: -1}" >> "$CALLS"',
        "scripts/onboard/stop_avoidance.sh": 'echo "unscoped stop" >> "$CALLS"; exit 89',
        "sudo": "exit 99",
        "scripts/onboard/stop_onboard_control.sh": 'echo "flight $*" >> "$CALLS"',
    }.items():
        stub = tmp_path / path
        stub.write_text(f"#!/bin/bash\n{body}\n")
        stub.chmod(0o755)
    calls = tmp_path / "calls"
    marker = tmp_path / "result"
    (tmp_path / "rclpy.py").symlink_to(Path(__file__).with_name("navigation_stub.py"))
    marker.write_text("previous failure")
    result = subprocess.run(
        [SWITCH, "--worker", "odom"], capture_output=True, text=True, check=False,
        env=dict(PATH=f"{tmp_path}:/usr/bin", ONBOARD_WORKSPACE=str(tmp_path),
                 ROS_INSTALL_ROOT=str(tmp_path), ONBOARD_LOG_ROOT=str(tmp_path),
                 ONBOARD_PYTHON=sys.executable, CALLS=str(calls), SCENARIO=scenario,
                 BASH_ENV=str(tmp_path / "fake_signals"),
                 NAVIGATION_SWITCH_RESULT_FILE=str(marker)),
        timeout=10,
    )
    if stage == "configuration":
        assert result.returncode != 0 and "navigation configuration" in marker.read_text()
        assert not calls.exists() and (profile / "navigation.env").read_text() == previous
        return
    if stage == "snapshot":
        assert result.returncode != 0 and "snapshotting" in marker.read_text()
        assert not calls.exists() and not (profile / "navigation.env").exists()
        return
    if stage == "before":
        assert result.returncode != 0 and "fresh ground and idle status" in marker.read_text()
        if scenario == "busy":
            assert "Aircraft must be connected" in marker.read_text()
        assert not calls.exists() and not (profile / "navigation.env").exists()
        return
    if stage == "after":
        assert result.returncode != 0 and "restarted Odin driver" in marker.read_text()
    else:
        assert result.returncode == 0, result.stdout
        assert not marker.exists()
    expected = [
        "--no-ask-password stop ros2-ardupilot-onboard.service",
        "flight --skip-service",
        "--no-ask-password start ros2-ardupilot-onboard.service",
    ]
    if scenario == "manual-avoidance":
        expected.insert(0, "signal -INT 99883")
        expected.append(f"manual {tmp_path}/scripts/onboard/start_avoidance.sh")
    if scenario == "service-avoidance":
        expected.insert(0, "--no-ask-password stop ros2-ardupilot-avoidance.service")
        expected.append("--no-ask-password start ros2-ardupilot-avoidance.service")
    assert calls.read_text().splitlines() == expected
    prefix = f"{previous}\n" if previous else ""
    assert (profile / "navigation.env").read_text() == prefix + "NAVIGATION_MODE=odom\n"


@pytest.mark.integration
def test_navigation_restart_with_private_ros_endpoints(monkeypatch):
    """Use generated status messages to verify publisher turnover on a private DDS domain."""
    import rclpy
    from guided_interfaces.msg import ControlStatus
    from std_msgs.msg import String
    from scripts.lib import navigation_evidence as evidence

    monkeypatch.setattr(evidence, "RESTART_SECONDS", 3.0)
    rclpy.init()
    node = rclpy.create_node("synthetic_restart_check")
    try:
        control = node.create_publisher(ControlStatus, evidence.CONTROL, 1)
        driver = node.create_publisher(String, evidence.DRIVER, 1)
        state = ControlStatus(fcu_connected=True, local_position_valid=False, on_ground=True, navigation_frame="odom")
        frame = String(data='{"session_id":"before","mode":"odom","connected":true}')

        def publish_status():
            """Deliver a complete fresh report to both phases, with no flight services."""
            control.publish(state)
            driver.publish(frame)

        node.create_timer(0.1, publish_status)
        before = evidence.check_before(node, "odom")
        assert before["sessions"] == ["before"]
        assert len(before["publishers"]) == 1
        # Use a separate ROS node for the second phase, just as the worker does.
        node.destroy_node()
        node = rclpy.create_node("synthetic_restart_result")
        driver = node.create_publisher(String, evidence.DRIVER, 1)
        frame.data = '{"session_id":"after","mode":"map","connected":true}'
        node.create_timer(0.1, lambda: driver.publish(frame))
        evidence.confirm_after(node, "map", before)
    finally:
        node.destroy_node()
        rclpy.shutdown()
