"""Replay profile selection through both production loaders in a disposable checkout."""

from pathlib import Path
import subprocess

import pytest

from project_configuration import config_dir


@pytest.mark.parametrize("selector,expected", [
    pytest.param('AIRCRAFT_ID="uav003" # local\n', "uav003", id="quoted"),
    pytest.param("AIRCRAFT_ID=uav003", "uav003", id="no-final-newline"),
    pytest.param("AIRCRAFT_ID = uav003\n", "uav003", id="space-before-equals"),
    pytest.param("AIRCRAFT_ID=uav 003\n", None, id="space-inside-id"),
    pytest.param("AIRCRAFT_ID=../uav003\n", None, id="invalid-id"),
])
def test_selector_resolves_one_profile_or_fails(tmp_path, selector, expected):
    """A malformed ID must never be silently normalized into an existing aircraft ID."""
    root = Path(__file__).resolve().parents[2]
    for aircraft in ("simulation", "uav003"):
        (tmp_path / "config/aircraft" / aircraft).mkdir(parents=True)
    (tmp_path / "config/aircraft.local.env").write_text(selector)
    command = r'''
source "$1/scripts/lib/runtime_common.bash"
source "$1/scripts/lib/project_config.bash"
project_config_load "$2"
printf '%s\n' "$ONBOARD_CONTROL_CONFIG" "$ODIN_EXTRINSICS_FILE" "$MAVROS_CONFIG_FILE" "$VIDEO_SERVICE_ONBOARD_CONFIG"
'''
    shell = subprocess.run(
        ["bash", "--noprofile", "--norc", "-eu", "-c", command, "bash", root, tmp_path],
        capture_output=True, text=True,
    )
    if expected is None:
        with pytest.raises(ValueError, match="AIRCRAFT_ID"):
            config_dir(tmp_path)
        assert shell.returncode != 0 and "AIRCRAFT_ID" in shell.stderr, shell.stdout
        return

    profile = tmp_path / "config/aircraft" / expected
    assert config_dir(tmp_path) == profile
    assert shell.returncode == 0, shell.stderr
    assert shell.stdout.splitlines() == [str(profile / name) for name in (
        "control.yaml", "odin_extrinsics.yaml", "mavros/apm_config.yaml", "video/camera.conf",
    )]
