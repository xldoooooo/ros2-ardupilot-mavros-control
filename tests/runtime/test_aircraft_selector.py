"""Replay profile selection through shell, Python and direct Odin in a disposable checkout."""

from pathlib import Path
import subprocess

import pytest

from project_configuration import config_dir


# Valid syntax and malformed selectors must reach the same decision in all three readers.
SELECTORS = [
    pytest.param(None, "simulation", id="unconfigured"),
    pytest.param('AIRCRAFT_ID="uav003" # local\n', "uav003", id="quoted"),
    pytest.param("AIRCRAFT_ID=uav003", "uav003", id="no-final-newline"),
    pytest.param("AIRCRAFT_ID = uav003\n", "uav003", id="space-before-equals"),
    pytest.param("  export AIRCRAFT_ID = 'uav003'\r\n", "uav003", id="export"),
    pytest.param("AIRCRAFT_ID=uav 003\n", None, id="space-inside-id"),
    pytest.param("AIRCRAFT_ID=../uav003\n", None, id="invalid-id"),
    pytest.param("AIRCRAFT_ID='uav003\n", None, id="unclosed"),
    pytest.param("AIRCRAFT_ID=simulation\nAIRCRAFT_ID=uav003", None, id="duplicate"),
    pytest.param("AIRCRAFT_ID=\n", None, id="empty-id"),
    pytest.param("AIRCRAFTID=uav003\n", None, id="typo"),
    pytest.param("# empty file\n", None, id="missing-id"),
]


def make_checkout(tmp_path, selector):
    """Create only the directories needed for selector lookup."""
    (tmp_path / "project_configuration.py").touch()
    for aircraft in ("simulation", "uav003"):
        (tmp_path / "config/aircraft" / aircraft).mkdir(parents=True)
    if selector is not None:
        (tmp_path / "config/aircraft.local.env").write_text(selector)


@pytest.mark.parametrize("selector,expected", SELECTORS)
def test_selector_resolves_one_profile_or_fails(tmp_path, selector, expected):
    """A malformed ID must never be silently normalized into an existing aircraft ID."""
    root = Path(__file__).resolve().parents[2]
    make_checkout(tmp_path, selector)
    # Host overrides left by an older installation must not split the selected profile.
    (tmp_path / "config/host.local.env").write_text("AIRCRAFT_ID=obsolete\nAIRCRAFT_CONFIG_DIR=/old\n")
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
        with pytest.raises(ValueError, match="AIRCRAFT_ID") as error:
            config_dir(tmp_path)
        assert str(tmp_path / "config/aircraft.local.env") in str(error.value)
        assert shell.returncode != 0 and "AIRCRAFT_ID" in shell.stderr, shell.stdout
        assert str(tmp_path / "config/aircraft.local.env") in shell.stderr
        return

    profile = tmp_path / "config/aircraft" / expected
    assert config_dir(tmp_path) == profile
    assert shell.returncode == 0, shell.stderr
    assert shell.stdout.splitlines() == [str(profile / name) for name in (
        "control.yaml", "odin_extrinsics.yaml", "mavros/apm_config.yaml", "video/camera.conf",
    )]


@pytest.fixture(scope="module")
def odin_selector(tmp_path_factory):
    """Read the driver's header-only fallback without building or opening a device SDK."""
    include = Path(__file__).resolve().parents[2] / "drivers/odin/src/odin_ros_driver/include"
    binary = tmp_path_factory.mktemp("selector") / "odin"
    subprocess.run(
        ["g++", "-std=c++17", "-I", include, "-x", "c++", "-", "-o", binary],
        check=True, text=True, input="""
#include <iostream>
#include "odin_calib_path.h"
// Probe direct-binary selection without the shell-provided ODIN_CALIB_DIR.
int main(int, char** argv) {
    try { std::cout << odin_ros_driver::GetProjectConfigDir(argv[1]); }
    catch (const std::exception& error) { std::cerr << error.what(); return 1; }
}
""",
    )
    return binary


@pytest.mark.parametrize("selector,expected", SELECTORS)
def test_direct_odin_selects_the_same_profile(tmp_path, selector, expected, odin_selector):
    """A direct driver invocation must never read another profile after a selector error."""
    make_checkout(tmp_path, selector)
    result = subprocess.run([odin_selector, tmp_path], capture_output=True, text=True, timeout=5)
    if expected is None:
        assert result.returncode != 0 and "AIRCRAFT_ID" in result.stderr
        assert str(tmp_path / "config/aircraft.local.env") in result.stderr
    else:
        assert result.returncode == 0, result.stderr
        assert result.stdout == str(tmp_path / "config/aircraft" / expected)
