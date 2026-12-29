"""Check deployed reader imports and detached worker resolution without opening a device."""

import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import _correction_native


# Replace only the executable consumers with import probes; retain their real launch scripts.
ROOT = Path(__file__).resolve().parents[2]
# An old console script and PYTHONPATH must not determine the shared source or extension.
PROBE = """
from pathlib import Path
import _correction_native as native
from correction_service import shared_camera
print(Path(shared_camera.__file__).absolute())
print(Path(native.__file__).absolute())
"""


@pytest.fixture
def camera_checkout(tmp_path):
    """Create a disposable source checkout with stale installed and external module copies."""
    workspace = tmp_path / "camera checkout"
    for script in ("scripts/onboard/start_onboard_correction.sh", "line_follow/run.sh",
                   "video_service/deploy/start_downcam.sh", "scripts/diagnostics/record_downcam.py",
                   "project_configuration.py"):
        (workspace / script).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / script, workspace / script)
    shutil.copytree(ROOT / "scripts/lib", workspace / "scripts/lib")
    (workspace / ".venv").symlink_to(ROOT / ".venv")
    source = workspace / "correction_service/correction_service"
    old = workspace / "install/correction_service/python"
    for package in (source, old / "correction_service"):
        shutil.copytree(ROOT / "correction_service/correction_service", package)
    native = Path(_correction_native.__file__)
    installed = workspace / native.relative_to(ROOT)
    installed.parent.mkdir(parents=True)
    shutil.copyfile(native, installed)
    shutil.copyfile(native, old / native.name)
    (old / "correction_service/shared_camera.py").write_text("# Old installation\n")
    setup = workspace / "install/local_setup.bash"
    setup.write_text(f'export PYTHONPATH="{old}:$PYTHONPATH"\n')
    profile = workspace / "config/aircraft/simulation/correction"
    profile.mkdir(parents=True)
    (profile / "general_settings.yaml").touch()
    for path in ("line_follow/worker.py", "video_service/downcam_node.py", "probe.py"):
        (workspace / path).write_text(PROBE)
    commands = workspace / "bin"
    commands.mkdir()
    for name, body in {
        "pgrep": "exit 1",
        "ros2": '''if [[ "$1" == pkg ]]; then echo "$ROOT/install/correction_service"; exit 0; fi
exec "$ROOT/.venv/bin/python" "$ROOT/probe.py"''',
    }.items():
        path = commands / name
        path.write_text("#!/bin/bash\n" + body)
        path.chmod(0o755)
    env = dict(os.environ, PATH=f"{commands}:/usr/bin", ROOT=str(workspace), CORRECTION_ROS_SETUP=str(setup),
               PYTHONPATH=f"{old}:{os.environ['PYTHONPATH']}")
    return workspace, env, [str(source / "shared_camera.py"), str(installed)]


@pytest.mark.parametrize("entry", ["correction", "line", "downcam", "diagnostic"])
def test_reader_uses_local_capture_sources_even_with_stale_install(camera_checkout, entry):
    """Read each entry's actual imports; device acquisition and ROS commands are replaced."""
    root, env, expected = camera_checkout
    command = {
        "correction": ["bash", root / "scripts/onboard/start_onboard_correction.sh"],
        "line": ["bash", root / "line_follow/run.sh"],
        "downcam": ["bash", root / "video_service/deploy/start_downcam.sh"],
        "diagnostic": [sys.executable, "-c",
                       "import runpy, sys; runpy.run_path(sys.argv[1])\n" + PROBE,
                       root / "scripts/diagnostics/record_downcam.py"],
    }[entry]
    result = subprocess.run(command, cwd=root.parent, env=env, capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines()[-2:] == expected
