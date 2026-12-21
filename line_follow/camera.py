"""The real downward camera. Only the selected process opens V4L2.

Capture runs independently in the shared UVC reader. The geometry and detection
code never open a device and have no access to Tag state.
"""
import logging
import os
import shutil
import subprocess
import time
from contextlib import closing, contextmanager
from pathlib import Path

from _correction_native import UvcCapture


def _check_lens(profile):
    """Avoid re-setting a matching profile on short handovers, verify every value."""
    from correction_service.camera_process import CameraProcess

    names = ",".join(profile.lens_controls)
    read = subprocess.run(["v4l2-ctl", "-d", profile.camera.device, "--get-ctrl", names],
                          capture_output=True, text=True, timeout=3, check=False)
    observed = {}
    for line in read.stdout.splitlines():
        name, _, value = line.partition(":")
        try:
            observed[name.strip()] = int(value.split()[0])
        except (ValueError, IndexError):
            continue
    if read.returncode or observed != profile.lens_controls:
        CameraProcess(profile.camera, profile.lens_controls, Path(os.devnull),
                      logging.getLogger("line_follow")).apply_lens_controls()


@contextmanager
def camera(profile):
    """Own the same configured camera as Tag, from STREAMON through close."""
    cfg = profile.camera
    if shutil.which("fuser") and subprocess.run(
            ["fuser", cfg.device], capture_output=True, timeout=3, check=False).returncode == 0:
        raise RuntimeError("下视相机已被占用")
    with closing(UvcCapture(cfg.device, cfg.width, cfg.height, cfg.fps)) as reader:
        yield reader


def ready_since(reader, profile):
    """Do not admit any frame captured before stream and lens verification."""
    if reader.latest() is None:
        raise RuntimeError("下视相机未交付首帧")
    _check_lens(profile)
    return time.monotonic_ns()
