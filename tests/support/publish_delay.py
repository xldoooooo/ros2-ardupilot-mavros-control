"""Compile the one-shot DDS hook for isolated publication and telemetry replays."""
import os
from pathlib import Path
import subprocess

import pytest


@pytest.fixture(scope="session")
def publish_delay_library(tmp_path_factory):
    """Compile the isolated publish hook using the already-sourced ROS installation."""
    output = tmp_path_factory.mktemp("publish-hook") / "delay.so"
    includes = set()
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        base = Path(prefix) / "include"
        if base.is_dir():
            includes.add(str(base))
            includes.update(str(p) for p in base.iterdir() if p.is_dir())
    subprocess.run(["g++", "-std=c++17", "-O2", "-shared", "-fPIC",
                    *["-I" + p for p in sorted(includes)],
                    str(Path(__file__).resolve().parents[1] / "flight" / "publish_delay.cpp"),
                    "-o", str(output), "-ldl", "-pthread"], check=True)
    return output
