"""Build the optional DataFlash indexer locally, without ROS or a vehicle SDK."""

import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from ..ue.StrawberrySim.Source.storage_guard import reserve
from ._native import SOURCE, binary


def build():
    """Compile into a temporary directory and install a complete shared object atomically."""
    target = binary()
    # Compiler temporaries, output and replacement library on the same disk.
    with reserve([(target.parent, 32_000_000)]):
        target.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=target.parent) as tmp:
            output = Path(tmp) / target.name
            subprocess.run(
                ["g++", "-std=c++17", "-O3", "-Wall", "-Wextra", "-Wpedantic", "-Wconversion",
                 "-fPIC", "-shared", SOURCE, "-o", output],
                check=True, env=dict(os.environ, TMPDIR=tmp),
            )
            output.replace(target)
    return target


if __name__ == "__main__":
    print(build())
