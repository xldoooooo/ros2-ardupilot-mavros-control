"""Build the SITL bridge against the host's Jazzy headers and shared library."""

import os
import subprocess
import sysconfig
from pathlib import Path
from tempfile import TemporaryDirectory

from ..ue.StrawberrySim.Source.storage_guard import reserve
from . import HERE, binary


def build():
    """Install atomically so failed or concurrent builds leave a usable library."""
    target = binary()
    ros = Path("/opt/ros/jazzy")
    with reserve([(target.parent, 128_000_000)]):
        target.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=target.parent) as tmp:
            output = Path(tmp) / target.name
            subprocess.run(
                ["g++", "-std=c++17", "-O3", "-Wall", "-Wextra", "-Wpedantic", "-fPIC",
                 "-shared", "-pthread", "-fvisibility=hidden", "-isystem", ros / "include",
                 "-isystem", sysconfig.get_path("include"), HERE / "connection.cpp",
                 f"-L{ros}/lib", f"-Wl,-rpath,{ros}/lib", "-lmavconn", "-o", output],
                check=True, env=dict(os.environ, TMPDIR=tmp),
            )
            output.replace(target)
    return target


if __name__ == "__main__":
    print(build())
