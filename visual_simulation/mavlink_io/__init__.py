"""Load the local SITL-only libmavconn bridge on demand."""

import hashlib
import importlib.util
import sysconfig
from functools import cache
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUILD = ".venv/bin/python -m visual_simulation.mavlink_io.build"


def binary():
    """Match the worker's Python ABI and the native sources in this checkout."""
    digest = hashlib.sha256()
    for name in ("connection.cpp", "messages.hpp", "build.py"):
        digest.update((HERE / name).read_bytes())
    suffix = sysconfig.get_config_var("EXT_SUFFIX")
    return HERE.parent / "local" / "mavlink_io" / f"_sitl_mavlink-{digest.hexdigest()[:16]}{suffix}"


@cache
def load():
    """Load without adding a writable build directory to the Python search path."""
    try:
        spec = importlib.util.spec_from_file_location("_sitl_mavlink", binary())
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    except (ImportError, OSError) as exc:
        raise RuntimeError(f"隔离 SITL 无法加载 libmavconn 遥测桥，请运行 {BUILD} · {exc}") from exc
