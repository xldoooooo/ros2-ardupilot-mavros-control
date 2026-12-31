"""Own the native index only during scanning and return immutable NumPy offsets."""

import ctypes as ct
import hashlib
from functools import cache
from pathlib import Path

import numpy as np

SOURCE = Path(__file__).with_name("index.cpp")
BUILD = ".venv/bin/python -m visual_simulation.flight_log.build"
TYPES = 256  # One byte in the three-byte DataFlash header.


def binary():
    """Tie the shared object's ABI to this checkout's source."""
    version = hashlib.sha256(SOURCE.read_bytes()).hexdigest()[:16]
    return SOURCE.parents[1] / "local" / "flight_log" / f"index-{version}.so"


class _Result(ct.Structure):
    _fields_ = [
        ("offsets", ct.c_void_p * TYPES),
        ("counts", ct.c_size_t * TYPES),
        ("end", ct.c_size_t),
        ("error", ct.c_char_p),
    ]


@cache
def _library():
    try:
        lib = ct.CDLL(str(binary()))
        lib.dataflash_index.argtypes = [ct.c_void_p, ct.c_size_t, ct.POINTER(_Result)]
        lib.dataflash_index.restype = ct.c_void_p
        lib.dataflash_release.argtypes = [ct.c_void_p]
        lib.dataflash_release.restype = None
    except (OSError, AttributeError) as exc:
        raise RuntimeError(f"无法加载 BIN 索引库，请运行 {BUILD}。仍可打开已有回放记录。") from exc
    return lib


def scan(buffer):
    """Pin the read-only mapping during the call. Return offsets and the end of complete data."""
    lib = _library()
    out = _Result()
    data = np.frombuffer(buffer, np.uint8)
    size = data.size
    try:
        handle = lib.dataflash_index(data.ctypes.data, size, ct.byref(out))
    finally:
        del data
    if not handle:
        if out.error is None:
            raise MemoryError("BIN 索引内存不足")
        raise ValueError(f"{out.error.decode()} at offset {out.end}")
    try:
        dtype = np.dtype(np.uint32 if size <= 0xFFFFFFFF else np.uint64)
        offsets = {}
        for key, count in enumerate(out.counts):
            if not count:
                continue
            # string_at takes a C int length on Python 3.12. A single type's
            # table can exceed 2 GiB. Array.raw copies the full buffer to immutable bytes.
            block = (ct.c_char * (count * dtype.itemsize)).from_address(out.offsets[key])
            offsets[key] = np.frombuffer(block.raw, dtype=dtype, count=count)
        return offsets, out.end
    finally:
        lib.dataflash_release(handle)
