"""Read completed flight logs as columns. No vehicle, renderer or network dependencies."""

from pathlib import Path

from .dataflash import DataFlash


def open_log(path, *, allow_truncated_tail=False):
    """Select a local file reader by format. Use as a context manager or call close()."""
    if Path(path).suffix.lower() == ".ulg":
        raise ValueError("尚未支持 PX4 ULog (.ulg)")
    return DataFlash(path, allow_truncated_tail=allow_truncated_tail)
