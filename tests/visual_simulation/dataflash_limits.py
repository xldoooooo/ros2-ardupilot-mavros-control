"""Explicit DataFlash size-limit test, outside the ordinary pytest suite.

Requires a 64-bit process, about 13 GB of RAM and 4.30 GB of temporary disk.
Use the real workspace capacity ledger. Remove the generated BIN on exit.
"""

import sys
from pathlib import Path
from struct import pack
from tempfile import TemporaryDirectory

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from visual_simulation.flight_log import open_log
from visual_simulation.ue.StrawberrySim.Source.storage_guard import LOCAL, reserve

SYNC = b"\xa3\x95"  # The following byte is the message id.
# Both 32- and 64-bit offset tables exceed the signed C int length limit.
COUNT = (1 << 29) + 4
BOUNDARY = 1 << 32  # First file size that selects 64-bit indexing.


def _fmt(key, size, name, codes, labels):
    return pack("<3sBB4s16s64s", SYNC + b"\x80", key, size, name, codes, labels)


def _repeat(stream, frame, count):
    """Write bounded blocks even for hundreds of millions of records."""
    block = 1 << 16
    chunk = frame * block
    for _ in range(count // block):
        stream.write(chunk)
    stream.write(frame * (count % block))


def _verify(path, dtype, marker=None):
    """Check every offset, including the joins between blocks, without another huge array."""
    with open_log(path) as log:
        rows = log.offsets("MANY")
        assert rows.dtype == dtype and len(rows) == COUNT and not rows.flags.writeable
        block = 1 << 20
        for start in range(0, COUNT, block):
            part = rows[start:start + block]
            assert int(part[0]) == 2 * 89 + start * 7 and np.all(np.diff(part) == 7)
        if marker is not None:
            assert int(log.offsets("MARK")[0]) == marker >= BOUNDARY
            assert log.read("MARK", "TimeUS")["TimeUS"].item() == 2**64 - 1
        print(f"{path.stat().st_size} bytes, {len(rows)} records, {rows.nbytes} bytes of {rows.dtype} offsets")


def main():
    """Grow one BIN past 4 GiB. A former 32-bit byte count returned only four offsets."""
    marker = SYNC + b"\xff" + pack("<Q", 2**64 - 1)
    with reserve([(LOCAL, BOUNDARY + 255 + len(marker))]):
        LOCAL.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=LOCAL) as tmp:
            path = Path(tmp) / "limits.BIN"
            with path.open("xb") as stream:
                stream.write(_fmt(128, 89, b"FMT", b"BBnNZ", b"Type,Length,Name,Format,Columns"))
                stream.write(_fmt(1, 7, b"MANY", b"I", b"Value"))
                _repeat(stream, SYNC + b"\1" + pack("<I", 7), COUNT)
            _verify(path, np.uint32)
            with path.open("ab") as stream:
                stream.write(_fmt(2, 255, b"PAD", b"ZZZNNNQI", b"a,b,c,d,e,f,g,h"))
                stream.write(_fmt(255, len(marker), b"MARK", b"Q", b"TimeUS"))
                _repeat(stream, SYNC + b"\2" + bytes(252), (BOUNDARY - stream.tell() + 254) // 255)
                offset = stream.tell()
                stream.write(marker)
            _verify(path, np.uint64, offset)


if __name__ == "__main__":
    main()
