"""Read-only DataFlash catalog and on-demand NumPy column decoding.

The FMT storage code controls decoding. Display units and multipliers refer
to the raw wire value and are returned separately, without rescaling clocks.
"""

import mmap
import os
import warnings
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path
from struct import Struct
from types import MappingProxyType

import numpy as np

from ._native import scan

# FMT is the sole bootstrap record. All other layouts come from this file.
_FMT = 128
_DECLARATION = Struct("<3xBB4s16s64s")
_TYPES = {
    code: np.dtype(dtype)
    for code, dtype in {
        "b": "i1", "B": "u1", "M": "u1", "h": "<i2", "H": "<u2",
        "i": "<i4", "I": "<u4", "q": "<i8", "Q": "<u8", "f": "<f4", "d": "<f8",
        "c": "<i2", "C": "<u2", "e": "<i4", "E": "<u4", "L": "<i4",
        "n": "S4", "N": "S16", "Z": "S64", "a": ("<i2", 32),
    }.items()
}
# Centi-units and E7 coordinates. Division preserves scalar rounding.
_DIVISORS = {"c": 100., "C": 100., "e": 100., "E": 100., "L": 1e7}


@dataclass(frozen=True)
class Field:
    """Storage code and optional FMTU metadata. A '#' unit id denotes an instance."""

    code: str
    unit_id: str | None
    unit: str | None
    multiplier_id: str | None
    multiplier: float | None


def _text(raw):
    return raw.partition(b"\0")[0].decode("ascii")


@dataclass(frozen=True)
class _Format:
    name: str
    size: int
    codes: bytes
    labels: bytes
    position: int

    @cached_property
    def layout(self):
        """Validate only the requested type. Unknown encodings leave other messages readable."""
        location = f"{self.name} FMT at offset {self.position}"
        try:
            names = _text(self.labels).split(",")
            codes = _text(self.codes)
        except UnicodeDecodeError as exc:
            raise ValueError(f"{location} · invalid field encoding") from exc
        if len(names) != len(codes) or not all(names) or len(set(names)) != len(names):
            raise ValueError(f"{location} · invalid labels {names!r} for {codes!r}")
        start = 3  # The declared length includes sync and type.
        fields = {}
        for name, code in zip(names, codes):
            dtype = _TYPES.get(code)
            if dtype is None:
                raise ValueError(f"{location} · {name} unknown code {code!r}")
            fields[name] = (start, dtype, code)
            start += dtype.itemsize
        if start != self.size:
            raise ValueError(f"{location} · declared length {self.size}, calculated {start}")
        return fields


def _formats(buffer, positions):
    """Record late declarations and forbid aliases that would merge unrelated type ids."""
    ids, formats = {}, {}
    for position in positions:
        pos = int(position)
        key, size, raw_name, codes, labels = _DECLARATION.unpack_from(buffer, pos)
        try:
            name = _text(raw_name)
        except UnicodeDecodeError as exc:
            raise ValueError(f"invalid FMT name at offset {pos}") from exc
        if not name or (name == "FMT") != (key == _FMT):
            raise ValueError(f"invalid FMT name at offset {pos}")
        if ids.setdefault(name, key) != key:
            raise ValueError(f"conflicting FMT for {name} at offset {pos}")
        formats[name] = _Format(name, size, codes, labels, pos)
    if "FMT" not in ids:
        raise ValueError("missing FMT declaration at offset 0")
    bootstrap = formats["FMT"]
    if bootstrap.codes.partition(b"\0")[0] != b"BBnNZ":
        raise ValueError(f"invalid FMT layout at offset {bootstrap.position}")
    return MappingProxyType(ids), formats


class DataFlash:
    """An immutable index over a stable local BIN. Returned arrays survive close()."""

    def __init__(self, path: str | Path, *, allow_truncated_tail=False):
        """Map once. Only an incomplete final frame may be discarded, with explicit notice."""
        path = Path(path).expanduser()
        if path.suffix.lower() != ".bin" or not path.is_file():
            raise ValueError(f"需要本机 ArduPilot DataFlash .BIN 文件，收到 {path}")
        with path.open("rb") as stream:
            if not os.fstat(stream.fileno()).st_size:
                raise ValueError("empty BIN at offset 0")
            self._buffer = mmap.mmap(stream.fileno(), 0, access=mmap.ACCESS_READ)
        try:
            offsets, end = scan(self._buffer)
            self.truncated_at = None
            if end < len(self._buffer):
                left = len(self._buffer) - end
                part = "header" if left < 3 else "frame"
                error = f"{path.name} · truncated {part} at offset {end}"
                if not allow_truncated_tail or not end:
                    raise ValueError(error)
                self.truncated_at = end
                warnings.warn(f"{error}，已忽略末尾 {left} 字节，仅读取完整帧", stacklevel=3)
            self.message_ids, self._formats = _formats(self._buffer, offsets.get(_FMT, ()))
            empty = offsets[_FMT][:0]
            self._rows = {name: offsets.get(key, empty) for name, key in self.message_ids.items()}
            self.counts = {name: len(rows) for name, rows in self._rows.items() if len(rows)}
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self._buffer.close()

    def fields(self, name: str) -> tuple[str, ...]:
        """Return declared column names in storage order."""
        return tuple(self._formats[name].layout)

    def offsets(self, name: str) -> np.ndarray:
        """Return read-only frame starts in original file order."""
        return self._rows[name]

    def read(self, name: str, fields, *, raw=False) -> dict[str, np.ndarray]:
        """Gather selected fields into contiguous arrays. raw=True preserves fixed-point integers."""
        if self._buffer.closed:
            raise ValueError("BIN 已关闭")
        spec = self._formats[name]
        layout = spec.layout
        if isinstance(fields, str):
            fields = (fields,)
        selected = {key: layout[key] for key in fields}
        if not selected:
            return {}
        rows = self._rows[name]
        divisors = {} if raw else _DIVISORS
        if not len(rows):
            return {k: np.empty(0, "f8" if code in divisors else dtype)
                    for k, (_, dtype, code) in selected.items()}

        # A one-byte stride makes each validated frame offset a NumPy index.
        n = len(self._buffer) - spec.size + 1
        if len(selected) == 1:
            key, (start, dtype, code) = next(iter(selected.items()))
            col = np.ndarray(n, dtype, self._buffer, start, (1,))[rows]
            return {key: col / divisors[code] if code in divisors else col}

        # Gather the enclosing byte span once. Split the packed rows in cache.
        first = min(pos for pos, _, _ in selected.values())
        width = max(pos + dtype.itemsize for pos, dtype, _ in selected.values()) - first
        packed = np.ndarray(n, f"V{width}", self._buffer, first, (1,))[rows]
        columns = {}
        for key, (pos, dtype, code) in selected.items():
            col = np.ndarray(len(rows), dtype, packed, pos - first, (width,))
            columns[key] = col / divisors[code] if code in divisors else col.copy()
        return columns

    @cached_property
    def _units(self):
        """Resolve the file's own unit tables lazily, including declarations after data."""
        def records(name, *fields):
            if name not in self.counts:
                return ()
            return zip(*self.read(name, fields, raw=True).values())

        units = {chr(k): _text(v) for k, v in records("UNIT", "Id", "Label")}
        multipliers = {chr(k): float(v) for k, v in records("MULT", "Id", "Mult")}
        links = {int(k): (_text(u), _text(m))
                 for k, u, m in records("FMTU", "FmtType", "UnitIds", "MultIds")}
        return units, multipliers, links

    def metadata(self, name: str) -> dict[str, Field]:
        """Describe the raw columns without multiplying an already decoded value."""
        units, multipliers, links = self._units
        unit_ids, mult_ids = links.get(self.message_ids[name], ("", ""))
        result = {}
        for i, (label, (_, _, code)) in enumerate(self._formats[name].layout.items()):
            unit = unit_ids[i:i + 1] or None
            mult = mult_ids[i:i + 1] or None
            result[label] = Field(code, unit, units.get(unit), mult, multipliers.get(mult))
        return result
