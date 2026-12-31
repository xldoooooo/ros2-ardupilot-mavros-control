"""Validate FCU time series for offline use and adapt them to replay records.

Merge by frame offset. FCU timestamps of different message types can be
slightly out of order, even on a single uninterrupted boot.
"""

import warnings
from collections import namedtuple

import numpy as np

# Only the fields consumed by the track and interval logic are materialized.
_FIELDS = {
    "ARM": "TimeUS ArmState",
    "EV": "TimeUS Id",
    "MODE": "TimeUS ModeNum",
    "XKF4": "TimeUS PI",
    "XKF1": "TimeUS C PE PN PD Roll Pitch Yaw VE VN VD",
    "VISP": "TimeUS PX PY PZ R P Y RTimeUS Rst Ign",
}
_OPTIONAL = {"RTimeUS": None, "Rst": None, "Ign": False}  # Older VISP layouts.
# Never treat a floating NaN as an ARM edge, instance id or validity flag.
_DISCRETE = {"ArmState", "Id", "ModeNum", "PI", "C", "Rst", "Ign"}


def _record(name, fields):
    record = namedtuple(name, fields)
    record.get_type = lambda self: name
    return record


_ROWS = {name: _record(name, fields) for name, fields in _FIELDS.items()}


def timed_columns(log, name, fields, *, previous_us=None):
    """Require scalar data on one FCU clock. A remote clock can reset independently."""
    try:
        data = log.read(name, fields)
    except KeyError as exc:
        raise ValueError(f"BIN 缺少 {name}.{exc.args[0]} 字段") from exc
    for field, values in data.items():
        if values.ndim != 1 or values.dtype.kind not in "iuf":
            raise ValueError(f"BIN {name}.{field} 需要标量数值")
        if field in ("TimeUS", "RTimeUS") and values.dtype.kind != "u":
            raise ValueError(f"BIN {name}.{field} 需要无符号整数微秒")
        if field in _DISCRETE and values.dtype.kind == "f":
            raise ValueError(f"BIN {name}.{field} 需要整数")
    stamps = data["TimeUS"]
    backwards = np.flatnonzero(stamps[1:] < stamps[:-1])
    reset = previous_us is not None and len(stamps) and int(stamps[0]) < previous_us
    if reset or backwards.size:
        offset = log.offsets(name)[0 if reset else backwards[0] + 1]
        raise ValueError(f"{name}.TimeUS 回退，无法跨重启边界拼接轨迹 · offset {offset}")
    return data


def _stream(log, name):
    """Use Python scalar values at the boundary of the historical Flight API."""
    row = _ROWS[name]
    available = log.fields(name)
    selected = [key for key in row._fields if key in available or key not in _OPTIONAL]
    data = timed_columns(log, name, selected)
    offsets = log.offsets(name)
    if name == "XKF4":
        # Only PI transitions affect the primary lane. Keep the preceding different
        # stamp as a separator so a transition cannot move into an earlier group.
        pi = data["PI"]
        stamps = data["TimeUS"]
        changes = np.flatnonzero(pi[1:] != pi[:-1]) + 1
        before = np.searchsorted(stamps, stamps[changes]) - 1
        keep = np.unique(np.r_[0, changes, before[before >= 0]])
        offsets = offsets[keep]
        data = {k: v[keep] for k, v in data.items()}
    columns = [data[key].tolist() if key in data else [_OPTIONAL[key]] * len(offsets)
               for key in row._fields]
    return offsets, map(row, *columns)


def replay_rows(log, *, airborne=False, edges_only=False):
    """Isolate optional records that cannot be decoded, keeping the primary track usable."""
    names = ["ARM"]
    if airborne or edges_only:
        names.append("EV")
    if not edges_only:
        names.extend(("MODE", "XKF4", "XKF1", "VISP"))
    streams = []
    for name in names:
        if name not in log.counts:
            continue
        try:
            streams.append(_stream(log, name))
        except ValueError as exc:
            if name not in ("MODE", "VISP") and not (name == "EV" and edges_only and streams):
                raise
            warnings.warn(f"{exc}，已跳过 {name} 记录", stacklevel=2)
    if not streams:
        return iter(())
    # Each stream is already ordered. Sort just the numeric offsets, then take
    # the next row of the selected type without building a Python heap per frame.
    offsets, rows = zip(*streams)
    order = np.argsort(np.concatenate(offsets), kind="stable")
    kinds = np.repeat(np.arange(len(rows)), [len(a) for a in offsets])[order]
    return (next(rows[i]) for i in kinds.tolist())
