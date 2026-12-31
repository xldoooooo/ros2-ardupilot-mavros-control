"""Offline timing, quantization and independent DataFlash cross-checks.

SIM_STATE carries no acquisition time. Match only uniquely identifiable states
in motion against captured FDM samples. Never assign it a guessed source stamp.
"""

from __future__ import annotations

import math

import numpy as np

from ..flight_log import open_log
from ..flight_rows import timed_columns
from ..metrics import resolution, stats
from .parameters import HOME

# AP_Math/definitions.h uses metres per 1e-7 degree of latitude.
NORTH_STEP_M = 0.011131884502145
# All six-decimal JSON fields have at most half a unit of rounding error.
HALF_UNIT = 0.50001e-6


def _period(seconds):
    """Separate source period from receive jitter and sustained rate."""
    dt = np.diff(seconds) * 1000
    if len(dt) == 0:
        return None
    return {
        "hz": 1000 / float(dt.mean()),
        "period_ms": stats(dt),
        "jitter_ms": stats(abs(dt - np.median(dt))),
    }


def _resolution(values):
    unique = np.unique(values)
    return float(np.min(np.diff(unique))) if len(unique) > 1 else None


def _angle(a, b):
    """Quaternion shortest separation, invariant to sign and decimal rounding."""
    an = a / np.linalg.norm(a, axis=1, keepdims=True)
    bn = b / np.linalg.norm(b, axis=1, keepdims=True)
    return np.degrees(2 * np.arccos(np.clip(np.abs((an * bn).sum(axis=1)), 0.0, 1.0)))


def _dataflash(path):
    """Read full-rate SIM truth and external poses. Axis conversion belongs to this study."""
    files = sorted((path / "sitl/logs").glob("*.BIN"))
    if not files:
        raise FileNotFoundError("缺少本次 SITL 的 DataFlash BIN，无法独立核验")
    fields = {
        "SIM": ("TimeUS", "Q1", "Q2", "Q3", "Q4"),
        "SIM2": ("TimeUS", "PE", "PN", "PD", "VE", "VN", "VD"),
        "VISP": ("TimeUS", "RTimeUS", "CTimeMS", "Ign", "PY", "PX", "PZ", "PErr", "AErr"),
    }
    tables = {name: [] for name in fields}
    for file in files:
        with open_log(file, allow_truncated_tail=True) as log:
            for name, labels in fields.items():
                if name not in log.counts:
                    continue
                previous = int(tables[name][-1]["TimeUS"][-1]) if tables[name] else None
                try:
                    columns = timed_columns(log, name, labels, previous_us=previous)
                except ValueError as exc:
                    raise ValueError(f"{file.name} · {exc}") from exc
                for down in ("PD", "VD", "PZ"):
                    if down in columns:
                        columns[down] *= -1
                tables[name].append(columns)
    if not all(tables.values()):
        raise ValueError("本次日志缺少 SIM、SIM2 或 VISP 记录")
    # Keep integer timestamps separate from float samples until matching is complete.
    def join(parts):
        if len(parts) == 1:
            return parts[0]
        return {key: np.concatenate([p[key] for p in parts]) for key in parts[0]}

    return tuple(join(parts) for parts in tables.values())


def _sim_state(stream, truth, wall, position):
    """Match with velocity, gyro and orientation. Position stays independent for scoring."""
    sample = np.asarray([r["velocity"] + r["quaternion_frd"] + r["gyro"] for r in truth])
    received = np.asarray([r["t"] for r in stream])
    observed = np.asarray(
        [
            [
                r["ve"],
                r["vn"],
                -r["vd"],
                r["q1"],
                r["q2"],
                r["q3"],
                r["q4"],
                r["xgyro"],
                -r["ygyro"],
                -r["zgyro"],
            ]
            for r in stream
        ]
    )
    # Search within half the phase-fit window, excluding ambiguous and static states.
    moving = np.linalg.norm(observed[:, :3], axis=1) > 0.05
    pairs = []
    for i in np.flatnonzero(moving):
        start, stop = np.searchsorted(wall, received[i] + np.array([-0.25, 0.25]))
        hit = np.flatnonzero((abs(sample[start:stop] - observed[i]) <= HALF_UNIT).all(axis=1))
        if len(hit) == 1:
            pairs.append((i, start + int(hit[0])))
    altitude = np.asarray([r["alt"] for r in stream])
    lat, lon, home_z, _ = HOME
    east = NORTH_STEP_M * math.cos(math.radians(lat))
    scale = np.array([east, NORTH_STEP_M])
    counts = np.asarray([[r["lon_int"], r["lat_int"]] for r in stream])
    legacy = np.asarray([[r["lon"], r["lat"]] for r in stream])
    result = {
        "timing": _period(received),
        "total": len(stream),
        "moving": int(moving.sum()),
        "unique_matches": len(pairs),
        "east_lsb_m": east,
        "north_lsb_m": NORTH_STEP_M,
        "min_step_int_m": [_resolution(c * k) for c, k in zip(counts.T, scale)],
        "min_step_float_m": [_resolution(c * k) for c, k in zip(legacy.T, scale)],
        "min_step_z_m": _resolution(altitude),
    }
    if pairs:
        i, j = np.asarray(pairs).T
        for name, values in (("int", counts), ("float", legacy)):
            xy = (values[i] - np.array([lon, lat]) * 1e7) * scale
            result[name + "_xy_m"] = stats(np.linalg.norm(xy - position[j, :2], axis=1))
        result.update(
            z_m=stats(abs(altitude[i] - home_z - position[j, 2])),
            attitude_deg=stats(_angle(observed[i, 3:7], sample[j, 3:7])),
            receive_minus_sample_ms=stats((received[i] - wall[j]) * 1000),
            abs_receive_minus_sample_ms=stats(abs(received[i] - wall[j]) * 1000),
        )
    return result


def _cross_check(sim, sim2, source_us, position, quaternion, tick_us):
    """SIM2 is written inside fill_fdm before stop_clock. SIM records current HAL time."""
    sim = np.column_stack(tuple(sim.values()))
    sim2 = np.column_stack(tuple(sim2.values()))

    def error(rows, shift, values):
        stamps = rows[:, 0] + shift
        j = np.searchsorted(source_us, stamps).clip(1, len(source_us) - 1)
        good = (
            (source_us[j] - source_us[j - 1] <= 2 * tick_us * 3)
            & (stamps >= source_us[0])
            & (stamps <= source_us[-1])
        )
        interp = np.asarray([np.interp(stamps[good], source_us, column) for column in values.T]).T
        return rows[good], interp

    def position_error(shift):
        rows, interpolated = error(sim2, shift, position)
        xy = np.linalg.norm(rows[:, 1:3] - interpolated[:, :2], axis=1)
        dynamic = np.linalg.norm(rows[:, 4:6], axis=1) > 0.05
        return stats(xy[dynamic]), stats(abs(rows[:, 3] - interpolated[:, 2]))

    xy, z = position_error(tick_us)
    states, measured = error(sim, 0, quaternion)
    return {
        "sim2_compensation_us": tick_us,
        "sim2_xy_before_m": position_error(0)[0],
        "sim2_xy_m": xy,
        "sim2_z_m": z,
        "sim_attitude_deg": stats(_angle(states[:, 1:], measured)),
    }


def _vision(rows, streams, truth):
    """Match FCU VISP.RTimeUS to actual MAVROS source stamps, not to receipt time."""
    mapping = {r["stamp_ns"] // 1000: r["source_s"] for r in truth}
    sent = {r["stamp_ns"] // 1000: r["pose"] for r in streams["extnav"]}
    remote = rows["RTimeUS"].tolist()
    paired = [i for i, stamp in enumerate(remote) if stamp in mapping and stamp in sent]
    out = {
        "total": len(remote),
        "not_ignored": int(np.count_nonzero(rows["Ign"] == 0)),
        "paired": len(paired),
        "position_noise_m": stats(rows["PErr"]),
        "yaw_noise_rad": stats(rows["AErr"]),
    }
    if paired:
        source = np.asarray([mapping[remote[i]] for i in paired])
        expected = np.asarray([sent[remote[i]][:3] for i in paired])
        actual = np.column_stack([rows[key][paired] for key in ("PY", "PX", "PZ")])
        out.update(
            receive_minus_source_ms=stats(rows["TimeUS"][paired] * 0.001 - source * 1e3),
            corrected_minus_source_ms=stats(rows["CTimeMS"][paired] - source * 1e3),
            xyz_m=stats(np.linalg.norm(expected - actual, axis=1)),
        )
    return out


def study(recording):
    """Compare original clocks and calculate bounds for this particular run."""
    streams = recording.streams
    truth = streams.get("truth", [])
    if recording.manifest["mode"] != "sitl" or not streams.get("sim_state") or len(truth) < 2:
        raise ValueError("真值核验需要含 FDM 与 SIM_STATE 的 SITL 记录")
    source = np.array([r["source_s"] for r in truth])
    wall = np.array([r["t"] for r in truth])
    arrival = np.array([r["arrival_ns"] for r in truth])
    seq = np.array([r["seq"] for r in truth])
    tick_us = round(float(np.median(np.diff(source) / np.diff(seq))) * 1e6)
    position = np.asarray([r["pose"][:3] for r in truth])
    position[:, 2] -= recording.manifest["scene"]["ground_z"]
    quat = np.asarray([r["quaternion_frd"] for r in truth])
    clock_ms = (arrival - np.array([r["stamp_ns"] for r in truth])) * 1e-6
    sim, sim2, visp = _dataflash(recording.path)
    check = _cross_check(sim, sim2, np.round(source * 1e6), position, quat, tick_us)
    fdm = {
        "native_tick_us": tick_us,
        "native_hz": 1e6 / tick_us,
        "recorded_source": _period(source),
        "recorded_arrival": _period((arrival - arrival[0]) * 1e-9),
        "gaps": recording.manifest.get("fdm_gaps"),
        "clock_signed_ms": stats(clock_ms),
        "clock_absolute_ms": stats(abs(clock_ms)),
        "min_step_m": [_resolution(column) for column in position.T],
        "speed_ratio": float((source[-1] - source[0]) / (wall[-1] - wall[0])),
    }
    return {
        "fdm": fdm,
        "dataflash": check,
        "sim_state": _sim_state(streams["sim_state"], truth, wall, position),
        "vision": _vision(visp, streams, truth),
        "resolution": resolution(truth),
    }
