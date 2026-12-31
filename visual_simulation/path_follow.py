"""Compare one-leg SITL runs from experiments/path-follow.yaml, without writing any data."""

import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from .line.score import motion
from .recording import Recording, batch_records


def _window(streams, start, end, origin, axis):
    """Use measured FDM time for acceleration and same-cycle references for controller error."""
    truth = [r for r in streams["truth"] if start <= r["t"] < end]
    controls = [r for r in streams["control"] if start <= r["t"] < end]
    # Observer._tracking splits one TrackingSample in two. Only the reference carries seq.
    by_stamp = {r["stamp_ns"]: r for r in streams["reference"] if start <= r["t"] < end}
    if len(truth) < 2 or not controls or any(r["stamp_ns"] not in by_stamp for r in controls):
        raise ValueError("窗口缺少 FDM 真值或同周期参考与控制样本")
    refs = [by_stamp[r["stamp_ns"]] for r in controls]
    data = motion(truth)
    v = data["vel"] @ axis
    a = data["acc"] @ axis
    lateral = (data["xy"] - origin) @ [-axis[1], axis[0]]
    cmd = np.array([r["acceleration"][:2] for r in controls]) @ axis
    measured_v = np.array([r["velocity"][:2] for r in controls]) @ axis
    v_ref = np.array([r["velocity"][:2] for r in refs]) @ axis
    measured = np.array([r["position"][:2] for r in controls]) @ axis
    ref = np.array([r["pose"][:2] for r in refs]) @ axis
    if not np.isfinite(a).any():
        raise ValueError("FDM 采样间隔过大，无法计算加速度")
    # A fresh Odin stream can coexist with a divergent EKF. Pair the controller's actual
    # measurements with preceding truth, using the same 20 ms coverage limit as line.score.
    t = np.array([r["t"] for r in controls])
    idx = np.searchsorted(data["t"], t, side="right") - 1
    valid = (idx >= 0) & (t - data["t"][idx] <= 0.020)
    if not valid.any():
        raise ValueError("窗口内无可配对的 FDM 与机载控制样本")
    lag = data["xy"][idx[valid]] @ axis - measured[valid]
    peak = data["t"][v.argmax()]
    before_peak = cmd[t <= peak]
    return {
        "fdm_v_start_m_s": v[0],
        "fdm_v_end_m_s": v[-1],
        "fdm_dv_m_s": v[-1] - v[0],
        "fdm_progress_m": (data["xy"][-1] - data["xy"][0]) @ axis,
        "fdm_v_peak_m_s": v.max(),
        "fdm_v_peak_at_s": peak - start,
        "fdm_v_min_m_s": v.min(),
        "fdm_speed_xy_peak_m_s": max(data["speed_m_s"]),
        "fdm_a_peak_m_s2": np.nanmax(a),
        "fdm_a_min_m_s2": np.nanmin(a),
        "cross_track_rms_m": np.sqrt(np.mean(lateral**2)),
        "cross_track_max_m": np.abs(lateral).max(),
        "ref_v_peak_m_s": v_ref.max(),
        "ref_lead_peak_m": (ref - measured).max(),
        "ref_progress_m": ref[-1] - ref[0],
        "measured_progress_m": measured[-1] - measured[0],
        "measured_lag_peak_m": lag.max(),
        "measured_lag_peak_at_s": t[valid][lag.argmax()] - start,
        "measured_v_mean_m_s": measured_v.mean(),
        "control_a_until_v_peak_m_s2": before_peak.mean() if before_peak.size else None,
        "control_a_mean_m_s2": cmd.mean(),
        "control_a_peak_m_s2": cmd.max(),
        "control_a_min_m_s2": cmd.min(),
    }


def score(record):
    """Keep arrival, incomplete missions and actual fault intervals distinct."""
    manifest, streams = record.manifest, record.streams
    points = manifest["scene"]["waypoints"]
    if manifest["mode"] != "sitl" or len(points) != 2:
        raise ValueError("需单航段、两个航点的隔离 SITL 记录")
    origin, target = np.array([[p["x"], p["y"]] for p in points], dtype=float)
    length = np.linalg.norm(target - origin)
    if not length:
        raise ValueError("需要非零水平航段")
    axis = (target - origin) / length
    events = streams["events"]
    start = next((r["t"] for r in events if r["stage"] == "leg" and r.get("waypoint") == 1), None)
    if start is None:
        raise ValueError("未开始第二航点")
    final = next(
        (r for r in events if r["t"] > start and r.get("command") == "waypoints" and r.get("final")), None
    )
    # An aborted mission may lose its terminal receipt. Never include the subsequent landing.
    end = (
        final["t"]
        if final
        else max((r["t"] for r in streams["reference"] if r.get("waypoint") == 1), default=start)
    )
    arrived = final is not None and final["stage"] == "command"
    positions = np.array([r["pose"][:2] for r in streams["truth"] if start <= r["t"] < end])
    if not positions.size:
        raise ValueError("航段缺少 FDM 真值")
    cfg = manifest["experiment"]
    statuses = [r for r in streams["status"] if start <= r["t"] < end and r["locked"]]
    result = {
        "status": manifest["status"],
        "landed": bool(streams["status"] and streams["status"][-1].get("on_ground")
                       and not streams["status"][-1]["armed"]),
        "terminal": final["stage"] if final else None,
        "strategy": cfg["strategy"],
        "generator": cfg["generator"],
        "line_counts": manifest.get("line_counts"),
        "locked_generators": sorted({r["locked_generator"] for r in statuses}),
        "active_generators": sorted({r["generator"] for r in statuses}),
        "arrival_s": end - start if arrived else None,
        "arrival_error_xy_m": np.linalg.norm(positions[-1] - target) if arrived else None,
        "overshoot_m": max(0.0, ((positions - target) @ axis).max()),
        "leg": _window(streams, start, end, origin, axis),
    }
    if not arrived:
        result["error"] = (final or {}).get("detail") or "缺少航点任务终态"
        # Recovery of the mission controller and handover to hover are different control modes.
        land = next((r["t"] for r in events if r["t"] > end and r.get("command") == "land"), None)
        if land is not None:
            try:
                result["after_abort"] = _window(streams, end, land, origin, axis)
            except ValueError as exc:
                result["incomplete"] = str(exc)
    freeze = {r["stage"]: r for r in events if r.get("detail") == "odin_freeze" and start <= r["t"] < end}
    if not freeze and not any(d["action"] == "odin_freeze" for d in cfg["disturbances"]):
        return result
    if "disturbance" not in freeze:
        result["incomplete"] = "航段内未触发冻结"
        return result
    lo = freeze["disturbance"]["t"]
    stop = freeze.get("disturbance_end")
    hi = stop["t"] if stop else end
    try:
        raw = [r for r in streams["raw"] if lo <= r["t"] < hi and r.get("frozen")]
        if len({r["stamp_ns"] for r in raw}) < 2:
            raise ValueError("缺少持续刷新时间戳的 Odin 冻结样本")
        result["freeze"] = _window(streams, lo, hi, origin, axis)
        result["freeze"].update(
            source_duration_s=stop["source_s"] - freeze["disturbance"]["source_s"] if stop else None,
            raw_samples=len(raw),
            raw_v_body_x_m_s=raw[0]["velocity"][0],
            raw_motion_m=np.linalg.norm(np.ptp([r["pose"][:2] for r in raw], axis=0)),
        )
        if not stop:
            raise ValueError("任务提前结束，仅报告已观测的冻结期")
        # Split the measured window so a brief spike cannot be mistaken for sustained acceleration.
        thirds = np.linspace(lo, hi, 4)
        parts = [_window(streams, a, b, origin, axis) for a, b in itertools.pairwise(thirds)]
        for key in ("fdm_dv_m_s", "control_a_mean_m_s2"):
            result["freeze"][key + "_thirds"] = [part[key] for part in parts]
        if arrived or any(hi <= r["t"] < end for r in streams["control"]):
            result["recovery"] = _window(streams, hi, end, origin, axis)
    except ValueError as exc:
        result["incomplete"] = str(exc)
    return result


def main():
    """Print one JSON object per selected attempt, continuing after missing evidence."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="单次记录或批次目录")
    root = parser.parse_args().path
    records = batch_records(root) if (root / "batch.json").exists() else [({"name": root.name}, root)]
    failed = False
    for row, folder in records:
        try:
            result = score(Recording(folder))
        except (KeyError, OSError, ValueError) as exc:
            result = {"error": str(exc)}
        failed |= "error" in result or "incomplete" in result
        print(json.dumps({"name": row["name"], **result}, ensure_ascii=False, allow_nan=False))
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
