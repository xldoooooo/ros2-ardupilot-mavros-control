"""Compare one-leg path-follow and motion-guard SITL runs without writing any data."""

import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from ground_station_core.models import MotionGuardMode, MotionGuardState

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
    # Prefer the issued attitude mapping, preserving compatibility with old recordings.
    cmd = np.array([r.get("mapped_acceleration", r["acceleration"])[:2] for r in controls]) @ axis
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
    # Do not count gaps in the diagnostic feed as a sustained controller command.
    run = longest = positive_dv = 0.0
    for i, dt in enumerate(np.diff(t)):
        if cmd[i] > 0 and refs[i + 1]["seq"] == refs[i]["seq"] + 1:
            run += dt
            positive_dv += dt * cmd[i]
            longest = max(longest, run)
        else:
            run = 0.0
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
        "control_positive_longest_s": longest,
        "control_positive_dv_m_s": positive_dv,
        "control_a_mean_m_s2": cmd.mean(),
        "control_a_peak_m_s2": cmd.max(),
        "control_a_min_m_s2": cmd.min(),
    }


def _guard_evidence(streams, statuses, start, end, freeze, expected, origin, axis):
    """Distinguish a guard indication from an actual override, including intrinsic path braking."""
    controls = [r for r in streams["control"] if start <= r["t"] < end]
    if not expected and not any("motion_guard" in r for r in controls):
        return None  # Pre-3.12 recordings have no guard evidence.
    mode = MotionGuardMode[(expected or "monitor").upper()]
    locked = sorted({r["locked_motion_guard"] for r in statuses if "locked_motion_guard" in r})
    active = sorted({r["motion_guard"] for r in controls if "motion_guard" in r})
    verified = locked == active == [mode] and all(
        "motion_guard_state" in r and "motion_guard" in r and "along_track_braking" in r for r in controls
    )
    onset = freeze.get("disturbance", {}).get("t")
    release = freeze.get("disturbance_end", {}).get("t")
    transitions = []
    for state, rows in itertools.groupby(controls, key=lambda r: r.get("motion_guard_state")):
        if state is not None:
            transitions.append((next(rows)["t"], MotionGuardState(state)))
    suspects = [t for t, state in transitions if state == MotionGuardState.SUSPECT]
    # The brake remains applied while checking recovery. A failed check is the same episode.
    held = (MotionGuardState.BRAKING, MotionGuardState.RECOVERING)
    overrides = None
    if all("along_track_braking" in r for r in controls):
        overrides = sum(int(applied) for applied, _ in itertools.groupby(
            controls, key=lambda r: r["along_track_braking"]))
        if mode == MotionGuardMode.ENFORCE:
            verified = verified and all(
                r["along_track_braking"] == (r.get("motion_guard_state") in held) for r in controls
            )
    triggers = [t for i, (t, state) in enumerate(transitions)
                if state == MotionGuardState.BRAKING and (i == 0 or transitions[i - 1][1] not in held)]
    detected = next((t for t in triggers if onset is not None and t >= onset), None)
    normal = next((t for t, state in transitions if detected is not None and t > detected
                   and state == MotionGuardState.NORMAL), None)
    # A normal tick need not be a durable return: a second stall can follow the restart.
    resumed = next((t for t, state in transitions if detected is not None and t > triggers[-1]
                    and state == MotionGuardState.NORMAL), None)
    result = {
        "requested": expected,
        "locked": locked,
        "active": active,
        "verified": verified,
        "states": [state.name.lower() for _, state in transitions],
        "details": list(dict.fromkeys(r["motion_guard_detail"] for r in statuses if r.get("motion_guard_detail"))),
        "suspects": len(suspects),
        "triggers": len(triggers),
        "false_suspects": sum(onset is None or t < onset for t in suspects),
        "false_triggers": sum(onset is None or t < onset for t in triggers),
        "along_track_brakes": overrides,
        "brakes": overrides if verified and mode == MotionGuardMode.ENFORCE else 0,
        "trigger_delay_s": detected - onset if detected is not None else None,
        "recovered": resumed is not None if detected is not None else None,
        "recovery_delay_s": normal - release if normal is not None and release is not None else None,
        "final_recovery_delay_s": resumed - release if resumed is not None and release is not None else None,
    }
    if triggers:
        # Measure the same interval even in monitor-only mode. Path following also has
        # its own controller limits, so falling FDM speed alone does not prove intervention.
        first = detected if detected is not None else triggers[0]
        stop = next((t for t, state in transitions if t > first and state not in held), end)
        result["first_brake_s"] = stop - first if result["brakes"] else None
        try:
            interval = _window(streams, first, stop, origin, axis)
        except ValueError as exc:
            result["triggered_incomplete"] = str(exc)
        else:
            for key in ("fdm_v_peak_m_s", "fdm_speed_xy_peak_m_s", "fdm_dv_m_s", "fdm_v_min_m_s",
                        "fdm_v_end_m_s", "fdm_progress_m", "control_a_mean_m_s2", "control_a_peak_m_s2",
                        "control_positive_longest_s", "control_positive_dv_m_s"):
                result["triggered_" + key] = interval[key]
    return result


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
        # An abort and even a LAND request do not prove the aircraft has stopped.
        # The FDM may outlive the controller logs. Do not infer a new mission from it.
        tail = [r for r in streams["truth"] if r["t"] >= end] if final else []
        if tail:
            xy = np.array([r["pose"][:2] for r in tail])
            velocity = np.array([r["velocity"][:2] for r in tail])
            result["abort_to_record_end"] = {
                "observed_s": tail[-1]["t"] - end,
                "fdm_speed_xy_peak_m_s": np.linalg.norm(velocity, axis=1).max(),
                "overshoot_m": max(0.0, ((xy - target) @ axis).max()),
            }
        # Recovery of the mission controller and handover to hover are different control modes.
        land = next((r["t"] for r in events if r["t"] > end and r.get("command") == "land"), None)
        if land is not None:
            try:
                result["after_abort"] = _window(streams, end, land, origin, axis)
            except ValueError as exc:
                result["incomplete"] = str(exc)
    freeze = {r["stage"]: r for r in events if r.get("detail") == "odin_freeze" and start <= r["t"] < end}
    guard = _guard_evidence(streams, statuses, start, end, freeze, cfg.get("motion_guard"), origin, axis)
    if guard is not None:
        result["guard"] = guard
        if not guard["verified"]:
            result["incomplete"] = "运动保护缺少回读，或模式、状态与制动执行不一致"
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
        if "passed" in row:
            result["batch_passed"] = row["passed"]
        expected_abort = row.get("passed") and row.get("expected") == "failed" and "leg" in result
        failed |= ("error" in result and not expected_abort) or "incomplete" in result or row.get("passed") is False
        print(json.dumps({"name": row["name"], **result}, ensure_ascii=False, allow_nan=False))
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
