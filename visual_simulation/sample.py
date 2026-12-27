"""Headless known-pose fixture generator. No flight stack or fused pose is emulated."""

from math import ceil, dist, radians

import numpy as np

from .camera import Renderer
from .coordinates import extnav_pose, wrap
from .frames import store_frame
from .sensors import Exposures, Odin

SAMPLE_RATE = 100  # Known-pose and raw trajectory grid in Hz.


def trajectory(scene, options):
    """Piecewise-linear out-and-back, or a fixed 6-DoF preview pose."""
    points = scene["waypoints"]
    if options["pose"] is not None or not points:
        pose = options["pose"] or [0.0, 0.0, scene["ground_z"] + 1.5, 0.0, 0.0, 0.0]
        for _ in range(max(1, round(options["hold_s"] * SAMPLE_RATE))):
            yield list(pose), [0.0, 0.0, 0.0], -1, None
        return
    current = None
    for i, point in enumerate(points):
        goal = np.array([point["x"], point["y"], point["z"], 0.0, 0.0, radians(point.get("yaw_deg", 0.0))])
        if current is not None:
            length = dist(current[:3], goal[:3])
            delta = goal - current
            delta[5] = wrap(delta[5])
            # Each virtual endpoint appears once before the specified hold.
            ticks = max(1, ceil(SAMPLE_RATE * max(length / options["speed_m_s"], abs(delta[5]))))
            velocity = (delta[:3] * SAMPLE_RATE / ticks).tolist()
            for n in range(ticks):
                pose = current + delta * (n / ticks)
                pose[5] = wrap(pose[5])
                yield pose.tolist(), velocity, i, n / ticks
        current = goal
        for _ in range(max(1, round(options["hold_s"] * SAMPLE_RATE))):
            yield goal.tolist(), [0.0, 0.0, 0.0], i, 1.0


def run(rec, *, stopping=None):
    """Record analytic ground truth, raw and a correction-free local baseline."""
    m = rec.manifest
    cfg = m["experiment"]
    renderer = Renderer(m["scene"], m["image_camera"])
    clock = Exposures(cfg["video"], m["seed"])
    sensor = Odin(cfg, m["seed"])
    last_index = None
    last_valid = True
    for n, (pose, velocity, index, progress) in enumerate(trajectory(m["scene"], cfg["sample"])):
        if stopping is not None and stopping.is_set():
            raise KeyboardInterrupt
        t = n / SAMPLE_RATE
        stamp = rec.started_ns + round(t * 1e9)
        rec.append("truth", t, pose=pose, velocity=velocity, stamp_ns=stamp, clock="sample")
        rec.append(
            "reference",
            t,
            pose=pose,
            velocity=velocity,
            mode="sample",
            waypoint=index,
            progress=progress,
            stamp_ns=stamp,
        )
        if index != last_index:
            rec.event(
                "leg", f"已知轨迹 · 航点 {index + 1}" if index >= 0 else "固定姿态", waypoint=index, t=t
            )
            last_index = index
        observed = sensor.sample(t, pose, velocity)
        if observed is not None:
            raw, injection = observed
            arrival = stamp + round(cfg["odin"]["delay_s"] * 1e9)
            rec.append(
                "raw", t, **raw, **injection, stamp_ns=stamp, clock="sample", arrival_ns=arrival, valid=True
            )
            rec.append(
                "extnav",
                t,
                pose=extnav_pose(raw["pose"], cfg["offset"]),
                stamp_ns=stamp,
                arrival_ns=arrival,
                source="analytic_local",
            )
        if last_valid != (observed is not None):
            last_valid = observed is not None
            rec.event("odin", "恢复" if last_valid else "中断", t=t)
            if not last_valid:
                rec.append("raw", t, valid=False, stamp_ns=stamp, arrival_ns=stamp)
                rec.append("extnav", t, valid=False, stamp_ns=stamp, arrival_ns=stamp)
        exposure = clock.due(t)
        if exposure is None:
            continue
        if exposure["lost"]:
            rec.append("drops", t, **exposure, reason="model")
            continue
        row, _ = store_frame(rec, renderer, pose, exposure, t, stamp)
        rec.append(
            "frames",
            **row,
            latency_s=row["delay_s"],
            arrival_ns=stamp + round(row["delay_s"] * 1e9),
            speed=None,
        )
