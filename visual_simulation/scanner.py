"""Metric first-return scans and independent swept body clearance in ENU."""

import math

import numpy as np

from .camera import camera_transform

# Synthetic geometry only. Four circular blade sweeps are bounded by spheres.
DEFAULT_BODY = {"hub_xy_m": 0.16, "rotor_radius_m": 0.14, "body_radius_m": 0.15}


def rays(horizontal=110, vertical=70, step=1):
    """A +X forward rectangular angular grid in the lidar's FLU frame."""
    if not (0 < horizontal <= 360 and 0 < vertical <= 180 and 0 < step <= min(horizontal, vertical)):
        raise ValueError("扫描视场或角分辨率无效")
    a, e = np.meshgrid(
        *[np.radians(np.linspace(-w / 2, w / 2, math.ceil(w / step) + 1)) for w in (horizontal, vertical)]
    )
    return np.column_stack(
        ((np.cos(e) * np.cos(a)).ravel(), (np.cos(e) * np.sin(a)).ravel(), np.sin(e).ravel())
    )


def first_hits(origin, directions, boxes):
    """Intersect finite axis-aligned boxes. Parallel rays on a face remain valid."""
    nearest = np.full(len(directions), np.inf)
    parallel = np.abs(directions) < 1e-12
    for box in boxes:
        half = np.asarray(box["size"]) / 2
        delta = np.subtract(box["center"], origin)
        with np.errstate(divide="ignore", invalid="ignore"):
            a = (delta - half) / directions
            b = (delta + half) / directions
        enter = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
        leave = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
        missed = np.any(parallel & (np.abs(delta) > half), axis=1)
        hit = np.where(enter > 0, enter, leave)
        valid = (leave >= enter) & (hit > 0) & ~missed
        np.minimum(nearest, hit, where=valid, out=nearest)
    return nearest


def scan(pose, estimate, directions, boxes, mount, rng):
    """Cast from truth, then register local returns with the separate estimated pose."""
    local, _ = camera_transform([0, 0, 0, *np.radians(mount["rpy_deg"])], np.eye(4))
    transform = np.eye(4)
    transform[:3, :3] = local
    transform[:3, 3] = mount["offset"]
    rotation, origin = camera_transform(pose, transform)
    distances = first_hits(origin, directions @ rotation.T, boxes)
    keep = (distances <= mount["range_m"]) & np.isfinite(distances)
    ranges = distances[keep] + rng.normal(0, mount["noise_m"], keep.sum())
    estimated, center = camera_transform(estimate, transform)
    return (center + (directions[keep] * ranges[:, None]) @ estimated.T).astype("<f4")


def _signed(delta, half):
    outside = np.abs(delta) - half
    return np.linalg.norm(np.maximum(outside, 0), axis=-1) + np.minimum(outside.max(axis=-1), 0)


def _minimum(points, box, radius, times):
    """Minimize segment to box signed distance, pruning via the 1-Lipschitz bound."""
    half = np.asarray(box["size"]) / 2
    delta = points - np.asarray(box["center"])
    distance = _signed(delta, half)
    index = distance.argmin()
    best = distance[index]
    when = times[index]
    # Distance to a convex box is piecewise quadratic outside, max of six
    # affine planes inside. Ternary search covers both cases on each chord.
    length = np.linalg.norm(np.diff(delta, axis=0), axis=1)
    candidates = np.flatnonzero((np.minimum(distance[1:], distance[:-1]) - length / 2 < best) & (length > 0))
    if candidates.size:
        start = delta[candidates]
        direction = delta[candidates + 1] - start
        a, b = np.zeros((len(start), 1)), np.ones((len(start), 1))
        for _ in range(32):  # <= (2/3)^32 of each adjacent source interval.
            lo, hi = (2 * a + b) / 3, (a + 2 * b) / 3
            left = _signed(start + lo * direction, half) <= _signed(start + hi * direction, half)
            a, b = np.where(left[:, None], a, lo), np.where(left[:, None], hi, b)
        u = (a + b) / 2
        values = _signed(start + u * direction, half)
        i = values.argmin()
        if values[i] < best:
            j = candidates[i]
            best = values[i]
            when = times[j] + u[i, 0] * (times[j + 1] - times[j])
    return {"box": box["id"], "clearance_m": float(best - radius), "t": float(when)}


def clearance(rows, boxes, model=None):
    """Sweep the tilted FCU and four rotor envelopes between actual truth samples."""
    if not rows or not boxes:
        return None
    shape = {**DEFAULT_BODY, **(model or {})}
    times = np.array([r["t"] for r in rows])
    poses = np.array([r["pose"] for r in rows])
    center = poses[:, :3]
    sr, sp, sy = np.sin(poses[:, 3:]).T
    cr, cp, cy = np.cos(poses[:, 3:]).T
    forward = np.column_stack((cy * cp, sy * cp, -sp))
    left = np.column_stack((cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr))
    parts = [("fcu", center, shape["body_radius_m"])]
    for x, y in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        hub = center + shape["hub_xy_m"] * (x * forward + y * left)
        parts.append((f"rotor {x},{y}", hub, shape["rotor_radius_m"]))
    values = []
    for box in boxes:
        active = np.ones(len(times), dtype=bool)
        if "active_s" in box:
            begin, end = box["active_s"]
            active = (times >= begin) & (times < end)
        if active.any():
            for part, track, radius in parts:
                row = _minimum(track[active], box, radius, times[active])
                values.append(dict(row, part=part, radius_m=radius))
    if not values:
        return None
    nearest = min(values, key=lambda row: row["clearance_m"])
    center_min = min(row["clearance_m"] + row["radius_m"] for row in values if row["part"] == "fcu")
    return dict(
        **nearest,
        center_m=center_min,
        collision=nearest["clearance_m"] <= 0,
        samples=len(rows),
        envelope=shape,
        contacts=[v for v in values if v["clearance_m"] <= 0],
    )


def planned_clearance(plans, boxes, interval=0.02):
    """Sample native map-frame cubics at <=20 ms, including both endpoints.

    Compare each independent prediction against the objects visible when planned.
    A replanned path is never spliced onto the end of a superseded trajectory.
    """
    nearest = None
    samples = 0
    for plan in plans:
        if not plan["ready"] or not plan["segments"]:
            continue
        elapsed = 0.0
        for segment in plan["segments"]:
            duration = segment["duration"]
            if duration <= 0:
                continue
            times = np.linspace(0.0, duration, 1 + math.ceil(duration / interval))
            coefficients = np.array([segment[k] for k in "xyz"])
            points = np.polynomial.polynomial.polyval(times, coefficients.T).T
            samples += len(points)
            for box in boxes:
                if "active_s" in box:
                    start, stop = box["active_s"]
                    if not start <= plan["t"] < stop:
                        continue
                distances = _signed(points - box["center"], np.asarray(box["size"]) / 2)
                i = distances.argmin()
                if nearest is None or distances[i] < nearest["center_m"]:
                    nearest = {
                        "center_m": float(distances[i]),
                        "box": box["id"],
                        "sequence": plan["sequence"],
                        "issued_s": plan["t"],
                        "horizon_s": elapsed + float(times[i]),
                    }
            elapsed += duration
    if nearest:
        nearest.update(samples=samples, max_interval_s=interval)
    return nearest
