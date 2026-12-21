"""Small, opt-in examples of a sensor perturbation and an offline metric."""

import math

import numpy as np


def periodic_bias(options, seconds):
    """An additive sinusoidal localisation error, independent of vehicle motion."""
    phase = 2 * math.pi / options["period_s"]
    return np.array(options["amplitude"]) * math.sin(seconds * phase)


def cross_track(recording):
    """Score physical path deviation relative to finite directed mission legs."""
    points = recording.manifest["scene"]["waypoints"]
    errors = []
    for row in recording.streams.get("reference", ()):
        i = row.get("waypoint", -1)
        if i is None or not 0 < i < len(points):
            continue
        actual = recording.at("truth", row["t"])
        if actual is None:
            continue
        start, end = [np.array([p["x"], p["y"]]) for p in points[i - 1 : i + 1]]
        direction, offset = end - start, np.array(actual["pose"][:2]) - start
        length2 = direction @ direction
        if length2 > 0:
            u = min(1.0, max(0.0, (offset @ direction) / length2))
            errors.append(float(np.linalg.norm(offset - u * direction)))
    return {"samples": len(errors), "p95_m": float(np.percentile(errors, 95)) if errors else None}
