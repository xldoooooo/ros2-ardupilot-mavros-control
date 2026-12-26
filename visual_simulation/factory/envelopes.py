"""Independent geometric bounds for the moving canopy and the complete 04.

Plant limits are derived from the same local vertex weights as Rig.deformed.
An overlapping conservative hull is inconclusive. It cannot clear a sphere alert.
"""

import hashlib
from functools import lru_cache
from itertools import islice

import numpy as np

from ..scanner import AUDIT_CHUNK, _axes
from . import checked_asset
from .rig import Rig

ROUNDING_M = 1e-5  # Float32 mesh coordinates versus double precision layout boxes.
GROUP = 128  # Broad-phase grouping only. Each source chord is still tested.


@lru_cache(maxsize=4)
def _canopy(path, mtime, origin):
    """Cover all allowed bends, fruit swings and twists, even if simultaneous."""
    rig = Rig(path, origin)
    meshes, result = {}, {}
    for part in rig.parts:
        if not part.count:
            continue
        if part.mesh not in meshes:
            v = rig.meshes[part.mesh][0]
            kind, root, tip, _, _ = zip(*rig.organs[part.begin:part.begin + part.count])
            length = np.linalg.norm(np.subtract(tip, root), axis=1)
            bend = np.minimum(.42 * length, .073)  # See flow.cpp respond().
            fruit = np.asarray(kind) == "fruit"
            # Projection onto the pedicel sphere can increase travel slightly.
            # Its maximum angle is the tangent of the unprojected bend ball.
            arc = np.arcsin(bend[fruit] / length[fruit])
            bend[fruit] = 2 * length[fruit] * np.sin(arc / 2)
            joint = v[:, 8].astype(int)
            twist = .65 * np.abs(v[:, 10:13]) * (~fruit[joint, None])
            margin = v[:, 9:10] * (bend[joint, None] + twist) + ROUNDING_M
            meshes[part.mesh] = (v[:, :3] - margin).min(axis=0), (v[:, :3] + margin).max(axis=0)
        lo, hi = meshes[part.mesh]
        result[part.name] = (part.center + (hi + lo) / 2).tolist(), (hi - lo).tolist()
    return result


def full_travel_boxes(world, boxes):
    """Retain all rigid boxes. Replace every growth patch by its finite-travel hull."""
    path = checked_asset(world, "hall")
    bounds = _canopy(path, path.stat().st_mtime_ns, tuple(world["origin"]))
    result = []
    for box in boxes:
        if box["kind"] == "foliage":
            center, size = bounds[box["id"]]
            box = dict(box, center=center, size=size)
        result.append(box)
    return result


@lru_cache(maxsize=4)
def _vehicle(path, mtime):
    """Include all 04 vertices, both gimbal spheres and the full blade sweep."""
    from ..ue.airframe03 import components

    bounds, pivots = {}, {}
    digest = hashlib.sha256()
    for name, (pivot, (vertices, indices)) in components(Rig(path), "04").items():
        # Match export_airframes byte order. A shell revision must be visible
        # in the secondary audit even when all five sphere radii are unchanged.
        digest.update(vertices.astype("<f4", copy=False).tobytes())
        digest.update(indices.astype("<u4", copy=False).tobytes())
        center = np.float64(pivot) / 1000
        pivots[name] = center.tolist()
        p = vertices[:, :3].astype(float)
        low, high = p.min(axis=0), p.max(axis=0)
        if name.startswith("rotor"):
            high[:2] = np.linalg.norm(p[:, :2], axis=1).max()
            low[:2] = -high[:2]
        elif name.startswith("gimbal"):
            high[:] = np.linalg.norm(p, axis=1).max()
            low[:] = -high[:]
        bounds[name] = np.array([low, high]) + center
    limits = np.stack(list(bounds.values()))
    return (limits[:, 0].min(axis=0) - ROUNDING_M, limits[:, 1].max(axis=0) + ROUNDING_M,
            digest.hexdigest(), pivots)


def _chords(pose, low, high):
    """Enclose all points between adjacent poses under wrapped Euler interpolation."""
    x, y = _axes(pose)
    rotation = np.stack((x, y, np.cross(x, y)), axis=2)
    center = pose[:, :3] + rotation @ ((low + high) / 2)
    half = np.abs(rotation) @ ((high - low) / 2)
    # Each point is within half the interval's rotation of the nearer endpoint.
    turns = np.abs(np.diff(np.unwrap(pose[:, 3:], axis=0), axis=0)).sum(axis=1)
    spin = .5 * np.linalg.norm(np.maximum(abs(low), abs(high))) * turns[:, None]
    lo, hi = center - half, center + half
    return np.minimum(lo[:-1], lo[1:]) - spin, np.maximum(hi[:-1], hi[1:]) + spin


def _closest(lo, hi, bottom, top, best):
    """Discard entire groups only when a common separating axis proves a gap."""
    coarse = np.arange(0, len(lo), GROUP)
    lower = np.minimum.reduceat(lo, coarse, axis=0)
    upper = np.maximum.reduceat(hi, coarse, axis=0)
    threshold = min(best, np.maximum(lo[0] - top, bottom - hi[0]).max(axis=1).min())
    possible = np.ones((len(coarse), len(bottom)), bool)
    for dim in range(3):
        possible &= lower[:, dim, None] - top[:, dim] <= threshold
        possible &= bottom[:, dim] - upper[:, dim, None] <= threshold
    hit = None
    for group in np.flatnonzero(possible.any(axis=1)):
        indices = np.flatnonzero(possible[group])
        i = coarse[group]
        gaps = np.maximum(lo[i:i + GROUP, None] - top[indices], bottom[indices] - hi[i:i + GROUP, None])
        distances = gaps.max(axis=2)
        k, j = np.unravel_index(distances.argmin(), distances.shape)
        if distances[k, j] < best:
            best = float(distances[k, j])
            hit = best, i + k, indices[j]
    return hit


def vehicle_sweep(rows, world, boxes):
    """Lower-bound complete geometry separation including the intervals between samples."""
    if len(rows) < 2:
        return {"separated": False, "error": "缺少相邻真值样本"}
    if any("velocity_m_s" in b or "active_s" in b for b in boxes):
        return {"separated": False, "error": "独立包络检查只支持静态架体和有界植株"}
    path = checked_asset(world, "aircraft")
    low, high, digest, pivots = _vehicle(path, path.stat().st_mtime_ns)
    center = np.array([b["center"] for b in boxes])
    half = np.array([b["size"] for b in boxes]) / 2 + ROUNDING_M
    bottom, top = center - half, center + half
    best, step, result = np.inf, 0., {}
    samples = iter(rows)
    last = next(samples)
    for i in range(0, len(rows) - 1, AUDIT_CHUNK):
        block = [last, *islice(samples, AUDIT_CHUNK)]
        last = block[-1]
        times = np.array([r["t"] for r in block])
        pose = np.array([r["pose"] for r in block], dtype=float)
        lo, hi = _chords(pose, low, high)
        step = max(step, float(np.diff(times).max()))
        if hit := _closest(lo, hi, bottom, top, best):
            best, j, k = hit
            result = {"box": boxes[k]["id"], "interval_s": times[j:j + 2].tolist(), "sample_index": int(i + j)}
    return dict(**result, lower_bound_m=best, separated=best > 0, max_step_s=step,
                local_flu_m=np.stack((low, high)).tolist(), geometry_sha256=digest, pivot_flu_m=pivots)
