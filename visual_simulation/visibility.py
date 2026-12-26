"""Offline, exposure-by-exposure visibility of the survey lines on the rack faces.

Intersect each camera's actual optical frustum with the horizontal reference
at the label height, then subtract the shadows of opaque scene geometry.
This measures metres on the facade, not individual leaves or biomass.
"""

from __future__ import annotations

from collections import Counter

import numpy as np

from .geometry import boxes_at
from .inspection_plan import PLATE_SIZE, SIDE_CAMERAS


def intervals(segments, start, end):
    """Union without crediting repeated footage. Only discard sub-nanometre round-off."""
    covered, gaps = [], []
    cursor = start
    for x0, x1 in sorted(segments, key=lambda pair: pair[0]):
        x0, x1 = max(start, float(x0)), min(end, float(x1))
        if x1 <= x0:
            continue
        if x0 > cursor + 1e-9:
            gaps.append([cursor, x0])
        if not covered or x0 > cursor + 1e-9:
            covered.append([x0, x1])
        else:
            covered[-1][1] = max(cursor, x1)
        cursor = max(cursor, x1)
    if end > cursor + 1e-9:
        gaps.append([cursor, end])
    return dict(segments=covered, gaps=gaps, covered_length_m=sum(b - a for a, b in covered))


def _clip(projection, eyes, cell, width, height):
    """Clip homogeneous pixel coordinates, affine in world X, against all five half-spaces."""
    a = projection[:, :, 0]
    b = np.einsum("nij,nj->ni", projection, [0, cell["plane_y_m"], cell["z"]] - eyes)
    lo = np.full(len(eyes), cell["start_x_m"], dtype=float)
    hi = np.full(len(eyes), cell["end_x_m"], dtype=float)
    for i, edge in ((2, 0), (0, 0), (0, width), (1, 0), (1, height)):
        slope = edge * a[:, 2] - a[:, i] if edge else a[:, i]
        offset = edge * b[:, 2] - b[:, i] if edge else b[:, i]
        bound = np.divide(-offset, slope, out=np.zeros_like(slope), where=slope != 0)
        np.maximum(lo, bound, out=lo, where=slope > 0)
        np.minimum(hi, bound, out=hi, where=slope < 0)
        # Optical depth and the far image edges are open half-spaces.
        reject = offset <= 0 if edge or i == 2 else offset < 0
        hi[(slope == 0) & reject] = -np.inf
    return lo, hi


def _subtract(parts, origin, y, z, bounds):
    """Project one box onto the survey line. Y and Z first constrain ray fraction u."""
    low, high = bounds
    near, far = 0., 1.
    for i, coordinate in ((1, y), (2, z)):
        delta = coordinate - origin[i]
        if delta == 0:
            if not low[i] <= origin[i] <= high[i]:
                return parts
            continue
        u, v = (low[i] - origin[i]) / delta, (high[i] - origin[i]) / delta
        near, far = max(near, min(u, v)), min(far, max(u, v))
        if near >= far:
            return parts
    # At depth u the shadow endpoints are eye_x + (box_x - eye_x)/u.
    near = max(near, np.finfo(float).eps)
    left = origin[0] + (low[0] - origin[0]) / (near if low[0] < origin[0] else far)
    right = origin[0] + (high[0] - origin[0]) / (near if high[0] > origin[0] else far)
    visible = []
    for a, b in parts:
        if a < left:
            visible.append((a, min(left, b)))
        if right < b:
            visible.append((max(right, a), b))
    return visible


def _bounds(box):
    center, half = np.asarray(box["center"]), np.asarray(box["size"]) / 2
    return center - half, center + half


class Sightlines:
    """Bounded-memory union with an optional per-frame ledger for the offline viewer."""

    def __init__(self, scene, cameras):
        plan = scene["inspection_plan"]
        self.cameras = cameras
        self.lanes = {a["aisle_id"]: a for a in plan["aisles"]}
        self.cells = []
        for spec in plan["cells"]:
            # Use one fixed reference per face/tier, irrespective of any relocated print.
            plane = spec["y"] + spec["normal_y"] * PLATE_SIZE[1] / 2
            self.cells.append(dict(spec, plane_y_m=plane, segments=[], frames=0,
                                   by_camera=Counter(), first_t=None, last_t=None))
        # The intended printed labels are part of the surface under inspection.
        boxes = scene["world"]["boxes"]
        self.moving = [b for b in boxes if "active_s" in b or "velocity_m_s" in b]
        self.fixed = np.asarray([_bounds(b) for b in boxes
                                 if "active_s" not in b and "velocity_m_s" not in b]).reshape(-1, 2, 3)

    def _occluders(self, eyes, cell, lo, hi):
        """Cull only boxes disjoint from the hull of all relevant rays in this batch."""
        a = np.minimum(eyes.min(axis=0), [lo.min(), cell["plane_y_m"], cell["z"]])
        b = np.maximum(eyes.max(axis=0), [hi.max(), cell["plane_y_m"], cell["z"]])
        touching = ((self.fixed[:, 0] < b) & (self.fixed[:, 1] > a)).all(axis=1)
        return self.fixed[touching]

    def add(self, rows, emit=None):
        """Accumulate a batch of verified exposures from one camera, retaining real timestamps."""
        if not rows:
            return
        name = rows[0]["camera_id"]
        camera = self.cameras[name]
        if name not in SIDE_CAMERAS or any(row["camera_id"] != name for row in rows):
            raise ValueError("架面曝光批次须来自同一个侧向相机")
        if np.any(camera["D"]):
            raise ValueError(f"{name} 的连续架面区间需要校正图像或无畸变镜头")
        poses = np.array([r["T_world_camera"] for r in rows], float)
        eyes = poses[:, :3, 3]
        projection = camera["K"] @ poses[:, :3, :3].transpose(0, 2, 1)
        ledger = [[] for _ in rows]
        for cell in self.cells:
            lane, y = self.lanes[cell["aisle_id"]], cell["plane_y_m"]
            # A rack is opaque from its back. The actual optical axis determines the
            # facing side on a return leg, regardless of the camera's configured name.
            face = cell["normal_y"]
            choose = ((abs(eyes[:, 1] - lane["center_y_m"]) < lane["width_m"] / 2)
                      & ((eyes[:, 1] - y) * face > 0) & (poses[:, 1, 2] * face < 0))
            index = np.flatnonzero(choose)
            if not len(index):
                continue
            lo, hi = _clip(projection[index], eyes[index], cell, camera["width"], camera["height"])
            good = lo < hi
            if not good.any():
                continue
            index, lo, hi = index[good], lo[good], hi[good]
            blockers = self._occluders(eyes[index], cell, lo, hi)
            for i, x0, x1 in zip(index, lo, hi, strict=True):
                when = rows[i]["t"]
                parts = [(float(x0), float(x1))]
                for box in blockers:
                    parts = _subtract(parts, eyes[i], y, cell["z"], box)
                for box in boxes_at(self.moving, when):
                    parts = _subtract(parts, eyes[i], y, cell["z"], _bounds(box))
                if not parts:
                    continue
                cell["frames"] += 1
                cell["by_camera"][name] += 1
                if cell["first_t"] is None or when < cell["first_t"]:
                    cell["first_t"] = when
                if cell["last_t"] is None or when > cell["last_t"]:
                    cell["last_t"] = when
                cell["segments"].extend(parts)
                ledger[i].extend([cell["cell_id"], float(a), float(b)] for a, b in parts)
            cell.update(intervals(cell["segments"], cell["start_x_m"], cell["end_x_m"]))
        if emit:
            for row, segments in zip(rows, ledger, strict=True):
                keys = ("camera_id", "seq", "t", "frame", "exposure_ns")
                emit(dict(segments=segments, **{k: row[k] for k in keys}))

    def results(self):
        """Retain the denominator and exact missing positions even for wholly unseen cells."""
        results = []
        for cell in self.cells:
            union = intervals(cell["segments"], cell["start_x_m"], cell["end_x_m"])
            results.append(dict(cell, complete=not union["gaps"], **union))
        return results
