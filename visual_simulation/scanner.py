"""Metric first-return scans and independent swept body clearance in ENU."""

import math

import numpy as np

from .coordinates import mount_transform
from .geometry import boxes_at

# Synthetic geometry only. Four circular blade sweeps are bounded by spheres.
DEFAULT_BODY = {"hub_xy_m": 0.16, "rotor_radius_m": 0.14, "body_radius_m": 0.15}
HUBS = ((1, 1), (1, -1), (-1, 1), (-1, -1))  # Keep historical tie order for simultaneous contacts.
AUDIT_CHUNK = 16384  # Bound independent mesh and blade verification over long inspections.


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
    """Intersect boxes and vertical cylinders. Keep only the nearest positive surface."""
    nearest = np.full(len(directions), np.inf)
    # Use one slab at a time. Repeated Nx3 reductions dominated scans through
    # hundreds of growing bays. Parallel rays must stay valid on the slab edge.
    parallel = np.abs(directions.T) < 1e-12
    inverse = np.divide(1.0, directions.T, where=~parallel, out=np.zeros_like(directions.T, dtype=float))
    for box in boxes:
        half = np.asarray(box["size"]) / 2
        delta = np.subtract(box["center"], origin)
        enter, leave = -np.inf, np.inf
        cylinder = box.get("shape") == "cylinder"
        if cylinder:
            # Intersect the infinite round wall first. The same Z slab below then
            # clips it to a capped cylinder, including axial and inside-origin rays.
            a = np.square(directions[:, :2]).sum(axis=1)
            b = directions[:, :2] @ delta[:2]
            c = delta[:2] @ delta[:2] - half[0] ** 2
            disc = b * b - a * c
            valid = (a > 1e-24) & (disc >= 0)
            root = np.sqrt(np.maximum(0, disc))
            axial_inside = (a <= 1e-24) & (c <= 0)
            enter = np.divide(b - root, a, where=valid, out=np.where(axial_inside, -np.inf, np.inf))
            leave = np.divide(b + root, a, where=valid, out=np.where(axial_inside, np.inf, -np.inf))
        for axis in ((2,) if cylinder else range(3)):
            low, high = delta[axis] - half[axis], delta[axis] + half[axis]
            a, b = low * inverse[axis], high * inverse[axis]
            outside = low > 0 or high < 0
            start = np.where(parallel[axis], np.inf if outside else -np.inf, np.minimum(a, b))
            stop = np.where(parallel[axis], -np.inf if outside else np.inf, np.maximum(a, b))
            enter, leave = np.maximum(enter, start), np.minimum(leave, stop)
        hit = np.where(enter > 0, enter, leave)
        np.minimum(nearest, hit, where=(leave >= enter) & (hit > 0), out=nearest)
    return nearest


def scan(pose, estimate, directions, boxes, mount, rng, *, room=None):
    """Cast from truth, then register local returns with the separate estimated pose."""
    local, _ = mount_transform([0, 0, 0, *np.radians(mount["rpy_deg"])], np.eye(4))
    transform = np.eye(4)
    transform[:3, :3] = local
    transform[:3, 3] = mount["offset"]
    rotation, origin = mount_transform(pose, transform)
    if room is not None:
        low, high = room
        if not np.all((origin > low) & (origin < high)):
            return np.empty((0, 3), dtype="<f4")  # No observations outside the finite room.
        # The demonstration scans along fixed world +X, independent of FCU tilt
        # and yaw. Express those rays in the physical lidar before registration.
        world = directions @ local.T
        directions = world @ rotation
    else:
        world = directions @ rotation.T
    distances = first_hits(origin, world, boxes)
    keep = (distances <= mount["range_m"]) & np.isfinite(distances)
    ranges = distances[keep] + rng.normal(0, mount["noise_m"], keep.sum())
    estimated, center = mount_transform(estimate, transform)
    valid = (ranges > 0) & (ranges <= mount["range_m"])
    local_hits = directions[keep][valid] * ranges[valid, None]
    return (center + local_hits @ estimated.T).astype("<f4")


def _signed(delta, half, *, cylinder=False):
    if cylinder:
        outside = np.stack((np.linalg.norm(delta[..., :2], axis=-1) - half[0],
                            np.abs(delta[..., 2]) - half[2]), axis=-1)
    else:
        outside = np.abs(delta) - half
    return np.linalg.norm(np.maximum(outside, 0), axis=-1) + np.minimum(outside.max(axis=-1), 0)


def _minimum(points, box, radius, times):
    """Minimize segment to shape signed distance, pruning via the 1-Lipschitz bound."""
    half = np.asarray(box["size"]) / 2
    delta = points - np.asarray(box["center"])
    cylinder = box.get("shape") == "cylinder"
    distance = _signed(delta, half, cylinder=cylinder)
    index = distance.argmin()
    best = distance[index]
    when = times[index]
    # Signed distance to either convex solid is convex along each chord.
    length = np.linalg.norm(np.diff(delta, axis=0), axis=1)
    candidates = np.flatnonzero((np.minimum(distance[1:], distance[:-1]) - length / 2 < best) & (length > 0))
    if candidates.size:
        start = delta[candidates]
        direction = delta[candidates + 1] - start
        a, b = np.zeros((len(start), 1)), np.ones((len(start), 1))
        for _ in range(32):  # <= (2/3)^32 of each adjacent source interval.
            lo, hi = (2 * a + b) / 3, (a + 2 * b) / 3
            left = (_signed(start + lo * direction, half, cylinder=cylinder)
                    <= _signed(start + hi * direction, half, cylinder=cylinder))
            a, b = np.where(left[:, None], a, lo), np.where(left[:, None], hi, b)
        u = (a + b) / 2
        values = _signed(start + u * direction, half, cylinder=cylinder)
        i = values.argmin()
        if values[i] < best:
            j = candidates[i]
            best = values[i]
            when = times[j] + u[i, 0] * (times[j + 1] - times[j])
    return {"box": box["id"], "clearance_m": float(best - radius), "t": float(when)}


def _tip_witness(box, hubs, times, forward, left, radius):
    """Find points inside a box on the synthetic tip circle at actual FDM poses.

    Positive evidence only. No phase, blade flex or contact dynamics are modelled.
    """
    from .factory.propeller import HEIGHT_M, TIP

    begin, end = box.get("active_s", (0, math.inf))
    centers = np.asarray(box["center"]) + (times[:, None] - begin) * box.get("velocity_m_s", [0, 0, 0])
    half = np.asarray(box["size"]) / 2
    origin = hubs + HEIGHT_M * np.cross(forward, left)
    reach = math.hypot(TIP[0] * radius, TIP[2])
    delta = origin - centers
    active = (times >= begin) & (times < end) if "active_s" in box else np.ones(len(times), bool)
    cylinder = box.get("shape") == "cylinder"
    indices = np.flatnonzero(active & (_signed(delta, half, cylinder=cylinder) <= reach))
    # Any point inside is a witness. Sampling cannot rule out contact between
    # angles or poses. Bound the temporary tensor even on long stationary runs.
    angle = np.deg2rad(np.arange(0, 360, 5))[:, None]
    x, y = reach * np.cos(angle), reach * np.sin(angle)
    count, best = 0, None
    for start in range(0, len(indices), 1024):
        sub = indices[start:start + 1024]
        tip = x * forward[sub, None] + y * left[sub, None] + delta[sub, None]
        signed = _signed(tip, half, cylinder=cylinder)
        count += int(np.count_nonzero(signed.min(axis=1) < 0))
        i, j = np.unravel_index(signed.argmin(), signed.shape)
        if signed[i, j] < 0 and (not best or signed[i, j] < best["signed_m"]):
            k = sub[i]
            best = {"t": float(times[k]), "signed_m": float(signed[i, j]),
                    "tip_enu_m": (tip[i, j] + centers[k]).tolist(),
                    "center_enu_m": centers[k].tolist(), "radius_m": reach}
    return dict(best, samples=count) if best else None


def _axes(poses):
    sr, sp, sy = np.sin(poses[:, 3:]).T
    cr, cp, cy = np.cos(poses[:, 3:]).T
    forward = np.column_stack((cy * cp, sy * cp, -sp))
    left = np.column_stack((cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr))
    return forward, left


def _static_clearance(rows, boxes, shape):
    """Sweep a long, static aisle plan through a hierarchy of exact trajectory hulls."""
    import ctypes

    from .factory.dynamics import _binary

    path = _binary()
    if not path.is_file():
        return None  # The portable NumPy path also works in a standalone editor.
    sweep = ctypes.CDLL(str(path)).sweep_static
    array = np.ctypeslib.ndpointer(np.float64, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED"))
    sweep.argtypes = [array, ctypes.c_size_t, array, ctypes.c_size_t, ctypes.c_double, ctypes.c_double, array]
    sweep.restype = ctypes.c_int
    poses = np.fromiter(((r["t"], *r["pose"]) for r in rows), dtype=(np.float64, 7), count=len(rows))
    fixed = np.array([[*b["center"], *b["size"]] for b in boxes], dtype=np.float64)
    if fixed.shape != (len(boxes), 6) or not np.isfinite(poses).all() or not np.isfinite(fixed).all():
        raise ValueError("扫掠检查需要有限的位姿和三维盒")
    fixed[:, 3:] *= .5
    results = np.empty((5, len(boxes), 2))
    arm = shape["hub_xy_m"]
    for i, (x, y) in enumerate(((0, 0), *HUBS)):
        if sweep(poses, len(poses), fixed, len(fixed), x * arm, y * arm, results[i]):
            raise RuntimeError("静态扫掠失败，未核验航线")
    kinds, values = {}, []
    for j, box in enumerate(boxes):
        kind = box.get("kind", "obstacle")
        for i, (distance, t) in enumerate(results[:, j]):
            radius = shape["rotor_radius_m" if i else "body_radius_m"]
            part = "fcu"
            if i:
                x, y = HUBS[i - 1]
                part = f"rotor {x},{y}"
            row = {"box": box["id"], "clearance_m": float(distance - radius),
                   "t": float(t), "part": part, "radius_m": radius}
            if i and row["clearance_m"] <= 0:
                hits = []
                for start in range(0, len(poses), AUDIT_CHUNK):
                    block = poses[start:start + AUDIT_CHUNK]
                    fwd, left = _axes(block[:, 1:])
                    hub = block[:, 1:4] + arm * (x * fwd + y * left)
                    if hit := _tip_witness(box, hub, block[:, 0], fwd, left, radius):
                        hits.append(hit)
                row["tip_witness"] = (dict(min(hits, key=lambda h: h["signed_m"]),
                                           samples=sum(h["samples"] for h in hits)) if hits else None)
            values.append(row)
            kinds[kind] = min(kinds.get(kind, np.inf), row["clearance_m"])
    return _verdict(rows, values, kinds, shape)


def _can_improve(hulls, box, margin, limit):
    """Prune a static box only if every chord is outside its expanded bounds."""
    left, right = hulls
    lo, hi = box["center"] - margin, box["center"] + margin
    # A tie cannot improve an existing positive minimum. Preserve every
    # potential contact when checking the zero boundary, including tangency.
    less = np.less if limit > 0 else np.less_equal
    near = less(left[0], hi[0]) & less(lo[0], right[0])
    for axis in (1, 2):
        near &= less(left[axis], hi[axis]) & less(lo[axis], right[axis])
    return near.any()


def clearance(rows, boxes, model=None):
    """Sweep the tilted FCU and four rotor envelopes between actual truth samples."""
    if not rows or not boxes:
        return None
    shape = {**DEFAULT_BODY, **(model or {})}
    layout = (any(b.get("generated") == "layout" for b in boxes)
              and all("active_s" not in b and "velocity_m_s" not in b and b.get("shape") != "cylinder"
                      for b in boxes))
    if layout:
        result = _static_clearance(rows, boxes, shape)
        if result is not None:
            return result
    times = np.array([r["t"] for r in rows])
    poses = np.array([r["pose"] for r in rows])
    center = poses[:, :3]
    forward, left = _axes(poses)
    parts = [("fcu", center, shape["body_radius_m"])]
    for x, y in HUBS:
        hub = center + shape["hub_xy_m"] * (x * forward + y * left)
        parts.append((f"rotor {x},{y}", hub, shape["rotor_radius_m"]))
    # Reject only boxes that cannot improve either minimum or touch any part.
    bounds = {name: (track.min(axis=0), track.max(axis=0)) for name, track, _ in parts}
    # Portable editor path when the optional native library has not yet been
    # built. Avoid another pair of full trajectory arrays on long recordings.
    hulls = {}
    if layout and 1 < len(rows) <= AUDIT_CHUNK:
        for name, track, _ in parts:
            hulls[name] = (np.minimum(track[:-1], track[1:]).T.copy(),
                           np.maximum(track[:-1], track[1:]).T.copy())
    kinds = {}
    center_gap = np.inf
    values = []
    for box in boxes:
        begin, end = box.get("active_s", (0, np.inf))
        active = times
        if "active_s" in box:
            if begin > times[-1] or end <= times[0]:
                continue
            # Retain contact even if the entire active interval lies between two poses.
            start = max(begin, times[0])
            stop = min(np.nextafter(end, -np.inf), times[-1])
            active = np.unique(np.r_[start, times[(times > start) & (times < stop)], stop])
        box_half = np.asarray(box["size"]) * 0.5
        kind = box.get("kind", "obstacle")
        for part, track, radius in parts:
            original = track
            if not box.get("velocity_m_s"):
                lo, hi = bounds[part]
                delta = np.maximum(lo - box["center"], box["center"] - hi) - box_half
                # A lower bound on signed distance from any point on any chord.
                lower = delta.max() - radius
                limit = max(0, kinds.get(kind, np.inf), center_gap if part == "fcu" else -np.inf)
                if lower > limit:
                    continue
                if hulls and np.isfinite(limit) and not _can_improve(hulls[part], box, box_half + radius + limit, limit):
                    continue
            if active is not times:
                track = np.column_stack([np.interp(active, times, axis) for axis in track.T])
            if velocity := box.get("velocity_m_s"):
                # Relative motion turns both moving paths into a single linear sweep.
                track = track - (active[:, None] - begin) * np.asarray(velocity)
            row = _minimum(track, box, radius, active)
            if row["clearance_m"] <= 0 and part != "fcu":
                row["tip_witness"] = _tip_witness(box, original, times, forward, left, radius)
            values.append(dict(row, part=part, radius_m=radius))
            kinds[kind] = min(kinds.get(kind, np.inf), row["clearance_m"])
            if part == "fcu":
                center_gap = min(center_gap, row["clearance_m"])
    return _verdict(rows, values, kinds, shape)


def _verdict(rows, values, kinds, shape):
    """Never use the auxiliary blade witness to suppress an envelope collision."""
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
        by_kind_m=kinds,
        contacts=[v for v in values if v["clearance_m"] <= 0],
    )


def planned_clearance(plans, boxes, interval=0.02, *, extrapolate=False):
    """Sample native map-frame cubics at <=20 ms, including both endpoints.

    Compare against activated objects, optionally advancing them in offline replay.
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
            for box in boxes_at(boxes, plan["t"]):
                relative = points - box["center"]
                if extrapolate:
                    ahead = elapsed + times
                    if velocity := box.get("velocity_m_s"):
                        relative -= ahead[:, None] * velocity
                    if "active_s" in box:
                        relative = relative[plan["t"] + ahead < box["active_s"][1]]
                        if not len(relative):
                            continue
                distances = _signed(relative, np.asarray(box["size"]) / 2, cylinder=box.get("shape") == "cylinder")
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


def contact_bounds(rows, world, summary, assets):
    """Independently test sphere alerts against the exported aircraft's local box.

    Separation of enclosing boxes rules out mesh contact in this interpolation.
    Overlap is inconclusive and never changes the primary safety verdict.
    """
    from .factory import airframe_sections, checked_asset
    from .recording import sha256

    try:
        asset = checked_asset(world, "aircraft")
        if sha256(asset) != assets.get(str(asset)):
            return {"error": "机体资产与记录不一致"}
        sections = list(airframe_sections(asset))
    except (KeyError, ValueError, OSError) as exc:
        return {"error": str(exc)}
    from .factory.contact import collision_boxes

    contacts = {row["box"] for row in summary["contacts"]}
    boxes = [box for box in collision_boxes(world) if box["id"] in contacts]
    if len(rows) < 2:
        return {"error": "缺少相邻真值样本"}
    best = {}
    max_step = 0.
    # One shared endpoint keeps every inter-block chord in the independent audit.
    for i in range(0, len(rows) - 1, AUDIT_CHUNK):
        details, step = _bounds_block(rows[i:i + AUDIT_CHUNK + 1], boxes, sections)
        max_step = max(max_step, step)
        for row in details:
            key = row["box"]
            if key not in best or row["lower_bound_m"] < best[key]["lower_bound_m"]:
                best[key] = row
    return {"local_flu_m": np.asarray(sections).tolist(), "checks": list(best.values()),
            "max_step_s": max_step}


def _bounds_block(rows, boxes, sections):
    t = np.asarray([r["t"] for r in rows])
    p = np.asarray([r["pose"] for r in rows])
    forward, left = _axes(p)
    rotation = np.stack((forward, left, np.cross(forward, left)), axis=2)
    # Linear translation and wrapped Euler interpolation between truth poses.
    turns = np.abs(np.diff(np.unwrap(p[:, 3:], axis=0), axis=0)).sum(axis=1)
    envelopes = []
    for lo, hi in sections:
        center = p[:, :3] + rotation @ ((lo + hi) / 2)
        half = np.abs(rotation) @ ((hi - lo) / 2)
        # At most half of the interval rotation from the nearer endpoint.
        radius = np.linalg.norm(np.maximum(abs(lo), abs(hi)))
        envelopes.append((center-half, center+half, radius * turns[:, None] / 2))
    details = []
    for box in boxes:
        start, stop = box.get("active_s", (0, math.inf))
        active = (t[:-1] < stop) & (t[1:] >= start) if "active_s" in box else np.ones(len(t)-1, bool)
        velocity = np.asarray(box.get("velocity_m_s", (0, 0, 0)))
        offset = box["center"] + (t[:, None] - start) * velocity
        # Linear translations stay inside their endpoints' componentwise hull.
        gap = np.full(len(t)-1, np.inf)
        for lower, upper, spin in envelopes:
            low, high = lower - offset, upper - offset
            below = np.minimum(low[:-1], low[1:])
            above = np.maximum(high[:-1], high[1:])
            separation = np.maximum(below, -above) - spin - np.asarray(box["size"]) / 2
            gap = np.minimum(gap, separation.max(axis=1))
        i = np.where(active, gap, np.inf).argmin()
        if active[i]:
            details.append({"box": box["id"], "t": float(t[i]), "lower_bound_m": float(gap[i]),
                            "separated": bool(gap[i] > 0)})
    return details, float(np.diff(t).max())
