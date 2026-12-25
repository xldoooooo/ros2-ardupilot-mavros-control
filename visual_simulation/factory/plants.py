"""Generate a repeatable strawberry canopy with independent petioles and trusses.

Each organ has one fixed attachment, a representative load point and a second
UV channel for bending. Coordinates are local ENU metres after the final fit.
"""

import random
from math import cos, hypot, pi, sin, tau

from mathutils import Vector

X, Y, Z = (Vector(v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))


def _stem(m, start, arch, end, radius, weight=1):
    """Taper two continuous crossed strips along the petiole, fixing its bottom edge."""
    axis = (end - start).normalized()
    u = axis.orthogonal().normalized()
    control = 2 * arch - (start + end) / 2
    steps = 5 if weight in (0, 1) else 3
    p = start
    for i in range(steps):
        a, b = i / steps, (i + 1) / steps
        q = start * (1 - b) ** 2 + control * (2 * b * (1 - b)) + end * b**2
        for offset in (u * radius, axis.cross(u) * radius):
            r, s = offset * (1 - 0.4 * a), offset * (1 - 0.4 * b)
            m.quad((p - r, q - s, q + s, p + r), "stalk")
            m.bind((a * weight, b * weight, b * weight, a * weight))
        p = q


def _blade(m, origin, angle, length, slope, tile, rng, steps):
    """Cup and twist both halves around the midrib, with alternating margin teeth."""
    u = X * cos(angle) + Y * sin(angle)
    v = Z.cross(u)
    bend, curl, twist = rng.uniform(0.44, 0.96), rng.uniform(-0.22, 0.22), rng.uniform(-0.42, 0.42)
    width = rng.uniform(0.44, 0.57)
    notch = rng.randrange(2, steps - 1) if rng.random() < 0.064 else -1
    previous, area = None, 0.0
    for i in range(steps + 1):
        f = i / steps
        mid = origin + length * (u * f + Z * (slope * f + bend * f * (1 - f)) + v * (curl * f * f))
        radius = length * width * max(0.02, sin(pi * f) ** 0.62)
        tooth = (0.82 if i % 2 == 0 else 1) if steps > 6 else 1
        edge = Z * (0.13 + 0.14 * sin(f * tau) + 0.08 * (1 - tooth)) + u * (0.6 * (1 - tooth))
        cross = v + Z * (twist * f)
        left = mid + (edge - cross) * radius * (0.59 if i == notch else tooth)
        right = mid + (edge + cross) * radius * tooth
        weight = 0.36 + 0.64 * f
        if previous:
            l, c, r, w, t = previous
            a, b = 1 - t, 1 - f
            m.quad((l, left, mid, c), tile, ((0, a), (0, b), (0.5, b), (0.5, a)))
            m.quad((c, mid, right, r), tile, ((0.5, a), (0.5, b), (1, b), (1, a)))
            m.bind((w, weight, weight, w) * 2)
            area += (mid - c).length * ((r - l).length + (right - left).length) / 2
        previous = left, mid, right, weight, f
    return mid, (Z - u * slope - v * twist * 0.5).normalized(), area


def _compound(m, source, heading, front, rng, *, lower=False):
    """One sprung petiole carries three blades with a shared branch displacement."""
    height = rng.uniform(0.062, 0.118) if front else rng.uniform(0.087, 0.195)
    if lower:
        height = rng.uniform(0.036, 0.071)
    extension = rng.uniform(0.056, 0.093) if lower else rng.uniform(0.046, 0.092)
    reach = (X * cos(heading) + Y * sin(heading)) * extension
    joint = source + Z * height + reach
    _stem(m, source, source + Z * (0.56 * height) + reach * 0.36, joint, 0.0023, 0.36)
    length = rng.uniform(0.078, 0.106) if lower else rng.uniform(0.103, 0.14)
    old = rng.random() < (0.047 if front else 0.009)
    tile = "oldleaf" if old else rng.choice(("foliar0", "foliar1", "foliar2", "foliar3"))
    slope = rng.uniform(-0.52, 0.53) if not old else -0.45
    if lower:
        slope = rng.uniform(-0.59, -0.18)
        tile = rng.choice(("foliar0", "foliar1", "foliar3"))
    area = 0
    for branch in (-1, 1, 0):
        direction = heading + branch * rng.uniform(0.90, 1.21)
        tilt = slope + rng.uniform(-0.24, 0.24)
        steps = (10 if branch else 16) if front else 5
        tip, normal, surface = _blade(
            m, joint, direction, length * (0.82 if branch else 1), tilt, tile, rng, steps
        )
        area += surface
    m.organs.append(("small" if length < 0.105 else "leaf", source, tip, normal, area))


def _berry(m, crown, radius, color, rng):
    """Asymmetric shoulders, a rounded tip and a five-lobed, reflexed calyx."""
    lean = X * rng.uniform(-0.23, 0.23) + Y * rng.uniform(-0.12, 0.12)
    count = 14 if color in ("ripe", "blush") else 10
    profile = (
        (0, 0.13),
        (0.055, 0.64),
        (0.16, 0.92),
        (0.30, 1),
        (0.46, 0.92),
        (0.68, 0.72),
        (0.86, 0.48),
        (0.97, 0.26),
        (1, 0.02),
    )
    previous, start = None, 0.0
    height = radius * rng.uniform(2.03, 2.73)
    axis = (lean - Z) * height
    offset = rng.random() * tau
    for f, width in profile:
        mid = crown + axis * f
        ring = []
        for i in range(count):
            a = offset + tau * i / count
            ripple = 1 + 0.035 * sin(3 * a + f) + 0.019 * sin(7 * a - f * 14)
            ring.append(mid + (X * cos(a) + Y * sin(a)) * (radius * width * ripple))
        if previous:
            for j, point in enumerate(ring):
                a, b = j / count, (j + 1) / count
                k = (j + 1) % count
                m.quad(
                    (previous[j], point, ring[k], previous[k]),
                    color,
                    ((a, start), (a, f), (b, f), (b, start)),
                )
        previous, start = ring, f
    for i in range(5):
        angle = tau * i / 5 + offset
        u = X * cos(angle) + Y * sin(angle)
        v = Z.cross(u)
        p = crown + Z * 0.001
        m.quad(
            (
                p,
                p + (u * 0.55 - v * 0.3) * radius,
                p + (u * 1.11 + Z * rng.uniform(-0.35, 0.34)) * radius,
                p + (u * 0.55 + v * 0.3) * radius,
            ),
            "foliar2",
        )
    m.bind(1)
    return crown + axis * 0.36


def _truss(m, base, side, rng, anchor):
    """Keep a shared runner stationary, with a pendulous stem and mass for each fruit."""
    outward = -side * Y
    split = X * rng.uniform(-0.055, 0.055)
    branch = base + split + outward * rng.uniform(0.111, 0.145) + Z * rng.uniform(0.042, 0.081)
    _stem(m, base, (base + branch) / 2 + Z * 0.027, branch, 0.0021, 0)
    n = rng.choices((1, 2, 3, 4), (0.28, 0.37, 0.28, 0.07))[0]
    for i in range(n):
        dx = (i - (n - 1) / 2) * rng.uniform(0.038, 0.048)
        color = rng.choices(("ripe", "blush", "whitefruit", "greenfruit"), (0.44, 0.18, 0.14, 0.24))[0]
        if anchor and i == 0:
            color = "ripe"
        radius = rng.uniform(0.014, 0.021) if color == "ripe" else rng.uniform(0.009, 0.017)
        z = rng.uniform(-0.055, 0.016) if color == "ripe" else rng.uniform(-0.016, 0.039)
        if anchor and i == 0:
            z = -0.05
        crown = base + split + X * dx + outward * rng.uniform(0.167, 0.188) + Z * z
        _stem(m, branch, (branch + crown) / 2 + outward * 0.016 + Z * 0.011, crown, 0.0015)
        tip = _berry(m, crown, radius, color, rng)
        m.organs.append(("fruit", branch, tip, outward, pi * radius * radius))


def _blossom(m, base, side, rng):
    """A five-petal corolla with an anther ring, or a closed young bud."""
    normal = (X * rng.uniform(-0.7, 0.7) - side * Y + rng.uniform(0.15, 0.85) * Z).normalized()
    center = base + Vector((rng.uniform(-0.1, 0.1), -0.148 * side, rng.uniform(0.054, 0.15)))
    _stem(m, base, (base + center) / 2 + Z * 0.022, center, 0.0014)
    x = Z.cross(normal).normalized()
    up = normal.cross(x)
    bud = rng.random() < 0.18
    radius = 0.005 if bud else rng.uniform(0.011, 0.016)
    for i in range(5):
        angle = i * tau / 5
        u = x * cos(angle) + up * sin(angle)
        v = normal.cross(u)
        petal = center + u * radius * 0.64
        rim = center + u * radius + normal * (0.009 if bud else 0.003)
        m.quad((center, petal - v * radius * 0.49, rim - v * radius * 0.25, rim), "petal")
        m.quad((center, rim, rim + v * radius * 0.25, petal + v * radius * 0.49), "petal")
        if not bud:
            p = center + u * 0.004
            m.quad((p, p + v * 0.0013, p + v * 0.0011 + normal * 0.005, p + normal * 0.004), "bud")
    m.tube(center, center + normal * 0.004, 0.0041, "foliar2" if bud else "bud", 8)
    m.bind(1)
    m.organs.append(("flower", base, center, normal, pi * radius * radius))


def _stolon(m, base, side, length):
    """A rooted daughter rosette linked to the mother crown across the substrate."""
    child = base + X * length + Y * side * 0.048
    _stem(m, base, (base + child) / 2 + Z * 0.016, child, 0.0018, 0)
    # Short, substrate-bound shoots share the next crown's zero-weight anchor.
    for i in range(3):
        angle = tau * i / 3
        u = X * cos(angle) + Y * sin(angle)
        v = Z.cross(u)
        joint = child + u * 0.019 + Z * 0.023
        _stem(m, child, (child + joint) / 2 - u * 0.003, joint, 0.0012, 0)
        for branch in (-1, 0, 1):
            axis = u * cos(branch) + v * sin(branch)
            mid = joint + axis * 0.016 + Z * 0.009
            tip = joint + axis * 0.034 + Z * 0.007
            wing = Z.cross(axis) * 0.013
            m.quad((joint, mid - wing, tip, mid + wing), "foliar2", ((0.5, 1), (0, 0.5), (0.5, 0), (1, 0.5)))
        m.bind(0)


def foliage(m, box, options):
    """Distribute foliage and fruit between a variable outer row and a higher, deeper row."""
    side = 1 if box["center"][1] > 0 else -1
    rng = random.Random(f"{options['seed']}:{side}:{box['variant']}")
    length = box["size"][0]
    plants = min(8, max(3, round(length / 0.24)))
    anchor = rng.randrange(plants)  # Ensure one hanging truss sets the lower extent.
    for i in range(plants):
        x = length * ((i + 0.5) / plants - 0.5) + rng.uniform(-0.022, 0.022)
        base = X * x + Y * side * 0.153
        if i < plants - 1 and (i + box["variant"]) % 3 == 0:
            _stolon(m, base, side, 0.47 * length / plants)
        for shoot in range(rng.randint(5, 7)):
            angle = -side * pi * 0.5 + (shoot % 3 - 1) * 1.12 + rng.uniform(-0.43, 0.43)
            front = shoot < 3
            source = base if front else base + Y * side * 0.16 + X * 0.018
            _compound(m, source, angle, front, rng)
        for offset in (-1, 0, 1):
            angle = -side * pi * 0.5 + offset * 1.07 + rng.uniform(-0.25, 0.25)
            outer = base + X * offset * 0.046 - Y * side * 0.033
            _compound(m, outer, angle, True, rng, lower=True)
        if i == anchor or rng.random() < 0.88:
            _truss(m, base, side, rng, i == anchor)
        if rng.random() < 0.8:
            _blossom(m, base, side, rng)
    _fit(m, box)


def _fit(m, box):
    """Fit the bed envelope while anchoring every crown inside the substrate."""
    lo = Vector([min(p[i] for p in m.xyz) for i in range(3)])
    hi = Vector([max(p[i] for p in m.xyz) for i in range(3)])
    center = (lo + hi) / 2
    half = Vector(box["size"]) * 0.5
    sx, sy = (half[i] * 2 / (hi[i] - lo[i]) for i in (0, 1))
    root = -0.103  # Bed centre is 93 mm above the lip. Roots sit 10 mm below it.
    up, down = (half.z - root) / hi.z, (-half.z - root) / lo.z

    side = 1 if box["center"][1] > 0 else -1
    overhang = box["size"][1] - 0.38

    def fit(p, blade=False):
        q = Vector(((p.x - center.x) * sx, (p.y - center.y) * sy, root + p.z * (up if p.z >= 0 else down)))
        if blade:
            # A smooth rest contact over the upper pipe lets only the outer
            # margin hang down. Apply the same mapping to the physics tip.
            depth = side * q.y + half.y - overhang
            surface = -0.090 - 0.85 * max(0, 0.065 - depth)
            if q.z < surface + 0.016:
                q.z = (surface + q.z + hypot(surface - q.z, 0.004)) / 2
        return q

    def xyz(p):
        return [round(v, 7) for v in p]

    leaves = [o[0] in ("leaf", "small") for o in m.organs]
    m.xyz = [fit(p, leaves[k] and w >= 0.36) for p, (k, w) in zip(m.xyz, m.weights)]
    fitted = []
    for kind, a, b, normal, area in m.organs:
        # Correct the projected surface and normal for this prototype's axis scales.
        sz = up if b.z >= 0 else down
        n = Vector((normal.x / sx, normal.y / sy, normal.z / sz))
        fitted.append(
            (
                kind,
                xyz(fit(a)),
                xyz(fit(b, kind in ("leaf", "small"))),
                xyz(n.normalized()),
                round(area * sx * sy * sz * n.length, 8),
            )
        )
    m.organs = fitted
