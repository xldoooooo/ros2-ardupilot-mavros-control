"""Build a berry around the existing pedicel and reuse its physics binding.

The close mesh follows the exact achene field of the material. Coarser meshes
retain the same asymmetric shoulder, tip and reflexed calyx.
"""

from functools import cache
from math import tau

import numpy as np

from ..factory.textures import crop_palette
from .surface import CALYX, PAD, achene_positions

_SLOTS = {name: (i % 8, i // 8) for i, name in enumerate(crop_palette())}
_BERRY, _LEAF = 4, 3  # Shared with factory.rig.SURFACES and UE material slots.
_METRIC = np.array([2.1, 1])  # Typical circumference / length in the atlas.
_DEPTH = 0.037  # Fraction of the fruit radius at the bottom of a socket.
_PINCH = 0.13  # Bring the lower wall closer to the tapering end of the seed.
_WALL, _FALLOFF = 0.78, 1.77  # End and strength of the change in socket profile.
_RIM_TOL = 1e-6  # Shared boundary of two independently triangulated surfaces.
# Tapered ellipse in surface._pockets, including the offset toward the tip.
_X, _TAPER, _Y, _OFFSET = 2.36, 0.47, 1.84, 0.11


def _unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


def _uv(tile, uv):
    return (_SLOTS[tile] + (PAD + (1 - 2 * PAD) * uv)) / 8


def _grid(rows, cols):
    """Triangles with the row derivative crossed into the column derivative."""
    a = np.arange(rows * cols).reshape(rows, cols)[:-1, :-1].ravel()
    return np.stack((a, a + cols, a + 1, a + 1, a + cols, a + cols + 1), axis=1).ravel()


def _radius_sq(u, v):
    return (u * (_X + _TAPER * v)) ** 2 + ((v - _OFFSET) * _Y) ** 2


def _triangulate(uv, labels, u, v, q):
    """Keep the skin and kernels connected along their elliptical rims."""
    from scipy.spatial import Delaunay

    # Approximate the conformal latitude on the taper, and exclude the kernel
    # interiors from the exterior tessellation.
    x, y = uv.T
    latitude = 0.36 * y + 0.06 * np.log(y / (1 - y))
    skin = np.flatnonzero(q >= 1 - _RIM_TOL)
    faces = skin[Delaunay(np.column_stack((x[skin], latitude[skin]))).simplices[:, ::-1]]
    inside = q <= 1 + _RIM_TOL
    caps = inside[faces].all(axis=1) & (np.ptp(labels[faces], axis=1) == 0)
    domes = []
    # Each dome is tessellated in its local frame. Splitting U=0 and U=1
    # avoids long UV streaks in the few kernels crossing the seam.
    for seed in np.unique(labels[inside]):
        kernel = np.flatnonzero((labels == seed) & inside)
        cap = Delaunay(np.column_stack((_X * u[kernel], _Y * v[kernel])))
        domes.append(kernel[cap.simplices[:, ::-1]])
    return faces[~caps].ravel(), np.vstack(domes).ravel()


def _dimples(seeds, uv):
    """Differentiate the socket field and its tapering convex kernels in UV."""
    from scipy.spatial import cKDTree

    # Use periodic distances on both copies of the seam. Only the nearest
    # sockets contribute to the gradient (the rest have exponentially small tails).
    wrapped = np.tile(seeds, (3, 1))
    wrapped[:, 0] += np.repeat([-1, 0, 1], len(seeds))
    x, y = uv.T
    x = x % 1
    nearby = cKDTree(wrapped[:, :2] * _METRIC).query(np.column_stack((x, y)) * _METRIC, k=6)[1]
    cx, cy, width, length, tilt, tint = np.moveaxis(wrapped[nearby], 2, 0)
    v = (y[:, None] - cy) / length
    u = (x[:, None] - cx) / width + tilt * v

    # Blend neighbouring depressions in quadrature. Increase the falloff
    # exponent below each achene to make a steeper, reflective lower wall.
    bend = np.tanh(v)
    t = v * (1 + _PINCH * bend)
    dt = 1 + _PINCH * (bend + v * (1 - bend**2))
    r = u**2 + t**2
    lower = np.clip(v / _WALL, 0, 1)
    exponent = 1.48 + _FALLOFF * lower**2 * (3 - 2 * lower)
    dp = (_FALLOFF * 6 / _WALL) * lower * (1 - lower)
    curve = 0.5 * dp * r * np.log(np.maximum(r, 1e-12)) / exponent
    power = (0.83 + 0.25 * tint) ** 2 * np.exp(-2.02 * r**exponent)
    pit = np.sqrt(power.sum(axis=1))
    scale = _DEPTH * 2.02 * exponent * power * r ** (exponent - 1) / np.maximum(pit[:, None], 1e-12)
    relief = np.column_stack(
        (
            -_DEPTH * pit,
            (scale * u / width).sum(axis=1),
            (scale * (t * dt + curve + u * tilt) / length).sum(axis=1),
        )
    )

    # Exact seed ellipse of the albedo. Tilt the dome toward its broad end.
    q = _radius_sq(u, v)
    rows = np.arange(len(uv))
    index = rows, q.argmin(axis=1)
    u, v, width, length, tilt, tint, q = [a[index] for a in (u, v, width, length, tilt, tint, q)]
    kernel = q <= 1 + _RIM_TOL
    labels = nearby[index] + len(seeds) * (uv[:, 0] == 1)
    skin, domes = _triangulate(uv, labels, u, v, q)
    t = np.sqrt(1 - 0.84 * np.minimum(q, 1))
    scale = (0.024 + 0.012 * tint) / 0.6
    lean = 0.22 + 0.19 * tint
    slope = -0.42 * scale * (1 - lean * v) / t
    dqdu = 2 * u * (_X + _TAPER * v) ** 2
    dqdv = 2 * (_TAPER * u**2 * (_X + _TAPER * v) + (v - _OFFSET) * _Y**2)
    du = slope * dqdu
    dv = slope * dqdv - lean * scale * (t - 0.4)
    relief[:, 0] += scale * (t - 0.4) * (1 - lean * v)

    # Split only the shared edge. Paired positions stay welded under motion,
    # while the achene has its own convex reflection inside the concave socket.
    rim = np.flatnonzero(np.abs(q - 1) <= _RIM_TOL)
    split = rows.copy()
    split[rim] = len(uv) + np.arange(len(rim))
    faces = np.concatenate((skin, split[domes]))
    achene = np.column_stack((du / width, (dv + tilt * du) / length))
    relief = np.vstack((relief, relief[rim]))
    relief[split[kernel], 1:] += achene[kernel]

    # Narrow the tip and widen the shoulder of each kernel. Move the flesh
    # with it, fading to zero outside the pit and near the longitudinal seam.
    centre = cx[index] % 1
    taper = (0.13 + 0.26 * tint) * np.clip(np.minimum(centre, 1 - centre) / width - 1.25, 0, 1)
    w = np.clip((3 - q) / 2, 0, 1)
    fade = w**2 * (3 - 2 * w)
    df = -3 * w * (1 - w)
    pinch = -taper * (v - 0.055)
    offset = width * u * pinch * fade
    # Transform both sets of surface slopes by the inverse Jacobian of
    # (x + offset, y). Keep the original UV for the matching skin texture.
    dx = pinch * (fade + u * df * dqdu)
    dy = width / length * (tilt * dx + u * (pinch * df * dqdv - taper * fade))
    source = np.concatenate((rows, rim))
    relief[:, 1] /= 1 + dx[source]
    relief[:, 2] -= dy[source] * relief[:, 1]
    relief = np.column_stack((relief, offset[source]))
    return np.vstack((uv, uv[rim])), faces, relief


def _seam(seeds, rims):
    """Sample both crossings of a kernel so its hard rim continues through U=0."""
    from numpy.polynomial import Polynomial

    v = Polynomial([0, 1])
    seam = np.linspace(rims[0, 1], rims[-1, 1], 267)[1:-1]
    for cx, cy, width, length, tilt, _ in seeds:
        x = (0.5 - cx) % 1 - 0.5
        if abs(x) > width:
            continue
        u = x / width + tilt * v
        q = _radius_sq(u, v)
        roots = (q - 1).roots()
        hits = cy + length * roots[np.isreal(roots)].real
        if len(hits):
            start, end = hits
            seam = seam[(seam < start - 0.002) | (seam > end + 0.002)]
            seam = np.concatenate((seam, np.linspace(start, end, 9)))
    return np.sort(seam)


def _socket_uv(seeds, rims):
    """Place vertices on the kernel, floor and rim of each individual pocket."""
    from scipy.spatial import cKDTree

    cx, cy, width, length, tilt, _ = seeds.T[:, :, None]
    samples = []
    # Sample roughly equal arcs of the dome, including the silhouette at
    # grazing angles. Reserve the shared rim first when pruning close points.
    for n, radius in ((18, 1), (13, 0.838), (10, 0.599), (6, 0.318), (1, 0)):
        angle = (np.arange(n) + cy * 13.7) * (tau / n)
        v = _OFFSET + radius * np.sin(angle) / _Y
        u = radius * np.cos(angle) / (_X + _TAPER * v)
        samples.append(np.stack(((cx + width * (u - tilt * v)) % 1, cy + length * v), axis=-1))

    # Concentrate the third contour and angular samples around the steeper lip.
    for n, radius in ((11, 0.73), (14, 0.935), (13, 1.20)):
        angle = (np.arange(n) + cy * 13.7) * (tau / n)
        angle += 0.24 * np.cos(angle)
        v = radius * np.sin(angle)
        v /= 1 + _PINCH * np.tanh(v)
        u = radius * np.cos(angle)
        samples.append(np.stack(((cx + width * (u - tilt * v)) % 1, cy + length * v), axis=-1))

    uv = np.vstack([ring.reshape(-1, 2) for ring in samples])
    keep = (uv[:, 0] > 0.00035) & (uv[:, 0] < 0.99965) & (uv[:, 1] > 0.009) & (uv[:, 1] < 0.991)
    nearby = cKDTree(uv * _METRIC).query_pairs(0.0015, output_type="ndarray")
    keep[nearby[:, 1]] = False
    uv = uv[keep]
    # Close remaining broad facets on the shoulder and tip.
    u, v = np.meshgrid((np.arange(105) + 0.5) / 105, np.linspace(0.011, 0.989, 51))
    grid = np.column_stack((u.ravel(), v.ravel()))
    gap = cKDTree(uv * _METRIC).query(grid * _METRIC)[0]
    uv = np.vstack((uv, grid[gap > 0.012]))
    seam = _seam(seeds, rims)
    edge = np.vstack(
        (rims, np.column_stack((np.zeros_like(seam), seam)), np.column_stack((np.ones_like(seam), seam)))
    )
    return np.vstack((edge, uv))


@cache
def _pattern(tile, lod, aisle=False):
    """Share one immutable topology and relief field per ripeness and level."""
    if aisle:
        count, rows = ((20, 12), (10, 6), (7, 3), (5, 2))[lod]
    else:
        count, rows = ((32, 2), (26, 16), (12, 8))[lod]
    u = np.linspace(0, 1, count + 1)
    v = 0.5 - 0.5 * np.cos(np.pi * np.arange(1, rows + 1) / (rows + 1))
    if lod == 0 and not aisle:
        v = [0.003, 0.997]
    uv = np.stack(np.meshgrid(u, v), axis=-1).reshape(-1, 2)
    if lod == 0 and not aisle:
        seeds = achene_positions(tile)
        uv, faces, relief = _dimples(seeds, _socket_uv(seeds, uv))
    else:
        faces = _grid(rows, count + 1)
    # Per-sector poles avoid long UV streaks across the closing triangles.
    rim = np.arange(count)
    last = rim + (rows - 1) * (count + 1)
    pole = rim + len(uv)
    end_u = (rim + 0.5) / count
    faces = np.concatenate(
        (
            faces,
            np.column_stack((pole, rim, rim + 1)).ravel(),
            np.column_stack((pole + count, last + 1, last)).ravel(),
        )
    )
    uv = np.vstack((uv, np.column_stack((end_u, np.zeros(count))), np.column_stack((end_u, np.ones(count)))))
    if lod == 0 and not aisle:
        relief = np.vstack((relief, np.zeros((count * 2, 4))))
        return uv, faces, relief
    return uv, faces, None


def _skin(tile, lod, length, rng, pigment, girth, aisle=False):
    """An off-round shoulder leads into a taper and a softly rounded tip."""
    # Keep the fitted axis and shoulder profile, but match the sockets to the visible skin.
    uv, faces, relief = _pattern(pigment, lod, aisle)
    u, v = uv.T
    if relief is not None:
        u = u + relief[:, 3]
    angle = (u % 1) * tau + rng.uniform(0, tau)
    phase, skew, end = rng.uniform(0, tau, 3)
    spread, taper = rng.uniform(1.53, 2.17), rng.uniform(0.08, 0.40)
    broad = rng.uniform(0.023, 0.066)

    # UC Davis, California harvests, doi:10.25338/B8V308 (CC0).
    # 1,609 caliper pairs give H/W P10/50/90 of 0.91/1.06/1.22. Scanned
    # profiles support lowering the widest section by 5–9% of fitted height.
    if aisle:
        # Mixed trusses along the gutter have a broad pale shoulder and
        # a tapered end. Keep the fitted pedicel-to-tip length at every age.
        shoulder = 0.22 + 0.082 * np.cos(skew)
    elif tile == "ripe":
        slender = (spread - 1.53) / (2.17 - 1.53)
        length = min(length, 2 + 0.70 * slender**2.6)
        taper += 0.68 * (1 - slender)
        shoulder = 0.39 - 0.10 * slender + 0.03 * np.cos(skew)

    # A ripe tip can lean across the row while the pedicel remains fixed.
    mature = tile in ("ripe", "blush")
    sweep = -0.36 * np.sin(phase + end) if mature else 0
    waist = -0.29 * np.sin(skew + end) if mature else 0

    def surface(a, f):
        f = np.clip(f, 0, 1)
        # Vary the longitudinal spacing on each berry without sliding the
        # kernels relative to their material samples or changing either pole.
        f = f + f * (1 - f) * (0.081 * np.sin(3 * a + phase + 7 * f) + 0.078 * np.sin(2 * a - 5 * f + end))
        a = a + 0.047 * np.sin(2 * a + 7 * f + skew) + 0.031 * np.sin(3 * a - 14 * f + end)
        if aisle or (tile == "ripe" and lod < 2):
            # Spread out the tip rings. On the coarsest mesh keep the ring at maximum girth.
            f = f / (1 + shoulder * (1 - f))
        if aisle:
            r = np.sqrt(f * (1 - f)) * (1.13 + 1.88 * (1 - f) ** (0.88 * spread) + 0.49 * taper * f**4)
        else:
            r = np.sqrt(f * (1 - f)) * (1.28 + 1.78 * (1 - f) ** spread + taper * f**4)
        r *= 1 + broad * np.cos(2 * a + phase) + 0.029 * np.sin(3 * a + 0.86 * f + skew)
        r *= 1 + 0.013 * np.sin(5 * a - f * 4 + end) + 0.007 * np.sin(8 * a + f * 6)
        r *= 1 + waist * (f - 0.23) * f
        r *= girth
        z = -length * f * (1 - 0.39 * np.exp(-f * 21))
        if aisle or tile == "ripe":
            z -= length * shoulder * f * (1 - f)
        z += 0.055 * np.cos(3 * a + phase) * f * np.exp(1 - f / 0.19) / 0.19 * (1 - f)
        z += 0.063 * np.cos(a + phase) * np.sin(np.pi * f) * (1 - 0.65 * f)
        return np.column_stack((r * np.cos(a) + sweep * f**1.9, r * np.sin(a), z))

    p = surface(angle, v)
    eps = 0.0001
    du = (surface(angle + tau * eps, v) - surface(angle - tau * eps, v)) / (2 * eps)
    dv = (surface(angle, v + eps) - surface(angle, v - eps)) / (2 * eps)
    normal = _unit(np.cross(dv, du))
    if relief is not None:
        p += relief[:, 0:1] * normal
        normal = _unit(np.cross(dv + relief[:, 2:3] * normal, du + relief[:, 1:2] * normal))
    normal[v == 0] = (0, 0, 1)
    normal[v == 1] = (0, 0, -1)
    if aisle and tile == "blush":
        # Progress from creamy white shoulders to a pink or coral tip.
        # The shared UV pattern is cached. Keep the remap local to this berry.
        uv = uv.copy()
        uv[:, 1] -= (0.52 + 0.24 * np.sin(phase)) * v * (1 - v)
    return p, normal, _uv(pigment, uv), faces


def _calyx(lod, rng, *, outer_only=False):
    """Alternate broad sepals and smaller bracts, curling each about its midrib."""
    rows, cols = ((16, 7), (6, 3), (3, 2))[lod]
    count = int(rng.integers(5, 7)) * 2
    s, t = np.meshgrid(np.linspace(0, 1, rows), np.linspace(-1, 1, cols), indexing="ij")
    s, t = s[None, ...], t[None, ...]
    short = (np.arange(count) % 2)[:, None, None]

    def vary(lo, hi):
        return rng.uniform(lo, hi, (count, 1, 1))

    heading = (np.arange(count) * tau / count + rng.uniform(0, tau))[:, None, None] + vary(-0.12, 0.12)
    length = vary(0.89, 1.14) * (1 - 0.21 * short)
    width = vary(0.216, 0.322) * (1 - 0.39 * short)
    lift = vary(0.073, 0.285) + 0.32 * short
    turn = vary(-0.29, 1.92) + 0.10 * short
    # A constant-curvature arc allows a tip to turn fully upwards. The first
    # section is tucked into the flesh, so bending never opens a crown gap.
    arc = s * length * np.sinc(turn * s / tau)
    x = arc * np.cos(lift + turn * s / 2)
    z = arc * np.sin(lift + turn * s / 2) - 0.013
    edge = width * (0.024 + np.sin(np.pi * s) ** 0.77 * (1.11 - 0.27 * s))
    ripple = 0.060 * np.sin(20 * s + heading + t) + 0.037 * np.cos(33 * s + 2 * heading - t)
    y = t * edge * (1 + ripple) + vary(-0.18, 0.18) * s**2
    # Roll the blade across the local arc, including where a tip curls back
    # against the stem. A vertical offset can fold the upper margins over.
    fold = edge * (0.34 * t**2 + vary(-0.46, 0.46) * t * s + 0.065 * np.cos(15 * s) * t**2)
    if lod == 0:
        fold += 0.081 * edge * (1 - t**2) ** 9
    c, d = np.cos(lift + turn * s), np.sin(lift + turn * s)
    sweep = 0.081 * t**2 * edge
    x = x + sweep * c - fold * d
    z = z + sweep * d + fold * c
    a, b = np.cos(heading), np.sin(heading)
    points = np.stack((x * a - y * b, x * b + y * a, z), axis=-1)
    normals = _unit(np.cross(np.gradient(points, axis=1), np.gradient(points, axis=2)))
    # Vary lateral vein spacing and handedness while keeping the midrib
    # and both margins attached to their matching positions on the blade.
    across = np.where(np.sin(heading) > 0, t, -t)
    lengthwise = 1 - s + 0.19 * np.cos(3 * heading) * s * (1 - s)
    uv = np.stack((0.5 + 0.5 * across, lengthwise), axis=-1)
    coords = np.where(short[..., None], _uv(CALYX[1], uv), _uv(CALYX[0], uv))
    if outer_only:
        # Keep the long outer sepals as a five- or six-point star for the
        # middle aisle view, sharing the near mesh's angles and curvature.
        points, normals, coords = points[::2], normals[::2], coords[::2]
        count //= 2
    faces = (_grid(rows, cols)[None, :] + (np.arange(count) * rows * cols)[:, None]).ravel()
    blades = (points.reshape(-1, 3), normals.reshape(-1, 3), coords.reshape(-1, 2), faces)
    if lod == 0:
        yield _collar()
        yield _fringe(points, rng)
    yield blades


@cache
def _collar():
    """Flare the pedicel into a lobed receptacle between the two sepal whorls."""
    a = np.linspace(0, tau, 21)
    r = np.array([0.016, 0.042, 0.055, 0.074, 0.124, 0.131])[:, None] * (1 + 0.12 * np.sin(5 * a))
    z = np.array([0.116, 0.086, 0.05, 0.019, -0.005, -0.043])[:, None] + np.zeros_like(a)
    p = np.stack((r * np.cos(a), r * np.sin(a), z), axis=-1)
    normals = _unit(np.cross(np.gradient(p, axis=0), np.gradient(p, axis=1)))
    normals[:, 0] = normals[:, -1] = _unit(normals[:, 0] + normals[:, -1])
    uv = np.stack(np.meshgrid(np.linspace(0.15, 0.88, len(r)), a / tau, indexing="ij"), axis=-1)
    return p.reshape(-1, 3), normals.reshape(-1, 3), _uv("stalk", uv.reshape(-1, 2)), _grid(*r.shape)


def _fringe(points, rng):
    """Taper fine trichomes outwards from the true polyline of each sepal."""
    edge = points[:, 1:, (0, -1)]
    # Stratify two roots along each margin segment, with different bends.
    a = np.repeat(edge[:, :-1].reshape(-1, 3), 2, axis=0)
    b = np.repeat(edge[:, 1:].reshape(-1, 3), 2, axis=0)
    n = len(a)
    location = (np.arange(n) % 2 + rng.uniform(0.03, 0.97, n)) / 2
    p = a + (b - a) * location[:, None]
    along = _unit(b - a)
    midrib = points[:, 1:-1, points.shape[2] // 2].reshape(-1, 3)
    across = a - np.repeat(midrib, 4, axis=0)
    # At the narrow tip a hair aligned with the margin could fold back on itself.
    out = _unit(across - along * (across * along).sum(axis=1, keepdims=True))
    lift = np.cross(along, out)
    direction = _unit(
        out + rng.uniform(-0.16, 0.83, (n, 1)) * along + rng.uniform(-0.94, 0.94, (n, 1)) * lift
    )
    length = rng.uniform(0.017, 0.047, (n, 1))
    bend = rng.uniform(-0.42, 0.42, (n, 1)) * lift + rng.uniform(0.13, 0.43, (n, 1)) * along
    mid = p + 0.58 * length * direction
    tip = p + length * (direction + bend)
    side = along * rng.uniform(0.0009, 0.00215, (n, 1))
    hair = np.stack((p - side, p + side, mid - 0.55 * side, mid + 0.55 * side, tip), axis=1)
    normals = np.repeat(_unit(np.cross(along, direction + bend)), 5, axis=0)
    uv = _uv("stalk", np.zeros((n * 5, 2)))  # Pale hair swatch shared with fruit stalks.
    faces = np.arange(n)[:, None] * 5 + [0, 1, 2, 1, 3, 2, 2, 3, 4]
    return hair.reshape(-1, 3), normals, uv, faces.ravel()


def _ripening(crown, radius, root):
    """Stagger colour and girth on a truss carrying several full-sized berries."""
    drop = root[2] - crown[2]
    lateral = abs(root[0] - crown[0])
    # Retain the large central fruit on a loaded, drooping truss.
    if lateral < radius and radius > 0.016 and drop > 0.055:
        return "ripe", 1.0
    # A millimetre key shares one ripening phase among siblings at every LOD.
    # Larger, lower berries tend to ripen before the outer fruit.
    key = np.rint(np.asarray(root) * 1000).astype("i4").view("u4")
    phase = np.random.default_rng(key).uniform(-0.040, 0.040)
    load = drop + 5 * (radius - 0.015) - 0.2 * lateral + phase
    if load >= 0.090:
        return "ripe", 1.0
    if load >= 0.075:
        return "blush", 0.96
    if load >= 0.045:
        return "whitefruit", 0.90
    return "greenfruit", 0.84


def berry_mesh(crown, axis, radius, tile, joint, root, tip, lod=0, seed=0, *, clustered=False, aisle=False):
    """Return local ENU Rig vertices and flat indices for one weighted fruit.

    Axis supplies the unloaded crown-to-tip vector in metres. Root and tip define the joint.
    The four aisle levels share the skin profile but leave achene relief to the atlas.
    """
    rng = np.random.default_rng(seed)
    z = _unit(-np.asarray(axis, dtype=float))
    y = _unit(np.cross(z, (1, 0, 0)))
    basis = np.stack((np.cross(y, z), y, z))
    pigment, girth = tile, 1.0
    if tile == "ripe" and clustered:
        pigment, girth = _ripening(crown, radius, root)
    skin = _skin(tile, lod, np.linalg.norm(axis) / radius, rng, pigment, girth, aisle)
    layers = [skin]
    if not aisle or lod < 2:
        layers.extend(_calyx(lod + int(aisle), rng))
    elif lod == 2:
        layers.extend(_calyx(2, rng, outer_only=True))
    vertices = np.zeros((sum(len(layer[0]) for layer in layers), 14), dtype="<f4")
    indices, start = [], 0
    for points, normals, uv, faces in layers:
        part = vertices[start : start + len(points)]
        part[:, :3] = crown + radius * (points @ basis)
        part[:, 3:6] = normals @ basis
        part[:, 6:8] = uv
        part[:, 13] = _LEAF if start else _BERRY
        indices.append(faces + start)
        start += len(points)
    vertices[:, 8:10] = (joint, 1)
    vertices[:, 10:13] = np.cross(_unit(np.asarray(tip) - root), vertices[:, :3] - root)
    return vertices, np.concatenate(indices).astype("<u4")
