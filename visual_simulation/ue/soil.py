"""Static potting mix and fallen plant fragments, in metres relative to the lip."""

from math import tau

import numpy as np

from .hard_surface import _grid, _unit


def _relief(local, extent, phase, slope, rng, lod):
    """A slightly off-centre heap with broad shoulders and smaller, unrelated undulations."""
    u, v = (2 * local / extent).transpose(2, 0, 1)
    x, y = (local + local[..., ::-1] * slope).transpose(2, 0, 1)
    # Ease into all four edges. The peak and the shallow saddles vary per pot.
    mound = (1 - u**2) * (1 - v**2)
    drift = 1 + slope[0] * u + slope[1] * v
    rolls = np.sin(18 * x + phase[2]) * np.cos(23 * y + phase[3])
    crest = .0024 + .0003 * np.sin(phase[0])
    height = mound * (crest * drift + .00085 * rolls)
    if not lod:
        height += .00135 * np.sin(39 * x + phase[0]) * np.cos(46 * y + phase[1])
        height += .0009 * np.cos(84 * x + phase[2]) * np.sin(112 * y + phase[3])
        height += rng.uniform(-.00125, .00125, height.shape)
    return np.clip(height, -.003, .00295)


def _moisture(xyz, centre, phase):
    """Subsurface feed near the two front sockets. Retain moisture in low pockets."""
    x, y, z = np.moveaxis(xyz, -1, 0)
    # The feed enters each side of a pot roughly 70 mm from the centre.
    # Blur the underground source over a few centimetres, with different
    # absorption on the two halves. No sharp wet rings on the surface.
    dx = x - centre[0]
    spread = .070 + .014 * np.sin(phase[1] + 24 * dx)
    ports = np.exp(-((np.abs(dx) - .072) / spread)**2 - ((y - .128) / .095)**2)
    pockets = np.clip((-z - .0035) / .005, 0, 1)
    return np.clip(.58 * ports + .42 * pockets, 0, 1)


def surface(m, lo, hi, seed, *, rim=None, lod=0, fed=False):
    """Sample the same mounds and grain at each resolution. Close the ends against the tub."""
    # Keep terrain noise independent of the scatter stream for this pot.
    rng = np.random.default_rng(np.random.SeedSequence(seed).spawn(1)[0])
    if lod:
        # The cheap shell has no end walls above -10 mm. Slope into its top
        # instead of spending twelve triangles on a flat, closed box.
        xy = np.stack(np.meshgrid(np.linspace(lo[0], hi[0], 5),
                                  np.linspace(lo[1], hi[1], 3), indexing="ij"), axis=2)
        xy[1, :, 0], xy[-2, :, 0] = lo[0] + .008, hi[0] - .008
    else:
        radius = rim[0, 0] - rim[4, 0]
        axes = [np.r_[a, a + radius / 2, np.linspace(a + radius, b - radius, n), b - radius / 2, b]
                for a, b, n in zip(lo, hi, (13, 8))]
        xy = np.stack(np.meshgrid(*axes, indexing="ij"), axis=2)
        # Follow all four rolled corners exactly, with no straight chord across the insert.
        i, j = np.array([-1, -1, -1, -2, -3]), np.array([-3, -2, -1, -1, -1])
        for arc, x, y in zip(rim.reshape(4, 5, 2), (i, -j - 1, -i - 1, j), (j, i, -j - 1, -i - 1)):
            xy[x, y] = arc

    # Independent of tessellation so the highlights don't jump on a LOD switch.
    phase = rng.uniform(0, tau, 4)
    slope = rng.uniform(-.32, .32, 2)
    flip = rng.integers(0, 2, 2)
    swap = rng.integers(2)
    offset = rng.uniform(-1, 1, 2)
    pitch = rng.uniform(.282, .346)
    if lod:
        xy[2, 1] += slope * (hi - lo) * .23
    else:
        inner = xy[3:-3, 3:-3]
        inner += rng.uniform(-.23, .23, inner.shape) * [np.diff(a)[3] for a in axes]
    local = xy - (lo + hi) * .5
    height = _relief(local, hi - lo, phase, slope, rng, lod)
    # Fill low pockets only under the crown strip. The outer edges stay
    # lower than the middle without lifting the entire aisle-facing half.
    height = np.where(xy[..., 1] < .23, .5 * (height + np.hypot(height, .00045)), height)
    if lod:
        height[[0, -1]] = -.004
    else:
        height[[0, -1]] = 0
        height[:, [0, -1]] = 0
    xyz = np.dstack((xy, height - .006))
    normals = _unit(np.cross(*np.gradient(xyz, axis=(0, 1))))
    # One continuous crop. Distort the two axes independently so large
    # pieces of mulch never mirror around the pot or stretch across a fold.
    u = .5 + .91 * local[..., 0] / (hi[0] - lo[0])
    u += .016 * offset[0] + .025 * np.sin(25 * local[..., 1] + phase[0])
    v = .5 + local[..., 1] / max(pitch, (hi[1] - lo[1]) / .74)
    v += .069 * np.sin(19 * local[..., 0] + phase[1]) + .056 * offset[1]
    uv = np.stack((u, v), axis=2)
    uv = np.where(flip, uv, 1 - uv)
    faces = _grid(*height.shape)
    if lod == 2:
        # Six triangles fan out from the crest (7) and three seal each
        # short end. Omit the four straight-edge midpoints of the 5x3 grid.
        faces = np.array([7, 3, 9, 7, 9, 10, 7, 10, 11, 7, 11, 5, 7, 5, 4, 7, 4, 3,
                          0, 3, 4, 0, 4, 2, 2, 4, 5, 9, 12, 10, 10, 12, 14, 10, 14, 11])
        keep, faces = np.unique(faces, return_inverse=True)
        xyz, normals, uv = (a.reshape(-1, a.shape[-1])[keep] for a in (xyz, normals, uv))
    # The scan is also used for small clods, plugs and recessed fasteners.
    # Only the display bed uses UV1 to mark the surface and store its dampness.
    bed = None
    if fed:
        moisture = _moisture(xyz, (lo + hi) * .5, phase)
        bed = np.stack((np.ones_like(moisture), moisture), axis=-1)
    m.add(xyz, normals, uv[..., ::-1] if swap else uv, "earth", faces, uv1=bed)
    return xyz.reshape(-1, 3)[faces.reshape(-1, 3)]


def grade(tri, xy):
    """Interpolate the actual support triangle under each point, including irregular diagonals."""
    edge = np.roll(tri, -1, axis=1) - tri
    x, y = xy.reshape(-1, 2).T
    # Most points only overlap one or two triangle bounds.
    lo, hi = tri.min(axis=1), tri.max(axis=1)
    point, face = np.nonzero((x[:, None] >= lo[:, 0]) & (x[:, None] <= hi[:, 0]) &
                             (y[:, None] >= lo[:, 1]) & (y[:, None] <= hi[:, 1]))
    area = (edge[face, :, 0] * (y[point, None] - tri[face, :, 1])
            - edge[face, :, 1] * (x[point, None] - tri[face, :, 0]))
    inside = np.all(area >= -1e-12, axis=1)
    chosen = np.full(len(x), -1, dtype=int)
    chosen[point[inside]] = np.flatnonzero(inside)
    if (chosen < 0).any():
        raise ValueError("Soil detail falls outside the lip")
    support = face[chosen]
    weights = np.roll(area[chosen], -1, axis=1)
    z = (tri[support, :, 2] * weights).sum(axis=1) / weights.sum(axis=1)
    return z.reshape(xy.shape[:-1])


def scatter(m, tri, patches, rng, tile, radii, aspect, pitch, *, coarse=False):
    """Partly buried clods, bark chips and perlite. Share each ragged shoulder and cap."""
    count = len(patches)
    if not count:
        return
    sides = 5 if coarse else 4
    weights = .15 + .55 * rng.dirichlet([1, 1, 1], count)
    centres = np.einsum("ij,ijk->ik", weights, patches)
    radius = rng.uniform(*radii, (count, 1))
    width = radius * rng.uniform(*aspect, (count, 1))
    angle = rng.uniform(0, tau, (count, 1))
    axis = np.stack((np.cos(angle), np.sin(angle)), axis=-1)
    across = axis[..., ::-1] * [-1, 1]
    theta = (np.arange(sides) + .5 + rng.uniform(-.16, .16, (count, sides))) * tau / sides
    radial = np.cos(theta)[..., None] * axis + np.sin(theta)[..., None] * across
    foot = (np.cos(theta) * radius)[..., None] * axis + (np.sin(theta) * width)[..., None] * across
    foot *= rng.uniform(.73, 1.19, (count, sides, 1))
    if coarse:
        shoulder = foot * rng.uniform(.32, .78, (count, sides, 1))
        cap = np.concatenate((shoulder, np.zeros((count, 1, 2))), axis=1)
        i = np.arange(sides)
        j = (i + 1) % sides
        faces = np.column_stack((i, j, i + sides, j, j + sides, i + sides,
                                 i + sides, j + sides, np.full(sides, 2 * sides)))
    else:
        # A short broken ridge costs only six faces per small crumb.
        cap = axis * (radius[:, :, None] * rng.uniform(.18, .42, (count, 2, 1))) * np.array([[1], [-1]])
        faces = np.array([0, 1, 4, 4, 1, 5, 1, 2, 5, 2, 3, 5, 5, 3, 4, 3, 0, 4])
    xy = np.concatenate((foot, cap), axis=1)
    points = centres[:, None, :2] + xy
    z = grade(tri, points)
    z[:, :sides] -= .00065
    rise = np.minimum(width * rng.uniform(.32, .85, (count, 1)), .0056)
    lift = rng.uniform(.34 if coarse else .62, 1., cap.shape[:2])
    if coarse:
        lift[:, -1] = 1
    z[:, sides:] += np.minimum(rise, -.00218 - z[:, sides:]) * lift
    xyz = np.dstack((points, z))
    normals = np.zeros_like(xyz)
    normals[:, :sides, :2], normals[:, :sides, 2] = radial, .32
    normals[:, sides:, 2] = 1
    if coarse:
        normals[:, sides:-1, :2] = .86 * radial
    indices = faces.ravel() + (np.arange(count) * xyz.shape[1])[:, None]
    uv = rng.uniform(.15, .85, (count, 1, 2)) + xy / pitch
    m.add(xyz, _unit(normals), uv, tile, indices)


def litter(m, tri, patches, rng):
    """A curled, serrated leaflet or a few shed petals resting on the sampled surface."""
    leaves = rng.choice([0, 1, 2], p=[.45, .45, .10])
    petals = rng.choice([0, 1, 2, 3], p=[.46, .28, .18, .08])
    centres = []
    for point in patches[:, :, :2].mean(axis=1):
        if len(centres) == leaves + petals:
            break
        if all(np.linalg.norm(point - other) > .05 for other in centres):
            centres.append(point)
    for k, centre in enumerate(centres):
        leaf = k < leaves
        tile = rng.choice(["oldleaf", "wood"]) if leaf else "petal"
        length = rng.uniform(.024, .047) if leaf else rng.uniform(.007, .012)
        half = length * (rng.uniform(.19, .33) if leaf else rng.uniform(.31, .46))
        t = np.linspace(0, 1, 11 if leaf else 7)[:, None]
        w = np.array([-1., 0., 1.])
        flanks = rng.uniform(.85, 1.07, (len(t), 3))
        if leaf:
            profile = (.06 + np.sin(t * np.pi)**.64) * (.72 + .42 * t)
            flanks[1::2] *= .84
            flanks[rng.integers(2, 9), rng.choice([0, 2])] *= .57
        else:
            profile = np.array([.12, .48, .79, 1., 1., .78, .28])[:, None]
        lateral = w * half * flanks * profile + rng.uniform(-.26, .26) * half * np.sin(t * np.pi)
        angle = rng.uniform(0, tau)
        axis = np.array([np.cos(angle), np.sin(angle)])
        xy = centre + (t - .5)[..., None] * length * axis
        xy = xy + lateral[..., None] * axis[::-1] * [-1, 1]
        fold = w**2 * rng.uniform(.07, .34, 3) * profile
        curl = rng.uniform(.12, .42) * (2 * t - 1)**2 * (.12 + .88 * t)
        z = grade(tri, xy) - .00012 + half * (fold + curl)
        xyz = np.dstack((xy, np.minimum(z, -.00212)))
        normals = _unit(np.cross(*np.gradient(xyz, axis=(0, 1))))
        if tile == "wood":
            # Warm, mottled ochre from the bark scan, with the fibres meeting at the fold.
            uv = (.125, .815) + np.stack((.095 * w * flanks * profile, .25 * (t - .5) - .05 * abs(w)), axis=2)
        else:
            uv = np.stack(np.broadcast_arrays(.5 + .48 * w, .99 - .98 * t), axis=2)
        m.add(xyz, normals, uv, tile, _grid(len(t), len(w)))
    return np.asarray(centres).reshape(-1, 2)
