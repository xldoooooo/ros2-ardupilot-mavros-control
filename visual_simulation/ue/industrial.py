"""UE presentation geometry for the plant factory, authored in ENU metres.
The original hall's pivots, optical targets, floor rails and collision proxies
stay in the rig. Lights follow the projected apertures of their diffusers.
"""

from itertools import pairwise
from math import cos, pi, sin, tau
from random import Random

import numpy as np

from .hard_surface import Mesh, _grid, _unit

# Measured from the aisle edge. The three close-set fixtures sit below the
# cross rail, like the Fuyang film. Diameters and clip lengths are photo estimates.
_LED_Y = (.030, .150, .270)
_TUBE_RADIUS = .013
_DROP = .046  # Deck underside to the lowest point of the diffuser, metres.
SAMPLE = (4., 10.)  # Cut through two bays. Doors remain clear of the trimmed rack.
SAMPLE_ENDS = (3.2, 10.8)
_TOP = 12  # Six independently dimmable levels on either side, then the roof.


class _Assembly(Mesh):
    """Model both racks from the aisle outwards, reflecting normals and winding together."""

    def __init__(self, part, edge, z):
        super().__init__()
        self.part = part
        self.edge = edge
        self.z = z
        self.sign = -1 if part.center[1] < 0 else 1
        self.lights = []
        self.last_label = -np.inf

    def finish(self):
        vertices, indices = super().finish()
        vertices[:, 1] += self.edge
        vertices[:, 2] += self.z
        if self.sign < 0:
            vertices[:, [1, 4]] *= -1
            indices = indices.reshape(-1, 3)[:, ::-1].ravel()
        vertices[:, :3] -= self.part.center
        return vertices, indices


def _curve(a, b, c, d, intervals=12):
    """Sample a cubic hose with end tangents aligned to its two fittings."""
    t = np.linspace(0, 1, intervals + 1)[:, None]
    s = 1 - t
    return s**3 * a + 3 * s**2 * t * b + 3 * t**2 * s * c + t**3 * d


def _bolt(m, x, y, z):
    """Washer, faceted head and recessed hex keyway face the aisle."""
    m.tube([(x, y, z), (x, y - .001, z)], .0048, "metal", 12)
    a = np.arange(6) * (tau / 6) + x * 8 + z * 11
    radial = np.column_stack((np.cos(a), np.zeros_like(a), np.sin(a)))
    profile = ((.0036, .0009), (.0036, .0031), (.0032, .0035), (.0015, .0035), (.0015, .002))
    rings = np.array([(x, y - d, z) + r * radial for r, d in profile])
    m.quad(np.stack((rings[:-1], np.roll(rings[:-1], -1, 1), np.roll(rings[1:], -1, 1),
                     rings[1:]), axis=2), "metal")
    m.add(rings[-1], (0, -1, 0), .5 + .5 * radial[:, ::2], "wire", [0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5])


def _fold(m, a, b, center, profile, tile, *, across=False, kind=None, pitch=.30):
    """Sweep a folded sheet along X or Y. The section is specified in millimetres."""
    section = np.asarray(center) + .001 * np.asarray(profile)
    facets = np.stack((section[:-1], section[1:], section[1:], section[:-1]), axis=1)
    runs = np.linspace(a, b, 1 + int(np.ceil((b - a) / pitch)))
    uv = np.empty((len(runs) - 1, len(facets), 4, 2))
    u = np.array([0, 0, 1, 1]) * (runs[1] - runs[0]) / pitch
    uv[..., 0] = u
    uv[1::2, :, :, 0] = u[::-1]
    edge = np.r_[0., np.cumsum(np.linalg.norm(np.diff(section, axis=0), axis=1))]
    edge = 1 - np.abs(1 - edge / max(.100, .5 * edge[-1]))
    uv[..., 1] = np.stack((edge[:-1], edge[1:], edge[1:], edge[:-1]), axis=1)
    xyz = np.empty((*uv.shape[:-1], 3))
    xyz[..., 0] = np.stack((runs[:-1], runs[:-1], runs[1:], runs[1:]), axis=1)[:, None]
    xyz[..., 1:] = facets
    if across:
        xyz = xyz[:, :, ::-1, :][..., [1, 0, 2]]
        uv = uv[:, :, ::-1]
    m.quad(xyz, tile, kind=kind, uv=uv.reshape(-1, 4, 2))


def _channel(m, a, b, y, z, depth, height, tile, radius=.0014, bevel=0.):
    """Rolled longitudinal corners catch grazing light, even on a thin painted extrusion."""
    angle = (np.arange(4)[:, None] + np.linspace(0, 1, 4)) * pi / 2
    normal = np.column_stack((np.cos(angle).ravel(), np.sin(angle).ravel()))
    sign = np.repeat([[1, 1], [-1, 1], [-1, -1], [1, -1]], 4, axis=0)
    yz = (y, z) + sign * (np.array([depth, height]) / 2 - radius) + normal * radius
    xyz = np.empty((len(yz) + 1, 2, 3))
    xyz[:, :, 1:] = np.vstack((yz, yz[0]))[:, None]
    n = np.column_stack((np.zeros(len(xyz)), np.vstack((normal, normal[0]))))
    uv = np.zeros((len(xyz), 2, 2))
    # Only the YZ section exists before the sweep assigns X to each band.
    perimeter = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xyz[:, 0, 1:], axis=0), axis=1))]
    bands = max(1, round((b - a) / .36))
    # Keep the grain round on the narrow front rail and the diffuser housings.
    width = (b - a - 2 * bevel) / bands
    scale = max(width, min(.16, perimeter[-1]))
    uv[:, 1, 0] = width / scale
    uv[:, :, 1] = .5 + (perimeter[:, None] - .5 * perimeter[-1]) / max(perimeter[-1], scale)
    for start, stop in pairwise(np.linspace(a + bevel, b - bevel, bands + 1)):
        xyz[:, :, 0] = (start, stop)
        m.add(xyz, n[:, None], uv, tile, _grid(len(xyz), 2))
    fan = np.array([(0, j, j + 1) for j in range(1, len(yz) - 1)])
    for x, direction in ((a, -1), (b, 1)):
        if bevel:
            t = np.linspace(0, pi / 2, 3)[:, None]
            axis = np.array([direction, 0, 0])
            rounded = n[:, None] * np.sin(t) + axis * np.cos(t)
            base = xyz[:, 0] - bevel * n
            base[:, 0] = x - bevel * direction
            tex = np.broadcast_to(uv[:, :1], (*rounded.shape[:2], 2)).copy()
            tex[..., 0] = np.linspace(.03, .06, len(t))
            order = _grid(*rounded.shape[:2]).reshape(-1, 3)[:, ::-direction]
            m.add(base[:, None] + bevel * rounded, rounded, tex, tile, order)
        flat = yz - bevel * normal
        cap = np.column_stack((np.full(len(yz), x), flat))
        m.add(cap, (direction, 0, 0), .5 + (flat - (y, z)) / (depth, height), tile, fan[:, ::direction])


def _lead(m, a, y, z, reach=1., *, recessed=False):
    """Feed the transverse splitter. A shared shelf has less room for the last lead."""
    # Angle the gland towards the raceway so the cord clears the front upright.
    end = np.array((a - .021, y + .020 * reach, z + .012))
    m.tube([end + (.009, -.012 * np.sign(reach), 0), end], .0052, "ink", 8)
    turn = np.linspace(np.arcsin(.6), 0., 7)
    radius = .041 if recessed else .052
    bend = end + radius * np.column_stack((.8 - np.cos(turn), reach * (.6 - np.sin(turn)), np.zeros_like(turn)))
    x, h = bend[-1, 0], z + .012
    m.tube(np.vstack((bend, (x, y + .071 * reach, h))), .0031, "rubber", 7, caps=False)
    m.tube([(x, y + .070 * reach, h), (x, y + .110 * reach, h)], .0074, "ink", 10)
    m.tube([(x, y + .077 * reach, h), (x, y + .088 * reach, h)], .0092, "wire", 8)
    m.box((x, y + .109 * reach, z + .018), (.020, .022, .018), "duct")


def _ceiling_light(m, x, y, z, width):
    """The workshop ceiling retains its flat, separately switched white panel."""
    depth = .060
    m.lights.append({"group": _TOP, "center": [x, m.sign * (y + m.edge), z + m.z],
                     "width": width, "height": depth})
    a, b = x - width / 2, x + width / 2
    front, rear = y - depth / 2, y + depth / 2
    _channel(m, a - .006, b + .006, y, z + .012, depth + .008, .014, "duct", .002)
    for start, stop, side in ((a, b, front), (b, a, rear)):
        m.quad([(start, side, z), (stop, side, z), (stop, side, z + .005), (start, side, z + .005)],
               "offwhite", group=_TOP)
    m.quad([(a, rear, z), (b, rear, z), (b, front, z), (a, front, z)], "lamp", kind=2, group=_TOP)
    for end, sign in ((a, -1), (b, 1)):
        start, stop = sorted((end, end + sign * .014))
        _channel(m, start, stop, y, z + .0105, depth + .010, .021, "offwhite", .004, .0016)
        edge = [(end, front, z), (end, rear, z), (end, rear, z + .0016), (end, front, z + .0016)]
        m.quad(edge[::sign], "offwhite")
    for at in (x - width * .31, x + width * .31):
        m.box((at, y, z + .0195), (.016, depth + .013, .007), "metal")
        for d in (-1, 1):
            m.box((at, y + d * (depth / 2 + .0048), z + .011), (.016, .002, .014), "patina")
    m.tube([(a - .014, y, z + .011), (a - .022, y, z + .011)], .0043, "ink")
    connection = x - .75 + .046
    m.box((connection, y, z + .069), (.018, .027, .029), "duct")
    m.tube(_curve((a - .022, y, z + .011), (a - .075, y, z + .011),
                  (connection + .042, y, z + .069), (connection, y, z + .069)),
           .0035, "rubber", caps=False)


def _grow_tube(m, x, y, z, width, group, *, wiring=None, reach=1., lod=0):
    """Extrude an opal lens and solid spine. The downward light spans the projected diameter."""
    r = _TUBE_RADIUS
    a, b = x - width / 2, x + width / 2
    axis = z + r
    m.lights.append({"group": group, "center": [x, m.sign * (y + m.edge), z + m.z],
                     "width": width, "height": 2 * r})

    # Roll the luminous surface past both tangents, so the side stays lit at eye level.
    # The back and lens share the seam. UV0 repeats every 16 chips (200 mm) along X.
    seam = 5 * pi / 8
    arc = np.linspace(-seam, seam, 21 if lod == 0 else 11)
    if lod == 2:
        arc = np.array([-seam, -pi / 2, -pi / 4, 0, pi / 4, pi / 2, seam])
    for glow, angle in ((True, arc), (False, np.linspace(seam, tau - seam, (13, 7, 5)[lod]))):
        normal = np.column_stack((np.zeros_like(angle), -np.sin(angle), -np.cos(angle)))
        # The opal shoulder transmits less than the centre. A zero in UV1.y
        # continues to identify the flat lights in existing and research data.
        flux = .68 + .32 * np.cos(angle)
        circuit = np.column_stack((np.full_like(angle, group), flux)) if glow else None
        ring = np.empty((2, len(angle), 3))
        ring[..., 1:] = (y, axis) + r * normal[:, 1:]
        uv = np.empty((*ring.shape[:2], 2))
        uv[..., 1] = np.linspace(0., 1., len(angle))
        for i in range(int(np.ceil(width / .2)) if glow else 1):
            left, right = (a + i * .2, min(b, a + (i + 1) * .2)) if glow else (a, b)
            ring[:, :, 0] = np.array([left, right])[:, None]
            uv[0, :, 0] = 0.
            uv[1, :, 0] = (right - left) / .2 if glow else 1.
            m.add(ring, normal, uv, "grow" if glow else "tray", _grid(2, len(angle)),
                  kind=2 if glow else 0, group=group, uv1=circuit)

    for end, sign in ((a, -1), (b, 1)):
        m.tube([(end, y, axis), (end + sign * .014, y, axis)], r + .0006, "tray", (24, 12, 8)[lod])
        if lod == 0:
            m.tube([(end + sign * .001, y, axis), (end + sign * .003, y, axis)], r + .001, "duct", 24)
    # Two suspension clips grip the unlit spine, leaving air visible above the tube.
    clip = [(13, 18), (14, 20), (9, 26), (8, 35), (6, 37), (-6, 37),
            (-8, 35), (-9, 26), (-14, 20), (-13, 18)]
    for at in (x - width * .31, x + width * .31):
        if lod < 2:
            _fold(m, at - .009, at + .009, (y, z), clip, "duct")
        m.box((at, y, z + .031), (.014, .015, .014), "offwhite")
    _lead(wiring if wiring is not None else m, a, y, z, reach, recessed=wiring is not None)


def _lamp_bank(m, a, b, deck, group, *, wiring=None, depth=None, lod=0, lanes=_LED_Y):
    """Three parallel tubes near the aisle, dropped from two crossbars per bay."""
    x, width = (a + b) / 2, b - a - .110
    z = deck - _DROP
    # Connect the glands to a common transverse trunk just behind the post.
    stop = lanes[-1] + .123
    if depth is not None:
        stop = min(stop, depth - .005)
    feed = wiring if wiring is not None else m
    # The detachable harness must clear both the 44 mm column and its cleat.
    splitter = a + (.035 if wiring is not None else .024)
    feed.box((splitter, stop / 2, z + .031), (.017, stop - .044, .012), "wire")
    for dy in (.084, stop - .036):
        feed.box((splitter, dy, deck - .005), (.014, .015, .010), "duct")
    saddle = [(17, 46), (12, 46), (9, 37), (-9, 37), (-12, 46), (-17, 46)]
    for at in (x - width * .31, x + width * .31):
        _fold(m, .006, stop, (at, z), saddle[::-1], "shutter", across=True, kind=0, pitch=.22)
        for dy in (.084, stop - .036):
            m.tube([(at, dy, z + .033), (at, dy, z + .037)], .005, "metal", 6)
    for i, y in enumerate(lanes):
        reach = 1. if depth is None else min(1., (stop - .013 - y) / .110)
        if lanes != _LED_Y:
            # On narrow racks the rear lead turns forwards. Keep its connector
            # and the middle lead on opposite sides of the cable tray.
            distance = (.5 * (lanes[2] - lanes[1]) - .015) / .109
            reach = (.60, distance, -distance)[i]
        _grow_tube(m, x, y, z, width, group, wiring=feed, reach=reach, lod=lod)
        # One shallow return lobe for the bank, centred over the middle tube.
        if y == lanes[1]:
            m.lights[-1]["shoulder_span"] = lanes[-1] + lanes[0]


def _fibres(m, patches, rng):
    """Curl narrow coir strands across individual faces with both tips anchored below grade."""
    n = len(patches)
    turn = (np.arange(3) + rng.integers(0, 3, (n, 1))) % 3
    p = patches[np.arange(n)[:, None], turn]
    t = np.linspace(0, 1, 5)
    arch = np.sin(t * pi)
    u = .11 + t * rng.uniform(.49, .67, (n, 1))
    v = .12 + arch * rng.uniform(-.07, .18, (n, 1))
    # Varying the third barycentric weight gives the ribbon its width and bend.
    line = np.stack((1 - u - v, u, v), axis=2) @ p
    line[..., 2] += arch * rng.uniform(.0006, .0014, (n, 1)) - .00015
    half = (p[:, 2] - p[:, 0]) * rng.uniform(.006, .013, (n, 1))
    points = np.stack((line - half[:, None], line + half[:, None]), axis=2)
    normals = _unit(np.cross(*np.gradient(points, axis=(1, 2))))
    uv = .5 + (points - line[:, 2, None, None])[..., :2] / .032
    faces = _grid(len(t), 2) + (np.arange(n) * len(t) * 2)[:, None]
    m.add(points, normals, 1 - abs(1 - uv % 2), "wrap", faces)


def _root(m, origin, tri, rng):
    """Expose a short lateral root then bury it, following the actual substrate triangles."""
    dx = rng.uniform(.009, .023) * rng.choice((-1, 1))
    end = rng.uniform(.043, .064)
    offset = .008 * np.sign(dx)
    path = origin + _curve((offset, .005), (dx * 1.5, .019), (offset, .023), (dx, end), 9)
    edge = np.roll(tri, -1, axis=1) - tri
    rel = path[:, None, None] - tri[None, :, :, :2]
    area = edge[..., 0] * rel[..., 1] - edge[..., 1] * rel[..., 0]
    support = np.argmax(area.min(axis=2), axis=1)
    weights = np.roll(area[np.arange(len(path)), support], -1, axis=1)
    height = (tri[support, :, 2] * weights).sum(axis=1) / weights.sum(axis=1)
    height += np.array([-1.2, -.3, .42, .54, .3, -.38, .03, .4, -.1, -1.]) * .001
    m.tube(np.column_stack((path, height)), .00042, "wrap", 5, caps=False)


def _soil(m, rim, roots, seed):
    """Seat a gently uneven bed in the actual rounded opening of the tub."""
    rng = np.random.default_rng(seed)
    lo, hi = rim.min(axis=0), rim.max(axis=0)
    center = (lo + hi) * .5
    radius = rim[0, 0] - rim[4, 0]
    # The two outer lines on each side sample the rolled corners precisely.
    axes = [np.r_[a, a + radius / 2, np.linspace(a + radius, b - radius, 11), b - radius / 2, b]
            for a, b in zip(lo, hi)]
    xy = np.stack(np.meshgrid(*axes, indexing="ij"), axis=2)
    last = len(xy) - 1
    corner = np.array([[last, last - 2], [last, last - 1], [last, last], [last - 1, last], [last - 2, last]])
    for arc in rim.reshape(4, 5, 2):
        xy[tuple(corner.T)] = arc
        corner = np.column_stack((last - corner[:, 1], corner[:, 0]))
    middle = xy[3:-3, 3:-3]
    middle += rng.uniform(-.008, .008, middle.shape)
    xy[last // 2, :, 0] = center[0]
    xy[:, last // 2, 1] = center[1]
    relief = np.sin(xy[..., 0] * 37) * np.cos(xy[..., 1] * 31 + rng.uniform(0, tau))
    h = np.zeros(xy.shape[:2])
    h[1:-1, 1:-1] = .0011 * relief[1:-1, 1:-1] + rng.uniform(-.0009, .0009, (last - 1, last - 1))
    xyz = np.dstack((xy, -.006 + h))
    normal = _unit(np.cross(*np.gradient(xyz, axis=(0, 1))))
    # Mirror the 312.5 mm soil scan across each pot, with a small variation in placement and grain.
    pitch = np.maximum(rng.uniform(.304, .339, 2), (hi - lo) / 1.86)
    local = (xy - center) / pitch
    phase = rng.uniform(0, tau, 2)
    warp = .026 * np.sin(6 * local[..., ::-1] + 3 * local + phase)
    uv = np.abs(local) + warp + rng.uniform(.028, .041, 2)
    uv = np.where(rng.integers(0, 2, 2), uv, 1 - uv)
    faces = _grid(*h.shape)
    if rng.random() < .5:
        uv = uv[..., ::-1]
    m.add(xyz, normal, uv, "earth", faces)

    # Sample a few triangular footprints. Barycentrics keep each clod embedded in a single face.
    tri = xyz.reshape(-1, 3)[faces.reshape(-1, 3)]
    eligible = np.all((tri[:, :, :2] > lo + .026) & (tri[:, :, :2] < hi - .026), axis=(1, 2))
    # Keep loose material away from the crowns. They emerge from the soil itself.
    gap = tri.mean(axis=1)[:, None, :2] - roots
    clear = eligible & np.all(np.sum(gap**2, axis=2) > .047**2, axis=1)
    # Each rear shoot sends a runner straight back to a second crown. Leave a
    # strip of undisturbed coir beneath that stem as well as around the first.
    runners = roots[roots[:, 1] > .245, 0]
    span = (tri[..., 0].min(axis=1)[:, None] < runners + .006) & (
        tri[..., 0].max(axis=1)[:, None] > runners - .006)
    clear &= ~(span.any(axis=1) & (tri[..., 1].max(axis=1) > .24) & (tri[..., 1].min(axis=1) < .504))
    open_faces = np.flatnonzero(clear)
    strands = rng.choice(open_faces, min(len(open_faces), rng.integers(16, 24)), replace=False)
    _fibres(m, tri[strands], rng)
    candidates = roots[np.all((roots > lo + [.035, 0]) & (roots < hi - [.035, .074]), axis=1)]
    if len(candidates):
        _root(m, candidates[np.argmax(candidates[:, 1])], tri, rng)
    bark = min(len(open_faces) // 2, rng.integers(7, 13))
    grains = rng.choice(open_faces, min(len(open_faces), bark + rng.integers(16, 24)), replace=False)
    eligible[grains] = False
    clods = rng.choice(np.flatnonzero(eligible), min(33, int(eligible.sum())), replace=False)
    patches = tri[np.r_[clods, grains]]
    angle = np.arange(6) * tau / 6 + rng.uniform(0, tau, (len(patches), 1))
    u = 1 / 3 + np.cos(angle) * rng.uniform(.09, .226, angle.shape)
    v = 1 / 3 + np.sin(angle) * rng.uniform(.045, .115, angle.shape)
    base = np.stack((1 - u - v, u, v), axis=-1) @ patches
    apex = patches.mean(axis=1)
    weight = rng.dirichlet([1, 1, 1], len(grains))
    offset = np.einsum("ij,ijk->ik", weight, tri[grains])
    size = rng.uniform(.32, .63, (len(grains), 1))
    extra = slice(len(clods), None)
    base[extra] = offset[:, None] + (base[extra] - offset[:, None]) * size[:, None]
    apex[extra] = offset + (apex[extra] - offset) * size
    base[..., 2] -= .0003
    apex[:, 2] += rng.uniform(.001, .0018, len(apex))
    apex[extra, 2] = np.minimum(apex[extra, 2] + .0005, -.0023)
    wedges = np.stack((np.broadcast_to(apex[:, None], base.shape), base, np.roll(base, -1, axis=1)), axis=2)
    n = _unit(np.cross(wedges[:, :, 1] - wedges[:, :, 0], wedges[:, :, 2] - wedges[:, :, 0]))
    shift = rng.uniform(.10, .90, (len(patches), 1, 1, 2))
    tex = wedges[..., :2] - apex[:, None, None, :2]
    start = 0
    for stop, tile, pitch in ((len(clods), "earth", .3125), (len(clods) + bark, "wood", .24),
                              (len(patches), "bin", .012)):
        sl = slice(start, stop)
        uv = shift[sl] + tex[sl] / pitch
        m.add(wedges[sl], n[sl, :, None], 1 - abs(1 - uv % 2), tile, np.arange(wedges[sl].size // 3))
        start = stop


def _pot(m, left, right, back, roots, rng):
    """Tapered, rounded hydroponic tub, rolled lip and substrate."""
    x, y = (left + right) / 2, (.106 + back) / 2
    half = np.array([(right - left) / 2 - .012, y - .106])
    # Each corner follows its own quarter circle with shared tangents on straight sections.
    quadrants = np.arange(4)[:, None]
    a = (quadrants + np.linspace(0, 1, 5)) * pi / 2
    radial = np.stack((np.cos(a), np.sin(a)), axis=-1).reshape(-1, 2)
    sign = np.repeat([[1, 1], [-1, 1], [-1, -1], [1, -1]], 5, axis=0)
    radial = np.vstack((radial, radial[0]))
    sign = np.vstack((sign, sign[0]))
    # The twin return flares 7 mm around the back, reducing to 3.5 mm alongside
    # the fruit support. Keep the inner seat clear of the lowest petioles.
    inset = .0015
    profile = [(-.097, -.009), (-.012, 0), (-.010, .002), (-.010, .0055),
               (-.008, .007), (-.004, .007), (-.002, .005), (-.002, -.001), (-.006, -inset)]
    xy = (x, y) + radial * .017 + sign * (half - .017)
    # Mirror the PVC wear every 240 mm, interpolating across corners and along flats.
    u = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    breaks = np.arange(.24, u[-1], .24)
    path = np.sort(np.r_[u, breaks[np.min(abs(breaks[:, None] - u), axis=1) > .0001]])
    k = np.searchsorted(u, path).clip(1, len(u) - 1)
    t = ((path - u[k - 1]) / (u[k] - u[k - 1]))[:, None]
    outward = (1 - t) * radial[k - 1] + t * radial[k]
    origin = (1 - t) * xy[k - 1] + t * xy[k]
    flare = 1 + .5 * np.minimum(outward[:, 1], 0)
    uv = np.empty((len(path), 2, 2))
    uv[..., 0] = (1 - np.abs(1 - (path / .24) % 2))[:, None]
    v = 0
    for j, ((z0, d0), (z1, d1)) in enumerate(pairwise(profile)):
        offset = np.array([d0, d1])
        depth = np.where(offset > 0, flare[:, None] * offset, offset)
        points = np.empty((len(path), 2, 3))
        points[:, :, :2] = origin[:, None] + outward[:, None] * depth[..., None]
        points[:, :, 2] = z0, z1
        normal = _unit(np.column_stack((outward * (z1 - z0), depth[:, 0] - depth[:, 1])))
        if j:
            projected = np.hypot(z1 - z0, d1 - d0) / .085
            uv[..., 1] = v, v + projected
            v += projected
        else:
            uv[..., 1] = 1, 0
        tile = "shell" if j else rng.choice(("shell", "shell", "shell", "carton5"))
        m.add(points, normal[:, None], uv, tile, _grid(*points.shape[:2]))
    # Exclude the seam copy to keep both end faces non-degenerate.
    _soil(m, (xy - radial * inset)[:-1], roots, rng.getrandbits(32))
    ring = (xy - radial * .009)[:-1]
    cap = np.column_stack((ring, np.full(len(ring), -.097)))
    fan = np.array([(0, j + 1, j) for j in range(1, len(ring) - 1)])
    m.add(cap, (0, 0, -1), .5 + (ring - (x, y)) / (2 * half), "shell", fan)


def _sticker(m, x, width, height, z, *, end=None):
    """Seat a clipped-corner inspection form on the drafted front or end wall."""
    w, h = width / 2, height / 2
    card = np.array([(w, h - .002), (w - .002, h), (.002 - w, h), (-w, h - .002),
                     (-w, .002 - h), (.002 - w, -h), (w - .002, -h), (w, .002 - h)])
    tilt = Random(f"{m.part.name}:{x}").uniform(-.032, .032)
    u, v = (card @ [[cos(tilt), sin(tilt)], [-sin(tilt), cos(tilt)]]).T
    z = z + v
    draft = -(z + .012) * .009 / .085
    if end is None:
        normal = (0, -1, -.009 / .085)
        front = np.column_stack((x + u, .10565 + draft, z))
    else:
        cut, inward = end
        normal = (-inward, 0, -.009 / .085)
        front = np.column_stack((cut + inward * (.01165 + draft), x - inward * u, z))
    normal = _unit(np.asarray(normal))
    fan = [(0, j, j + 1) for j in range(1, len(card) - 1)]
    m.add(front, normal, .5 + card / (width, -height), "label", fan)
    backing = front - .00042 * normal
    m.quad(np.stack((front, backing, np.roll(backing, -1, 0), np.roll(front, -1, 0)), axis=1), "tray")


def _label(m, left, right, ports, desired):
    """Bond the sticker to a straight part of the drafted wall, away from the feed ports."""
    choices = []
    for a, b in pairwise((left + .024, *ports, right - .024)):
        if b - a >= .118:
            choices.append(min(max(desired, a + .059), b - .059))
    if not choices:
        return
    x = min(choices, key=lambda pos: abs(desired - pos))
    _sticker(m, x, .082, .028, -.066)
    m.last_label = (left + right) / 2


def _hose_shape(length, route, rng, reverse):
    """Route from an upright barb to a horizontal socket in local millimetres."""
    start, end = (0, 63, -71), (length, 89, -51)
    if route == "coil":
        # Move the second pass towards the aisle before it crosses the first.
        t = np.linspace(0, 1, 96)
        turn = tau * t
        arc = 1 - np.cos(turn)
        u = np.clip((t - .327) / .419, 0, 1)
        shift = u * u * (3 - 2 * u)
        x = rng.uniform(13, 17) * (-1 if reverse else 1) * arc + rng.uniform(-2, 6) * shift
        y = 63 - rng.uniform(12.1, 13.8) * shift
        z = -71 + rng.uniform(12, 16) * np.sin(turn) + rng.uniform(-2, 2) * arc + rng.uniform(-4, 5) * shift
        loop = np.column_stack((x, y, z))
        tail = _curve(loop[-1], (x[-1], y[-1], rng.uniform(-42, -34)), (length, rng.uniform(44, 56), -51), end, 36)
        return np.vstack((loop, tail[1:]))
    if route == "arc":
        mid = np.array([length * rng.uniform(.38, .72), rng.uniform(56, 72), rng.uniform(-73, -58)])
        tangent = np.array([length * rng.uniform(.125, .23), rng.uniform(-2, 5), rng.uniform(-8, 4)])
        lead = _curve(start, (0, 63, rng.uniform(-52, -40)), mid - tangent, mid, 36)
        tail = _curve(mid, mid + tangent, (length, rng.uniform(47, 70), -51), end, 36)
        return np.vstack((lead, tail[1:]))

    # Roll off the barb in a quarter circle. Slack can fall in front of or
    # behind the irrigation main without moving either of the two fittings.
    front = route == "front"
    tilt = rng.uniform(-.46, -.12) if front else rng.uniform(.14, .52)
    phi = np.linspace(0, pi / 2, 18)
    arc = 1 - np.cos(phi)
    elbow = start + rng.uniform(8.5, 12.5) * np.column_stack((arc * cos(tilt), arc * sin(tilt), np.sin(phi)))
    x = rng.uniform(max(.33 * length, elbow[-1, 0] + 25), min(.73 * length, length - 26))
    height = rng.uniform(-99, -81) if front else rng.uniform(-89, -77)
    mid = np.array([x, rng.uniform(49.4, 50.3) if front else rng.uniform(76, 80), height])
    dx = x - elbow[-1, 0]
    first = elbow[-1] + max(14, dx * rng.uniform(.24, .48)) * np.array([cos(tilt), sin(tilt), 0])
    lead = _curve(elbow[-1], first, mid - [max(13, dx * rng.uniform(.27, .47)), 0, 0], mid, 36)
    last = (length, rng.uniform(46, 52) if front else rng.uniform(63, 70), -51)
    tail = _curve(mid, mid + [max(15, (length - x) * rng.uniform(.38, .67)), 0, 0], last, end, 36)
    return np.vstack((elbow, lead[1:], tail[1:]))


def _hose_path(length, route, rng, reverse):
    """Fit the slack within the old 22 segments, sampling bends more closely than straights."""
    for _ in range(12):
        p = _hose_shape(length, route, rng, reverse)
        # Allow half a millimetre beyond the combined 8 and 2.1 mm radii.
        if np.min(np.linalg.norm(p[:, 1:] - [63, -89], axis=1)) < 10.6:
            continue
        delta = np.diff(p, axis=0)
        distance = np.linalg.norm(delta, axis=1)
        axis = delta / distance[:, None]
        turn = np.arccos(np.clip(np.sum(axis[1:] * axis[:-1], axis=1), -1, 1))
        # Reject tight changes in tangent that would kink a 4.2 mm tube.
        if np.any(7.5 * turn > .5 * (distance[:-1] + distance[1:])):
            continue
        bend = np.r_[0., turn] + np.r_[turn, 0.]
        s = np.r_[0., np.cumsum(.47 * distance / distance.sum() + .53 * bend / bend.sum())]
        knots = np.linspace(0, 1, 23)
        path = np.column_stack([np.interp(knots, s, col) for col in p.T])
        # Avoid twisting the seven-sided sweep when the line doubles back.
        tangents = _unit(np.diff(path, axis=0))
        tangents = _unit(np.vstack((tangents[0], tangents[:-1] + tangents[1:], tangents[-1])))
        ref = np.eye(3)[np.abs(tangents).max(axis=0).argmin()]
        radial = _unit(np.cross(tangents, ref))
        if np.all(np.sum(radial[:-1] * radial[1:], axis=1) > .55):
            return path
    return _curve((0, 63, -71), (0, 63, -42), (length, 48, -51), (length, 89, -51), 22)


def _dripper(m, x, spread, rng, bay, *, lod=0):
    """A pressure barb, flexible loop and inlet all terminate on solid couplers."""
    y = .063
    if lod == 0:
        m.tube([(x, y, -.089), (x, y, -.081)], .0055, "ink", 8)
        m.tube([(x, y, -.083), (x, y, -.076)], .0085, "ink", 12)
        m.tube([(x, y, -.080), (x, y, -.078)], .0093, "wire", 12, kind=0)
        m.tube([(x, y, -.076), (x, y, -.071)], .0035, "rubber", 8)
    else:
        m.tube([(x, y, -.089), (x, y, -.071)], .006, "ink", 6)
    end = x + spread
    # Consume one bay draw as before. Shape fitting must not move later sockets or labels.
    route = rng.choices(("coil", "front", "arc", "rear"), weights=(16, 30, 33, 21))[0]
    local = Random(f"{m.part.name}:{x:.6f}")
    reverse = x - bay > .135 and local.random() < .5  # Clear the shutoff valve at the start of a bay.
    path = _hose_path(abs(spread) * 1000, route, local, reverse)
    path[:, 0] *= np.sign(spread)
    if lod:
        path = path[np.rint(np.linspace(0, len(path) - 1, 12 if lod == 1 else 7)).astype(int)]
    m.tube((x, 0, 0) + path * .001, .0021, "rubber", (7, 5, 4)[lod], caps=False)
    m.tube([(end, .088, -.051), (end, .112, -.051)], .0037, "ink", 8 if not lod else 5)
    if not lod:
        m.tube([(end, .091, -.051), (end, .097, -.051)], .0048, "rubber", 8)
        m.tube([(end, .104, -.051), (end, .112, -.051)], .0075, "duct", 10)
    return end


def _plug(m, x, inward, y, z, radius, sides, dark):
    """Recess the moulded plug and roll its shoulder into the hose jacket."""
    # Depth into the tube and radius as fractions of the outside radius.
    profile = np.array([[.08, .59], [.08, .63], [.035, .67], [0, .715], [0, .79], [.027, .89],
                        [.08, .95], [.15, .99], [.22, 1], [.46, 1], [.55, .96], [.64, 1]])
    axis = np.array([inward, 0, 0])
    angle = np.linspace(0, tau, sides + 1)
    radial = np.column_stack((np.zeros_like(angle), np.cos(angle), np.sin(angle)))[:, None]
    d, r = profile.T[..., None]
    p = (x, y, z) + radius * (radial * r + axis * d)
    dd, dr = np.gradient(profile, axis=0).T[..., None]
    normals = _unit(radial * dd - axis * dr)
    uv = np.stack(np.meshgrid(angle / tau, np.linspace(0, 1, len(profile)), indexing="ij"), axis=2)
    indices = _grid(*p.shape[:2]).reshape(-1, 3)[:, ::inward]
    m.add(p, normals, uv, "ink" if dark else "offwhite", indices)
    fan = np.array([(0, j, j + 1) for j in range(1, sides - 1)])
    m.add(p[:-1, 0], -axis, .5 + .5 * radial[:-1, 0, 1:], "rubber" if dark else "tray", fan[:, ::-inward])
    if dark:
        m.tube([(x, y, z), (x + inward * radius * .1, y, z)], .38 * radius, "wire", 6)
    return x + inward * radius * profile[-1, 0]


def _end_plate(m, cut, inward, depth):
    """Fasten the folded tray end under the moulded stiffeners of each terminal tub."""
    a, b = sorted((cut + inward * .003, cut + inward * .008))
    _channel(m, a, b, depth / 2, -.118, depth - .028, .028, "carton6", .003, .0013)
    for y in (.038, .147, depth - .147, depth - .038):
        end = cut + inward * .003
        m.tube([(end, y, -.117), (end - inward * .0007, y, -.117)], .005, "metal", 12)
        m.tube([(end - inward * .0007, y, -.117), (cut, y, -.117)], .0034, "wire", 6)
    # Follow the same wall draft as the tub. Ease the rib into the wall at each end.
    s, t = np.meshgrid(np.linspace(-1, 1, 7), [0., .04, .13, .9, .98, 1.], indexing="ij")
    z = -.094 + .080 * t
    width = .004 + .002 * t
    protrusion = .0035 * (1 - s**2)**2 * np.clip(10 * np.minimum(t, 1 - t), 0, 1)
    x = cut + inward * (.0121 - (z + .012) * .009 / .085 - protrusion)
    for y in (.144, .212, depth - .17, depth - .105):
        rib = np.stack((x, y + width * s, z), axis=2)
        normals = -inward * _unit(np.cross(*np.gradient(rib, axis=(0, 1))))
        m.add(rib, normals, np.stack((.5 + s * .06, 1 - t), axis=2), "offwhite",
              _grid(*s.shape).reshape(-1, 3)[:, ::-inward])


def _splice(m, at):
    """Lap a PVC socket over the support. Keep its crown flush below the fruit stems."""
    # Millimetres along the pipe and from its centre. The two ends seat on the 44 mm tube.
    section = [(-22, 21.88), (-21, 23.8), (-18, 23.8), (-17, 23.55),
               (-7.5, 23.55), (-7, 24.25), (13.5, 24.25), (14.7, 21.88)]
    theta = np.arange(25)[:, None] * (tau / 24)
    x, r = .001 * np.asarray(section).T
    radius = .022 + (r - .022) * np.clip((1 - np.cos(theta)) * 1.6, 0, 1)
    xyz = np.stack((np.broadcast_to(at + x, radius.shape), .082 - radius * np.sin(theta),
                    -.022 + radius * np.cos(theta)), axis=2)
    dx = np.gradient(x)
    normal = _unit(np.stack((-np.gradient(radius, axis=1), -dx * np.sin(theta), dx * np.cos(theta)), axis=2))
    uv = np.stack(np.meshgrid(.37 + x / .138, np.linspace(0, 1, len(theta))), axis=2)
    for a, b, tile in ((0, 3, "tray"), (3, 4, "duct"), (4, 7, "tray")):
        strip = np.s_[:, a:b + 1]
        m.add(xyz[strip], normal[strip], uv[strip], tile, _grid(len(theta), b - a + 1))


def _bed(m, a, b, depth, roots, rng, ends):
    """Join tubs, feed, drip loops and rear drain to a folded steel frame."""
    x, w = (a + b) / 2, b - a
    back = depth - .066
    start = a + .007 if ends[0] else a
    stop = b - .007 if ends[1] else b
    for cut, inward, exposed in ((a, 1, ends[0]), (b, -1, ends[1])):
        if exposed:
            _end_plate(m, cut, inward, depth)
            if (round(2 * m.z) + (inward > 0) + (m.sign > 0)) % 3:
                _sticker(m, .327, .084, .044, -.053, end=(cut, inward))
    # Stamped ribs stiffen the tray between the lighting modules. The bracket feet
    # reach the bottom skin at -124.5 mm without hiding the clips in a solid slab.
    m.box(((start + stop) / 2, depth / 2, -.1225), (stop - start, depth - .034, .004), "tray")
    m.box(((start + stop) / 2, depth / 2 + .023, -.109), (stop - start, depth - .136, .024), "patina")
    rib = [(-14, 0), (-9, -4), (-6, -5), (6, -5), (9, -4), (14, 0)]
    for dy in (.116, .354, depth - .074):
        _fold(m, start, stop, (dy, -.124), rib, "tray")
    for dy in (.095, depth - .045):
        _channel(m, start, stop, dy, -.096, .007, .026, "tray", .0014, .0007)
    # The upper return sits 104 mm below the lip, clear of the lowest ripe fruit.
    # Both flanges turn back over the tray. Shallow pressed lines run the length of its web.
    flange = [(22, -104), (9, -104), (6, -105), (5.5, -107), (5.5, -109), (6.5, -110),
              (5.5, -111), (5.5, -121), (6.5, -122), (5.5, -123), (5.5, -126), (8, -128),
              (43, -128), (43, -126), (40, -124), (17, -124), (14, -126), (9, -126),
              (8, -124), (8, -106), (43, -106),
              (43, -104), (22, -104)]
    _fold(m, start, stop, (0, 0), flange, "shutter", pitch=.22)
    for cut, sign, exposed in ((start, -1, ends[0]), (stop, 1, ends[1])):
        if exposed:
            cap = [(cut, .006, -.126), (cut, .017, -.126), (cut, .017, -.105), (cut, .006, -.105)]
            m.quad(cap[::sign], "carton6")
    m.box((x, depth - .013, -.114), (w, .026, .028), "tray")
    # White fruit support and black irrigation main. Clip bands fix the pipe to the tray.
    for y, z, r, tile, n in ((.082, -.022, .022, "board", 24), (.063, -.089, .008, "rubber", 14)):
        first = _plug(m, a, 1, y, z, r, n, tile == "rubber") if ends[0] else a
        last = _plug(m, b, -1, y, z, r, n, tile == "rubber") if ends[1] else b
        for low, high in pairwise(np.linspace(first, last, round(w / .333) + 1)):
            m.tube([(low, y, z), (high, y, z)], r, tile, n, caps=False)
        for anchor in (a + .026, b - .026):
            m.tube([(anchor - .006, y, z - .0014), (anchor + .006, y, z - .0014)], r + .0014, "patina", n)
            m.box((anchor, (y + .113) / 2, z - .004), (.011, .113 - y, .010), "metal")
    # Fit each seam in the widest nearby root gap. A fixed half-metre seam can bisect a crown.
    seams = [a]
    for seam in np.linspace(a, b, round(w / .5) + 1)[1:-1]:
        candidates = seam + np.linspace(-.045, .045, 19)
        if len(roots):
            distance = np.abs(candidates[:, None] - roots[:, 0]).min(axis=1)
            seam = candidates[np.argmax(distance - .23 * np.abs(candidates - seam))]
        seams.append(seam)
    seams.append(b)
    for at in seams[2:-1:4]:
        _splice(m, at)
    # A single saddle bridges two adjacent shells. Its strap stays below the crop lip.
    for at in seams[1:-1:2]:
        m.tube([(at - .006, .082, -.0233), (at + .006, .082, -.0233)], .0233, "tray", 18)
        m.box((at, .105, -.034), (.040, .030, .008), "tray")
    for left, right in pairwise(seams):
        mid = (left + right) / 2
        local = roots[(roots[:, 0] >= left) & (roots[:, 0] < right)]
        _pot(m, left, right, back, local, rng)
        label = mid + rng.uniform(-.15, .15) if rng.random() < .48 else None
        ports = []
        for j in (-1, 1):
            # Keep the first barb clear of the butterfly, and both ports on their own half of the tub.
            offset = rng.uniform(.126, .165)
            if j < 0:
                offset = min(offset, mid - a - .103)
            spread = rng.uniform(.068, min(.146, offset - .021))
            ports.append(_dripper(m, mid + j * offset, -j * spread, rng, a))
        # Space forms along the row without consuming another draw from the fittings' RNG.
        gap = mid - m.last_label
        if label is None and gap > .94 and (gap > 1.27 or mid % 1 < .5):
            label = mid - .103 if mid % 1 < .5 else mid + .103
        if label is not None and gap > .59:
            _label(m, left, right, ports, label)
        # Bent nylon saddle clips onto the return and locks over the feed main.
        saddle = [(36, -103.3), (44, -103.3), (50, -98), (58, -95), (64, -97),
                  (64, -101), (58, -99), (53, -101), (45, -107), (36, -107)]
        _fold(m, mid - .004, mid + .004, (0, 0), [saddle[0], *saddle[::-1]], "tray", pitch=.08)
        for end, sign in ((mid - .004, 1), (mid + .004, -1)):
            cheek = np.column_stack((np.full(len(saddle), end), .001 * np.asarray(saddle)))
            strips = np.array([[i, i + 1, 8 - i, 9 - i] for i in range(4)])
            m.quad(cheek[strips[:, ::sign]], "tray")
        m.box((mid, .055, -.093), (.009, .006, .008), "tray")
        m.tube([(mid - .003, .063, -.089), (mid + .003, .063, -.089)], .009, "offwhite", 14)
        if rng.random() < .65:
            m.box((mid, .005, -.113), (.019, .0018, .018), "carton7" if rng.random() < .16 else "shell")
            _bolt(m, mid, .0041, -.115)
    # Drain gutter connects to the riser at each upright. Keep the main clear of the diffuser.
    m.tube([(a, depth - .042, -.111), (b, depth - .042, -.111)], .014, "duct", 14)
    for anchor in (a + .029, b - .029):
        m.tube([(anchor, depth - .042, -.111), (anchor, depth - .085, -.111)], .012, "tray", 10)
    # Hand shutoff at the start of a bay with a red two-wing butterfly on its stem.
    m.tube([(a + .062, .063, -.089), (a + .089, .063, -.089)], .010, "ink", 10)
    m.tube([(a + .075, .063, -.089), (a + .075, .063, -.070)], .004, "metal")
    _channel(m, a + .063, a + .087, .063, -.069, .006, .009, "pipe")
    m.tube([(a + .075, .063, -.071), (a + .075, .063, -.063)], .0042, "pipe", 10)
    m.tube([(a + .075, .063, -.063), (a + .075, .063, -.062)], .002, "metal", 6)


def _slot_row(m, x, lo, hi, tile, scuff, row, mirror):
    """Punch a pair of tapered hooks in one continuous paint island. Fold both cut edges."""
    # Each horizontal slice spans one slot between inner and outer limits (mm).
    limits = np.array([[10, 12, 14], [11, 11, 15], [18, 11, 15], [21, 7, 15],
                       [28, 7, 15], [30, 9, 13]]) * .001
    # Chipping widens the rolled margin around the actual punch. Never stamp a
    # rectangular patch of corrosion over the intact face of the post.
    rolled = limits.copy()
    amount = .00036 + abs(scuff) * np.array([.0008, .0018, .0006, .0021, .0017, .0003])
    rolled[:, 1] -= amount
    rolled[:, 2] += amount
    rolled[0, 0] -= amount[0]
    rolled[-1, 0] += amount[-1]
    z, inner, outer = rolled.T
    pairs = np.array([[-.020, .020], [-.020, .020]])
    bottom = np.column_stack((pairs, [0, z[0]]))
    top = np.column_stack((pairs, [z[-1], hi - lo]))
    left = np.column_stack((np.full(len(z), -.020), -outer, z))
    middle = np.column_stack((-inner, inner, z))
    right = np.column_stack((outer, np.full(len(z), .020), z))
    faces = []
    for band in (bottom, left, middle, right, top):
        lines = band[:, [0, 2, 1, 2]].reshape(-1, 2, 2)
        faces.append(np.concatenate((lines[:-1], lines[1:, ::-1]), axis=1))
    plane = np.concatenate(faces)
    # The zinc texture is registered to both pairs of punches in an 80 x 100 mm stamp.
    uv = plane * [12.5 * mirror, -10] + [.5, 1 - .5 * (row % 2)]
    points = np.zeros((*plane.shape[:-1], 3))
    points[..., ::2] = plane
    m.quad(points + (x, .001, lo), tile, kind=1, uv=uv)
    # The pressed reveal is visible through the slots from an oblique inspection view.
    def contour(band, depth):
        outline = np.vstack((band[:, [2, 0]], band[::-1, [1, 0]]))
        p = np.empty((2, len(outline), 3))
        p[..., ::2] = (outline, outline[::-1] * [-1, 1])
        p[..., 1] = depth
        return p

    front, pressed = contour(rolled, 0), contour(limits, .00045)
    back = pressed * (.94, 1., .93) + (0, .00185, .0014)
    walls = np.stack((pressed, np.roll(pressed, -1, 1), np.roll(back, -1, 1), back), axis=2)
    m.quad(walls + (x, .001, lo), "carton4" if scuff else "duct")
    rim = np.stack((front, np.roll(front, -1, 1), np.roll(pressed, -1, 1), pressed), axis=2)
    for side, strip in zip((1, -1), rim):
        finish = "carton4" if scuff * side > .75 else "carton7" if scuff else "metal"
        uv = strip[..., ::2] * [43 * side, -37] + [.04, 1.22]
        m.quad(strip + (x, .001, lo), finish, uv=uv)


def _post_flanks(m, x, h):
    """Return the edges of the punched web around two pressed longitudinal stiffeners."""
    p = .001 * np.array([(20, 1), (22, 2), (22, 13), (20, 16), (20, 19),
                         (22, 22), (22, 41), (19, 44), (12, 44)])
    levels = np.linspace(0, h, round(h / .1) + 1)
    xyz = np.empty((len(levels) - 1, len(p) - 1, 4, 3))
    xyz[..., :2] = np.stack((p[:-1], p[1:], p[1:], p[:-1]), axis=1)
    xyz[..., 2] = np.stack((levels[:-1], levels[:-1], levels[1:], levels[1:]), axis=1)[:, None]
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))] / .080
    uv = np.empty((*xyz.shape[:-1], 2))
    uv[..., 0] = np.stack((arc[:-1], arc[1:], arc[1:], arc[:-1]), axis=1)
    uv[..., 1] = [1, 1, 0, 0]
    uv[1::2, ..., 1] = 1 - uv[1::2, ..., 1]
    for side in (-1, 1):
        points = (x, 0, 0) + xyz[:, :, ::side] * [side, 1, 1]
        m.quad(points, "panel", kind=1, uv=uv[:, :, ::side].reshape(-1, 4, 2))
        uv[..., 0] = 1 - uv[..., 0]


def _cleat(m, x, z, side):
    """Bridge the offset from post to rail, with a turned hook in the next slot up."""
    p = .001 * np.array([(9, .7), (19, .7), (25, 4), (54, 4), (54, 7)])
    strip = np.empty((len(p) - 1, 4, 3))
    strip[..., :2] = (x, 0) + np.stack((p[:-1], p[1:], p[1:], p[:-1]), axis=1) * [side, 1]
    strip[..., 2] = z + np.array([-.126, -.126, -.106, -.106])
    m.quad(strip[:, ::side], "metal")
    m.box((x + side * .011, .004, z - .104), (.005, .007, .012), "metal")
    _bolt(m, x + side * .038, .004, z - .116)


def _post(m, crop, rng):
    """Folded uprights with punched slots, cleats, a drain and a strapped cable run."""
    x = float(m.part.center[0])
    h = float(m.part.center[2]) * 2
    depth = crop["rack_depth_m"]
    _post_flanks(m, x, h)
    m.box((x, .0426, h / 2), (.038, .002, h), "wire")
    m.box((x, .022, .007), (.044, .044, .014), "metal")
    m.box((x, depth - .019, h / 2), (.034, .035, h), "patina")
    # Run the return into a floor drain and give each service its own strain relief.
    top = crop["first_lip_m"] + (crop["levels"] - 1) * crop["pitch_m"]
    m.tube([(x, depth - .055, .008), (x, depth - .055, top - .088)], .015, "duct", 12)
    m.tube([(x, depth - .055, 0), (x, depth - .055, .022)], .026, "metal", 16)
    m.tube([(x - .009, .053, .022), (x - .009, .053, top - .089)], .007, "rubber", 10)
    m.tube([(x - .009, .053, 0), (x - .009, .053, .026)], .012, "duct", 10)
    m.box((x + .011, .056, .053), (.020, .027, .040), "duct")
    m.tube([(x + .011, .049, .071), (x + .011, .049, .082)], .006, "ink", 10)
    m.tube([(x + .011, .049, .081), (x + .011, .049, h - .012)], .004, "rubber", 10)
    m.box((x + .018, .051, h - .012), (.022, .012, .014), "ink")
    wear = rng.uniform(.32, h - .35)
    # Two real keyhole cut-outs per row. Dark inner surface is 40 mm behind the apertures.
    for row, (lo, hi) in enumerate(pairwise(np.r_[np.arange(.014, h, .05), h])):
        if row % 2 == 0:
            # Mirror whole stamps only, keeping the wear aligned to the slots.
            mirror = rng.choice((-1, 1))
            oxidized = .65 if crop["site"] == "jiande" else .22
            finish = "enamel" if rng.random() < oxidized else "post"
        chipped = abs(lo - wear) < .078 or lo < .115 or rng.random() < .045
        scuff = rng.choice((-1, 1)) * rng.uniform(.55, 1.) if chipped else 0
        _slot_row(m, x, lo, hi, finish, scuff, row, mirror)
    for row in range(crop["levels"]):
        z = crop["first_lip_m"] + row * crop["pitch_m"]
        m.box((x, depth / 2, z - .116), (.036, depth - .049, .024), "duct")
        for s in (-1, 1):
            _cleat(m, x, z, s)
        m.tube([(x - .009, .056, z - .094), (x - .009, .056, z - .074)], .010, "ink", 10)
        m.box((x, .051, z + .166), (.035, .021, .004), "offwhite")
        m.tube([(x, depth - .055, z - .115), (x, depth - .055, z - .088)], .018, "tray", 12)
        if row:
            m.box((x + .018, .051, z - .125), (.022, .012, .014), "ink")


def _vent(m, x, y, z):
    """A recessed axial extractor with pitched blades, retaining ring and wire grille."""
    m.box((x, y, z + .038), (.44, .44, .050), "duct")
    m.tube([(x, y, z + .011), (x, y, z + .013)], .184, "inlet", 48)
    m.tube([(x, y, z - .016), (x, y, z + .011)], .043, "fan", 32, kind=0)
    for dx in (-.194, .194):
        for dy in (-.194, .194):
            m.tube([(x + dx, y + dy, z + .009), (x + dx, y + dy, z + .013)], .006, "metal", 6)
    # Roll the sheet-metal cowl down to the depth of the rotor.
    angle = np.linspace(0, tau, 49)
    radial = np.column_stack((np.cos(angle), np.sin(angle), np.zeros_like(angle)))
    profile = ((.181, .012), (.181, -.008), (.183, -.012), (.189, -.012), (.194, -.007), (.194, .014))
    uv = np.stack(np.meshgrid(angle / tau, [0., 1.], indexing="ij"), axis=2)
    for (r0, h0), (r1, h1) in pairwise(profile):
        strip = np.stack((radial * r0 + (x, y, z + h0), radial * r1 + (x, y, z + h1)), axis=1)
        normal = _unit(radial * (h1 - h0) + (0, 0, r0 - r1))
        m.add(strip, normal[:, None], uv, "duct", _grid(*strip.shape[:2]))
    u, v = np.meshgrid(np.linspace(0, 1, 10), np.linspace(-1, 1, 5))
    radius = .036 + u * .134
    pitch = .44 * u**2 + v * (.26 - .12 * u)
    height = z + .008 * v + .0028 * (1 - v**2)
    for angle in np.arange(7) * (tau / 7):
        blade = np.stack((x + radius * np.cos(angle + pitch), y + radius * np.sin(angle + pitch), height), axis=2)
        normal = _unit(np.cross(*np.gradient(blade, axis=(0, 1))))
        m.add(blade, normal, np.stack((u, .5 + v * .5), axis=2), "fan", _grid(*u.shape), kind=0)
    for r in (.075, .126, .177, .194):
        circle = [(x + r * cos(t), y + r * sin(t), z - .021) for t in np.arange(40) * tau / 40]
        m.tube(circle + circle[:1], .004 if r == .194 else .0016, "metal", 6, caps=False)
    for angle in np.arange(4) * pi / 2:
        u, v = cos(angle), sin(angle)
        m.tube([(x + .036 * u, y + .036 * v, z - .013), (x + .049 * u, y + .049 * v, z - .020),
                (x + .194 * u, y + .194 * v, z - .021),
                (x + .201 * u, y + .201 * v, z + .018)], .0028, "metal", 7, caps=False)


def _sleeve(m, x, y, inward):
    """Seal an 86 mm air duct at the inner face of the 40 mm plenum return."""
    m.box((x + inward * .002, y, .160), (.006, .118, .118), "shutter")
    m.tube([(x + inward * .004, y, .160), (x + inward * .038, y, .160)], .049, "duct", 20)
    m.tube([(x + inward * .029, y, .160), (x + inward * .041, y, .160)], .051, "metal", 20)
    for dy in (-.047, .047):
        for z in (.113, .207):
            m.tube([(x + inward * .004, y + dy, z), (x + inward * .008, y + dy, z)], .0035, "metal", 6)


def _ceiling(m, bounds, sample):
    """Seal the plenum over the four walls. Populate fixtures only inside the current section."""
    left, right, radius = bounds
    span = SAMPLE if sample else (left, right)
    for sign in (-1, 1):
        # The wall skin sits 15 mm behind its ribs. Seat the cap on the skin too.
        m.box(((left + right) / 2, sign * (radius - .010), .113), (right - left, .060, .226), "duct")
    ends = SAMPLE_ENDS if sample else (left + .020, right - .020)
    # The sample doors are set back beyond the racks. Continue both ducts to
    # the wall sleeves, keeping the existing fan and lighting grid independent.
    for x, inward in zip(ends, (1, -1)):
        m.box((x, 0, .113), (.04, 2 * radius - .08, .226), "offwhite")
        for dy in (-.57, .57):
            _sleeve(m, x + inward * .020, dy, inward)
    duct_start, duct_end = ends[0] + .055, ends[1] - .055
    for a, b in pairwise(np.linspace(left, right, round((right - left) / 3) + 1)):
        x = (a + b) / 2
        m.box((x, 0, .283), (b - a, 2 * radius, .114), "roof")
        if max(a, duct_start) < min(b, duct_end):
            for dy in (-.57, .57):
                m.tube([(max(a, duct_start), dy, .160), (min(b, duct_end), dy, .160)],
                       .043, "duct", 16, caps=False)
                if b < duct_end:
                    m.tube([(b - .010, dy, .160), (b + .010, dy, .160)], .045, "duct", 16)
        if not span[0] <= x + .75 <= span[1]:
            continue
        m.box((x, 0, .143), (.083, 2 * radius, .169), "duct")
        _vent(m, x - .264, 0, .165)
        for dy in (-.57, .57):
            m.tube([(x - .16, dy, .160), (x - .14, dy, .160)], .046, "metal", 16)
            m.tube([(x - .15, dy, .203), (x - .15, dy, .228)], .005, "metal")
        _ceiling_light(m, x + .75, .15, .035, 1.220)
        for dx in (-.3782, .3782):
            m.box((x + .75 + dx, .15, .142), (.012, .025, .171), "metal")


def industrial_meshes(hall, crop, *, sample=False):
    """Return replacement Rig meshes by part name, plus downstream-facing ENU lights."""
    edge = crop["aisle_width_m"] / 2
    depth = crop["rack_depth_m"]
    left, length = crop["start_x_m"], crop["length_m"]
    cuts = np.linspace(left, left + length, crop["bays"] + 1)
    if sample:
        cuts = np.unique(cuts.clip(*SAMPLE))
    spans = list(pairwise(cuts.tolist()))
    roots = {}
    for part in hall.parts:
        if part.count:
            _, side, level, _ = part.name.split("-")
            points = roots.setdefault((side, level), [])
            points.extend((r[0], abs(r[1]) - edge) for kind, r, *_ in hall.organs[part.begin:part.begin + part.count]
                          if kind != "fruit")
    meshes, lights = {}, []
    for part in hall.parts:
        if part.count:
            continue
        name = part.name
        kind, *suffix = name.split("-")
        rng = Random(f'{crop["seed"]}:{name}')
        if name == "roof":
            xyz = hall.meshes[part.mesh][0][:, :3] + part.center
            m = _Assembly(part, 0, float(xyz[:, 2].min()))
            bounds = float(xyz[:, 0].min()), float(xyz[:, 0].max()), float(xyz[:, 1].max())
            _ceiling(m, bounds, sample)
        elif kind == "post" and cuts[0] <= part.center[0] <= cuts[-1]:
            m = _Assembly(part, edge, 0.)
            _post(m, crop, rng)
        elif kind in ("bed", "lights"):
            side = suffix[0]
            shelf = kind == "bed"
            row = int(suffix[1]) if shelf else crop["levels"]
            top = crop["first_lip_m"] + row * crop["pitch_m"]
            m = _Assembly(part, edge, top)
            row_roots = np.unique(np.asarray(roots.get((side, str(row)), [])).reshape(-1, 2), axis=0)
            for a, b in spans:
                if shelf:
                    ends = (a == cuts[0], b == cuts[-1])
                    _bed(m, a, b, depth, row_roots, Random(f'{crop["seed"]}:{name}:{a}'), ends)
                else:
                    m.box(((a + b) / 2, depth / 2, -.04), (b - a, depth, .010), "duct")
                if row > 0:
                    group = row - 1 + (0 if side == "north" else 6)
                    _lamp_bank(m, a, b, -.1245 if shelf else -.045, group)
        else:
            continue
        meshes[name] = m.finish()
        lights.extend(m.lights)
    return meshes, lights
