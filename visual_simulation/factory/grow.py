"""Blender mesh recipes for synthetic vertical farming equipment and strawberry plants.

The two walls use separate linked meshes for repeated modules. Plant segments are
fitted to the same world-space bounds used by the simulator's ray and sweep tests.
"""

import random
from math import cos, pi, sin

from mathutils import Vector

X, Y, Z = (Vector(v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))


def _leaf(mesh, root, angle, length, slope, tile, rng, *, coarse=False):
    """Fold and curl both sides along a raised central vein and indent the margins."""
    u = X * cos(angle) + Y * sin(angle)
    v = Z.cross(u)
    bend, curl = rng.uniform(0.2, 0.52), rng.uniform(-0.19, 0.19)
    width = rng.uniform(0.36, 0.52)
    steps = 4 if coarse else 12
    prev = None
    for i in range(steps + 1):
        f = i / steps
        mid = root + length * (u * f + Z * (slope * f + bend * f * (1 - f)) + v * (curl * f * f))
        radius = length * width * max(0.034, sin(pi * f) ** 0.56) * (0.82 if i % 2 == 0 else 1.0)
        p = [mid + radius * (v * sign + Z * (0.21 + 0.11 * sin(f * 2 * pi))) for sign in (-1, 1)]
        if prev:
            a, b = 1 - (i - 1) / steps, 1 - f
            mesh.quad((prev[0], p[0], mid, prev[1]), tile, ((0, a), (0, b), (0.5, b), (0.5, a)))
            mesh.quad((prev[1], mid, p[1], prev[2]), tile, ((0.5, a), (0.5, b), (1, b), (1, a)))
        prev = p[0], mid, p[1]


def _stem(mesh, start, end, radius=0.0018):
    """Two intersecting ribbons stay visible from either side with few triangles."""
    axis = (end - start).normalized()
    edge = axis.orthogonal().normalized() * radius
    for offset in (edge, axis.cross(edge)):
        mesh.quad((start - offset, end - offset, end + offset, start + offset), "stalk")


def _berry(mesh, crown, radius, color, rng):
    """Taper a seeded surface from its shoulders to a rounded tip under a green calyx."""
    lean = X * rng.uniform(-0.28, 0.28) + Y * rng.uniform(-0.24, 0.24)
    count = 9
    profile = ((0, 0.19), (0.09, 0.76), (0.29, 1.0), (0.49, 0.87), (0.73, 0.59), (0.92, 0.32), (1.0, 0.055))
    previous, start = None, 0.0
    height = radius * rng.uniform(2.15, 2.75)
    for f, width in profile:
        mid = crown + (lean - Z) * (height * f)
        ring = [
            mid + (X * cos(2 * pi * i / count) + Y * sin(2 * pi * i / count)) * (radius * width)
            for i in range(count)
        ]
        if previous:
            for j, point in enumerate(ring):
                a, b = j / count, (j + 1) / count
                k = (j + 1) % count
                mesh.quad(
                    (previous[j], point, ring[k], previous[k]), color, ((a, start), (a, f), (b, f), (b, start))
                )
        previous, start = ring, f
    for i in range(5):
        angle = 2 * pi * i / 5
        u = X * cos(angle) + Y * sin(angle)
        v = Z.cross(u)
        mesh.quad(
            (
                crown + Z * 0.003,
                crown + (u * 0.62 - v * 0.27) * radius,
                crown + (u * 1.15 - Z * 0.34) * radius,
                crown + (u * 0.62 + v * 0.27) * radius,
            ),
            "foliar1",
        )


def _blossom(mesh, center, side):
    """A tilted five-petal flower faces the open aisle."""
    normal = (-side * Y + 0.62 * Z).normalized()
    up = normal.cross(X)
    for i in range(5):
        angle = i * 2 * pi / 5
        u = X * cos(angle) + up * sin(angle)
        v = normal.cross(u)
        mesh.quad(
            (
                center,
                center + u * 0.009 - v * 0.006,
                center + u * 0.015 + normal * 0.003,
                center + u * 0.009 + v * 0.006,
            ),
            "petal",
        )
    mesh.tube(center, center + normal * 0.004, 0.0043, "bud", 6)


def foliage(mesh, box, options):
    """Build berry clusters and compound blades in a staggered two-row plant bed."""
    side = 1 if box["center"][1] > 0 else -1
    rng = random.Random(f"{options['seed']}:{side}:{box['variant']}")
    length = box["size"][0]
    plants = max(3, round(length / 0.235))
    for i in range(plants):
        x = length * ((i + 0.5) / plants - 0.5) + rng.uniform(-0.018, 0.018)
        base = X * x + side * Y * 0.10
        # A low, fruit-bearing outer row and a second row receiving the grow lights.
        for shoot in range(6):
            angle = -side * pi * 0.5 + (shoot % 3 - 1) * 1.18 + rng.uniform(-0.31, 0.31)
            near = shoot < 3
            height = rng.uniform(0.026, 0.144) if near else rng.uniform(0.095, 0.185)
            source = base if near else base + side * Y * 0.174
            junction = source + Z * height + (X * cos(angle) + Y * sin(angle)) * 0.085
            _stem(mesh, source, junction)
            for branch in (-1, 0, 1):
                tilt = rng.uniform(-0.72, 0.68)
                size = rng.uniform(0.115, 0.164) * (1 if not branch else 0.85)
                shade = rng.choice((0, 1, 2, 3)) if near else rng.choice((1, 3))
                _leaf(
                    mesh,
                    junction,
                    angle + branch * 1.24,
                    size,
                    tilt,
                    f"foliar{shade}",
                    rng,
                    coarse=not near or (branch != 0 and shoot != 1),
                )
        bend = base + Vector((rng.uniform(-0.05, 0.05), -0.248 * side, 0.048))
        _stem(mesh, base, bend)
        for fruit in range(rng.randint(2, 4)):
            offset = (fruit - 1) * 0.038
            crown = bend + Vector((offset, -side * rng.uniform(0.064, 0.077), -rng.uniform(0.017, 0.083)))
            _stem(mesh, bend, crown, 0.0012)
            stage = rng.choices(("ripe", "blush", "greenfruit"), weights=(0.53, 0.23, 0.24))[0]
            _berry(
                mesh,
                crown,
                rng.uniform(0.018, 0.025) if stage == "ripe" else rng.uniform(0.013, 0.021),
                stage,
                rng,
            )
        if rng.random() < 0.78:
            flower = base + Vector((-0.056, -0.263 * side, rng.uniform(0.057, 0.15)))
            _stem(mesh, base, flower)
            _blossom(mesh, flower, side)


def _strip(m, x, y, z, length, color):
    """Two parallel grow tubes and their aluminium clips."""
    m.block((x, y, z), (length, 0.064, 0.027), "metal")
    for offset in (-0.016, 0.016):
        m.block((x, y + offset, z - 0.013), (length * 0.985, 0.018, 0.017), color)


def trough(m, box, options):
    w, d, h = box["size"]
    sign = 1 if box["center"][1] > 0 else -1
    if box["kind"] == "trough":
        m.block((0, 0, 0.016), (w, d, 0.102), "tray", top="earth")
        for side in (-1, 1):
            m.block((0, side * (d / 2 - 0.017), h / 2 - 0.012), (w, 0.034, 0.024), "tray")
        m.block((0, 0, -0.035), (w, d, 0.034), "duct")
        m.tube(
            (-w / 2, -sign * (d / 2 - 0.086), -0.018),
            (w / 2, -sign * (d / 2 - 0.086), -0.018),
            0.049,
            "offwhite",
        )
    else:
        m.block((0, 0, 0.011), (w, d, 0.014), "metal")
    for i in range(box["bays"]):
        length = w / box["bays"]
        x = (i + 0.5) * length - w / 2
        for offset in (0.067, 0.23, d - 0.13):
            color = "grow" if options["site"] == "fuyang" and i % 5 == 2 else "lamp"
            _strip(m, x, sign * (offset - d / 2), -h / 2 + 0.022, length - 0.038, color)
        if box["kind"] == "trough":
            # Short loops of irrigation cable along the near side.
            for u in (-0.29, 0.03, 0.37):
                a = Vector((x + length * u, sign * (0.016 - d / 2), -0.02))
                b = a + X * 0.042 - Z * 0.05
                _stem(m, a, b, 0.003)
                _stem(m, b, a + X * 0.12, 0.003)


def post(m, box, options):
    w, d, h = box["size"]
    m.block((0, 0, 0), (w * 0.87, d * 0.82, h), "offwhite")
    m.block((0, 0, 0.015 - h / 2), (w, d, 0.03), "metal")
    for i in range(options["levels"]):
        z = options["first_lip_m"] + options["pitch_m"] * i - h / 2
        m.block((0, 0, z - 0.061), (w, d, 0.091), "tray")
        for dz in (0.011, 0.041):
            m.block((0, 0, z + dz), (0.011, d * 0.89, 0.018), "inlet")


def blower(m, box, options):
    """Circular turquoise air movers, front grilles and galvanized perimeter frames."""
    w, d, h = box["size"]
    for side in (-1, 1):
        m.block((0, side * (d / 2 - 0.021), 0), (w, 0.042, h), "metal")
    radius = min(0.181, d * 0.38)
    for i in range(options["levels"]):
        z = options["first_lip_m"] + options["pitch_m"] * i - h / 2 + 0.185
        m.block((0, 0, z - radius - 0.028), (w * 0.97, d, 0.045), "duct")
        for start, end, r, mat in (
            (-0.44, 0.47, radius, "icefan"),
            (-0.49, -0.43, radius * 0.85, "icefan"),
            (-0.51, -0.48, radius * 0.62, "offwhite"),
            (-0.522, -0.51, radius * 0.5, "inlet"),
        ):
            m.tube((start * w, 0, z), (end * w, 0, z), r, mat, 20)
        for j in range(-3, 4):
            m.block((-0.524 * w, 0, z + radius * 0.115 * j), (0.008, radius * 0.75, 0.006), "tray")


def rail(m, box):
    w, d, h = box["size"]
    m.block((0, 0, 0), (w, d, h), "metal", top="offwhite")
    if box["kind"] == "rail":
        for i in range(round(w * 2)):
            x = i / 2 - w / 2 + 0.135
            m.tube((x, 0, 0.015), (x, 0, 0.019), 0.009, "steel", 6)


def room(m, box):
    """Insulated clean-room panels, diffusers and overhead white strips."""
    w, d, h = box["size"]
    if box["kind"] == "ceiling":
        m.block((0, 0, h * 0.33), (w, d, h * 0.34), "duct")
        n = round(w / 3)
        for i in range(n):
            x = w * ((i + 0.5) / n - 0.5)
            m.block((x, 0, -0.015), (0.087, d, 0.057), "metal")
            m.block((x + 0.41, 0, 0.021), (0.54, 0.52, 0.03), "inlet")
            for j in range(7):
                m.block((x + 0.41, j * 0.062 - 0.186, -0.009), (0.47, 0.046, 0.052), "duct")
            _strip(m, x - 0.77, 0.15, -0.073, 1.24, "lamp")
            m.block((x + 0.42, 0.01, -0.084), (0.018, 0.021, 0.17), "pipe")
    elif w < d:
        m.block((0, 0, 0), (w * 0.67, d, h), "wall")
        m.block((0, 0, -0.32), (w * 0.98, 1.9, 2.6), "concrete")
        m.block((0, 0, -0.24), (w, 0.63, 0.96), "window")
    else:
        m.block((0, 0, 0), (w, d, h), "wall")


def equipment(m, box, options):
    """Generate a local-space prototype and tightly fit it to its measured proxy."""
    kind = box["kind"]
    if kind in ("rail", "return"):
        rail(m, box)
    elif kind in ("wall", "ceiling"):
        room(m, box)
    else:
        {"trough": trough, "light": trough, "post": post, "blower": blower, "foliage": foliage}[kind](
            m, box, options
        )
    if kind == "foliage":
        side = 1 if box["center"][1] > 0 else -1
        # Limit berry overhang before fitting the whole canopy to the sampled clearance.
        for p in m.xyz:
            p.y = side * max(-0.241, side * p.y)
    mins = Vector([min(p[i] for p in m.xyz) for i in range(3)])
    maxs = Vector([max(p[i] for p in m.xyz) for i in range(3)])
    center = (mins + maxs) / 2
    scale = [box["size"][i] / (maxs[i] - mins[i]) for i in range(3)]
    m.xyz = [Vector([(p[i] - center[i]) * scale[i] for i in range(3)]) for p in m.xyz]


def guards(m, hub):
    """Rounded propeller guards, a dark sensor tower and red motor collars."""
    for sx in (-1, 1):
        for sy in (-1, 1):
            center = Vector((sx * hub, sy * hub, 0))
            m.tube(center + Z * 0.002, center + Z * 0.018, 0.025, "red", 12)
            for j in range(20):
                a, b = j * pi / 10, (j + 1) * pi / 10
                p = center + 0.133 * (X * cos(a) + Y * sin(a))
                q = center + 0.133 * (X * cos(b) + Y * sin(b))
                for z in (-0.012, 0.030):
                    m.bar(p + Z * z, q + Z * z, 0.004, "carbon")
                if j % 5 == 0:
                    m.block(p + Z * 0.009, (0.004, 0.004, 0.044), "ink")
                    m.bar(center - Z * 0.014, p - Z * 0.011, 0.004, "carbon")
    m.block((0, 0, 0.079), (0.104, 0.096, 0.025), "ink", top="battery")
    for i in range(12):
        m.block((-0.044 + i * 0.008, 0, 0.094), (0.005, 0.088, 0.007), "metal")
