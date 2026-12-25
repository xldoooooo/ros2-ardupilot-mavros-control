"""Blender mesh recipes for the synthetic vertical farming equipment.

One linked mesh per design. Dimensions are local ENU metres. Fibre supports,
irrigation lines, fixings and fans are visual detail inside the existing boxes.
"""

import random
from itertools import pairwise
from math import cos, sin, tau

from mathutils import Vector
from plants import foliage

X, Y, Z = (Vector(v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))


def _strip(m, x, y, z, length, color):
    """A backed strip with cooling fins, end clips, dual lamps and a recessed diffuser."""
    m.block((x, y, z + 0.004), (length, 0.065, 0.013), "metal")
    for offset in (-0.024, 0, 0.024):
        m.block((x, y + offset, z + 0.013), (length, 0.003, 0.007), "duct")
    for offset in (-0.016, 0.016):
        m.block((x, y + offset, z - 0.009), (length - 0.026, 0.022, 0.015), color)
    for s in (-1, 1):
        m.block((x + s * (length / 2 - 0.009), y, z), (0.018, 0.068, 0.033), "patina")


def _hose(m, points, radius, tile="supply"):
    for a, b in pairwise(points):
        m.tube(a, b, radius, tile, 6)


def trough(m, box, options):
    """Recess a nutrient tray and round feed pipe behind a steel support and drip loops."""
    w, d, h = box["size"]
    sign = 1 if box["center"][1] > 0 else -1
    bed = box["kind"] == "trough"
    front = -sign * d / 2
    if bed:
        # Set the tray itself back from the posts. Even a zero-intrusion
        # cluster needs room to hang between the pipe and the aisle edge.
        m.block((0, sign * 0.0475, 0.024), (w, d - 0.095, 0.086), "supply", top="earth")
        m.block((0, sign * 0.034, -0.026), (w, d - 0.068, 0.014), "tray")
        for offset in (0.095, d - 0.018):
            m.block((0, front + sign * offset, 0.032), (w, 0.035, 0.088), "tray")
        y = front + sign * 0.090
        m.tube((-w / 2, y, 0.052), (w / 2, y, 0.052), 0.024, "tray", 16)
        m.tube((-w / 2, y + sign * 0.03, -0.042), (w / 2, y + sign * 0.03, -0.042), 0.013, "duct")
        m.block((0, front + sign * 0.074, -0.011), (w, 0.01, 0.042), "patina")
        m.block((0, front + sign * 0.071, -0.028), (w, 0.006, 0.006), "metal")
    else:
        m.block((0, 0, 0.013), (w, d, 0.012), "metal")

    for i in range(box["bays"]):
        length = w / box["bays"]
        x = (i + 0.5) * length - w / 2
        for offset in (0.067, 0.23, d - 0.13):
            color = "grow" if options["site"] == "fuyang" else "lamp"
            _strip(m, x, front + sign * offset, -h / 2 + 0.0165, length - 0.038, color)
        if not bed:
            continue
        for offset in (0.052, d - 0.052):
            m.block((x - length / 2 + 0.015, front + sign * offset, -0.042), (0.029, 0.104, 0.024), "steel")
        m.block((x, front + sign * 0.069, 0.005), (0.044, 0.014, 0.012), "patina")
        m.tube((x, front + sign * 0.065, 0.005), (x, front + sign * 0.061, 0.005), 0.004, "metal", 6)
        x0 = x - length * 0.48
        point = Vector((x0, front + sign * 0.090, 0.052))
        m.tube(point - X * 0.012, point + X * 0.012, 0.026, "duct", 12)
        # Flexible drip loops and their fasteners. The long run remains inside the lip.
        rng = random.Random(f"{i}/{sign}")
        for u in (-0.34, -0.12, 0.06, 0.29):
            a = Vector((x + length * u, front + sign * 0.090, 0.066))
            b = a + X * rng.uniform(0.045, 0.093) - Y * sign * 0.034 - Z * 0.103
            c = b + X * rng.uniform(0.06, 0.12) + Y * sign * 0.019 + Z * 0.058
            _hose(m, (a, a + X * 0.023 - Y * sign * 0.028 - Z * 0.008, b, c), 0.0024)
            m.block(b, (0.012, 0.01, 0.012), "metal")
        start = Vector((x0, front + sign * 0.066, -h / 2 + 0.018))
        _hose(m, (start, start - X * 0.018 + Y * sign * 0.05, start + Y * sign * 0.158), 0.0035)
        # Exposed growing medium is rough even when looking lengthwise down a shelf.
        for _ in range(round(19 * length)):
            p = Vector(
                (x + rng.uniform(-0.48, 0.48) * length, front + sign * rng.uniform(0.13, d - 0.05), 0.066)
            )
            a = X * rng.uniform(0.004, 0.012)
            b = Y * rng.uniform(0.003, 0.009)
            c = p + Z * rng.uniform(0.003, 0.008)
            m.quad((p - a - b, p + a - b, c + a * 0.38, c - a * 0.25), "earth")
            m.quad((p + a + b, p - a + b, c - a * 0.25, c + a * 0.38), "earth")


def post(m, box, options):
    """Folded channel, gusset plates and paired hex heads at each shelf."""
    w, d, h = box["size"]
    s = 1 if box["center"][1] > 0 else -1
    face = -s * (d / 2 - 0.004)
    m.block((0, face, 0), (w, 0.003, h), "patina")
    for side in (-1, 1):
        m.block((side * (w / 2 - 0.002), s * 0.002, 0), (0.004, d - 0.004, h), "duct")
    m.block((0, 0, 0.015 - h / 2), (w, d, 0.03), "metal")
    for i in range(options["levels"]):
        z = options["first_lip_m"] + options["pitch_m"] * i - h / 2
        m.block((0, face, z - 0.061), (w, 0.005, 0.098), "patina")
        for dz in (-0.086, -0.032):
            a = Vector((0, face, z + dz))
            m.tube(a, a - Y * s * 0.004, 0.0052, "metal", 6)
        for j in range(5):
            m.block((0, face - s * 0.0015, z + 0.026 + j * 0.066), (0.007, 0.001, 0.014), "inlet")


def blower(m, box, options):
    """Open fan intake with concentric guard, hub, cradle, supply and return plumbing."""
    w, d, h = box["size"]
    for side in (-1, 1):
        y = side * (d / 2 - 0.032)
        for x in (-0.098, 0.098):
            m.block((x, y, 0.005), (0.034, 0.034, h - 0.01), "patina")
            m.block((x, y, 0.005 - h / 2), (0.069, 0.064, 0.010), "metal")
            m.tube((x - 0.025, y, -h / 2 + 0.008), (x - 0.025, y, -h / 2 + 0.015), 0.006, "steel", 6)
        m.block((0, y, h / 2 - 0.015), (w, 0.033, 0.03), "duct")
    radius = min(0.181, d * 0.38)
    for i in range(options["levels"]):
        z = options["first_lip_m"] + options["pitch_m"] * i - h / 2 + 0.185
        m.block((0, 0, z - radius - 0.028), (w * 0.97, d, 0.045), "duct")
        for start, end, r, mat in (
            (-0.07, 0.12, radius, "icefan"),
            (-0.077, -0.067, radius * 0.9, "inlet"),
            (-0.12, -0.07, radius * 0.24, "metal"),
            (-0.128, -0.12, radius * 0.26, "tray"),
        ):
            m.tube((start, 0, z), (end, 0, z), r, mat, 24)
        previous = None
        for j in range(25):
            radial = Y * cos(tau * j / 24) + Z * sin(tau * j / 24)
            p = Vector((-0.124, 0, z)) + radial * radius
            q = Vector((-0.074, 0, z)) + radial * radius
            if previous:
                m.quad((previous[0], p, q, previous[1]), "icefan")
                m.bar(previous[0], p, 0.011, "tray")
            if j % 4 == 0:
                m.tube((-0.12, 0, z), p, 0.003, "duct", 6)
            previous = p, q
        for j in range(-3, 4):
            m.block((-0.131, 0, z + radius * 0.049 * j), (0.005, radius * 0.31, 0.004), "inlet")
        # Inlet motor and water manifold behind the front assembly.
        m.block((0.05, 0, z - 0.025), (0.147, d * 0.7, 0.183), "supply")
        m.tube((0.056, d * 0.35, z), (0.056, d * 0.35, z + 0.181), 0.024, "metal")
    _hose(
        m,
        (
            (0.05, -d * 0.4, h / 2 - 0.021),
            (0.05, -d * 0.4, 0.095 - h / 2),
            (0.007, -d * 0.4, 0.071 - h / 2),
            (-0.012, -d * 0.4, 0.056 - h / 2),
            (-0.012, -d * 0.4, 0.024 - h / 2),
        ),
        0.019,
    )
    m.block((-0.012, -d * 0.4, 0.012 - h / 2), (0.055, 0.055, 0.024), "duct")


def rail(m, box):
    """Wear bands, recessed fasteners and an open section at each end of the rail."""
    w, d, h = box["size"]
    if box["kind"] == "return":
        # Recess the end rail inside the corner mitres.
        m.tube((0, -d / 2 + 0.021, 0), (0, d / 2 - 0.021, 0), h / 2, "patina", 16)
        for side in (-1, 1):
            m.tube((0, side * (d / 2 - 0.036), 0), (0, side * d / 2, 0), 0.021, "metal", 16)
        return
    m.block((0, 0, h / 2 - 0.003), (w, d - 0.006, 0.006), "metal", top="tray")
    for side in (-1, 1):
        m.block((0, side * (d / 2 - 0.002), -0.002), (w, 0.004, h - 0.004), "metal")
        m.block((0, side * (d / 2 - 0.006), h / 2 - 0.001), (w, 0.002, 0.002), "duct")
    for i in range(round(w * 2)):
        x = i / 2 - w / 2 + 0.135
        m.tube((x, 0, 0.015), (x, 0, 0.019), 0.0081, "duct", 12)
        m.tube((x, 0, 0.019), (x, 0, 0.02), 0.0054, "metal", 6)


def room(m, box):
    """Clean-room seams, glazing, distribution cabinet, sensors and overhead services."""
    w, d, h = box["size"]
    if box["kind"] == "ceiling":
        m.block((0, 0, h * 0.33), (w, d, h * 0.34), "duct")
        n = max(1, round(w / 3))
        for i in range(n):
            x = w * ((i + 0.5) / n - 0.5)
            m.block((x, 0, -0.015), (0.087, d, 0.057), "metal")
            m.block((x + 0.41, 0, 0.021), (0.54, 0.52, 0.03), "inlet")
            for j in range(7):
                m.block((x + 0.41, j * 0.062 - 0.186, -0.009), (0.47, 0.046, 0.052), "duct")
            _strip(m, x - 0.77, 0.15, -0.073, 1.24, "lamp")
            m.block((x + 0.42, 0.01, -0.084), (0.018, 0.021, 0.17), "pipe")
            for dy in (-0.57, 0.57):
                m.tube((x - 1.5, dy, 0.006), (x + 1.5, dy, 0.006), 0.045, "duct", 12)
                m.tube((x + 0.54, dy, 0.006), (x + 0.589, dy, 0.006), 0.049, "metal", 12)
    elif w < d:
        m.block((0, 0, 0), (w * 0.67, d, h), "wall")
        m.block((0, 0, -0.32), (w * 0.85, 1.9, 2.6), "concrete")
        for y in (-0.46, 0.46):
            m.block((0, y, -0.31), (w * 0.89, 0.905, 2.49), "tray")
            m.block((0, y, 0.04), (w * 0.91, 0.715, 0.853), "inlet")
            m.block((0, y, 0.04), (w * 0.93, 0.681, 0.819), "window")
            m.block((0, y * 0.28, -0.44), (w * 0.96, 0.084, 0.025), "metal")
        m.block((0, -1.31, 0.06), (w, 0.48, 0.64), "metal", front="danger")
        for y in (-1.44, -1.39, -1.34):
            m.tube((0, y, 0.33), (0, y, h / 2), 0.012, "wire")
        m.block((0, 1.15, -0.22), (w * 0.96, 0.135, 0.18), "inlet")
        m.block((0, 1.15, -0.211), (w, 0.084, 0.026), "ice")
    else:
        m.block((0, 0, 0), (w, d * 0.9, h), "wall")
        for i in range(round(w)):
            m.block((i + 0.5 - w / 2, 0, 0), (0.005, d, h), "duct")


def equipment(m, box, options):
    """Fit each assembly to its nominal static proxy without moving its origin."""
    kind = box["kind"]
    if kind == "foliage":
        foliage(m, box, options)
        return
    if kind in ("rail", "return"):
        rail(m, box)
    elif kind in ("wall", "ceiling"):
        room(m, box)
    else:
        {"trough": trough, "light": trough, "post": post, "blower": blower}[kind](m, box, options)
    mins = Vector([min(p[i] for p in m.xyz) for i in range(3)])
    maxs = Vector([max(p[i] for p in m.xyz) for i in range(3)])
    center = (mins + maxs) / 2
    scale = [box["size"][i] / (maxs[i] - mins[i]) for i in range(3)]
    m.xyz = [Vector([(p[i] - center[i]) * scale[i] for i in range(3)]) for p in m.xyz]
