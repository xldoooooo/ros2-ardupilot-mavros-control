"""Guarded inspection quad for Blender. Build one rigid frame and five moving parts.
All lengths are synthetic FLU metres. Optical centres and body envelopes follow YAML.
"""

import itertools
from math import cos, pi, radians, sin

from mathutils import Euler, Vector
from propeller import HEIGHT_M, MOTORS, RAIL_Z, RIM_FRACTION, TIP, guard_rails

X, Y, Z = (Vector(v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))


def _bolt(m, seat, axis=Z):
    """Socket-head fastener with a dark hexagonal recess."""
    m.tube(seat, seat + axis * 0.0016, 0.0024, "metal", 10)
    m.tube(seat + axis * 0.0016, seat + axis * 0.0017, 0.0012, "rubber", 6)


def _loom(m, points, radius, tile):
    """Sweep a cable along a cubic Bézier with parallel-transported sections."""
    a, b, c, d = points
    ring = None
    edge = (b - a).orthogonal().normalized()
    for i in range(11):
        t = i / 10
        s = 1 - t
        centre = a * s**3 + b * (3 * s * s * t) + c * (3 * s * t * t) + d * t**3
        tangent = ((b - a) * (s * s) + (c - b) * (2 * s * t) + (d - c) * (t * t)).normalized()
        across = tangent.cross(edge).normalized()
        edge = across.cross(tangent)
        nxt = [centre + radius * (edge * cos(j * pi / 4) + across * sin(j * pi / 4)) for j in range(8)]
        if ring:
            for k in range(8):
                m.quad((ring[k - 1], ring[k], nxt[k], nxt[k - 1]), tile)
        ring = nxt


def _lower_deck(m):
    """Layered carbon plates, flight and power boards, strapped pack and landing pads."""
    for z in (-0.012, 0.010):
        m.block((0, 0, z), (0.168, 0.108, 0.003), "carbon")
        m.block((0, 0, z), (0.25, 0.061, 0.0028), "carbon")
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = X * (0.077 * sx) + Y * (0.047 * sy)
            m.tube(p - Z * 0.011, p + Z * 0.01, 0.0028, "wire", 10)
            _bolt(m, p + Z * 0.0115)
            _bolt(m, p - Z * 0.0135, -Z)
            pad = X * (0.046 * sx) + Y * (0.03 * sy)
            m.tube(pad - Z * 0.091, pad - Z * 0.083, 0.008, "ink", 12)
            m.tube(pad - Z * 0.098, pad - Z * 0.091, 0.01, "rubber", 12)
    for x in (-0.026, 0.026):
        m.block((x, 0, -0.006), (0.044, 0.045, 0.002), "steel")
        m.block((x, 0, -0.002), (0.021, 0.024, 0.006), "ink")
        for i in range(5):
            m.block(
                (x - 0.015 + i * 0.0075, -0.019, -0.003),
                (0.005, 0.005, 0.004),
                "offwhite",
            )
    m.block((-0.007, 0, -0.021), (0.173, 0.087, 0.013), "carbon")
    m.block((-0.007, 0, -0.056), (0.166, 0.084, 0.057), "rubber")
    for s in (-1, 1):
        m.block((-0.007, s * 0.042, -0.055), (0.156, 0.003, 0.041), "ink")
        m.block((0.019, s * 0.0437, -0.055), (0.048, 0.0006, 0.018), "battery")
        x = -0.007 + 0.058 * s
        m.block((x, 0, -0.054), (0.013, 0.090, 0.065), "carbon")
        m.block((x, -0.046, -0.043), (0.016, 0.003, 0.011), "wire")
        start = Vector((-0.087, s * 0.005, -0.059))
        _loom(
            m,
            (
                start,
                start - X * 0.037 - Z * 0.013,
                start - X * 0.038 + Z * 0.009,
                start - X * 0.038 + Z * 0.020,
            ),
            0.003,
            "pipe" if s > 0 else "rubber",
        )
    m.block((-0.125, 0, -0.030), (0.013, 0.022, 0.020), "amber")
    m.block((-0.125, 0, -0.017), (0.011, 0.020, 0.010), "amber")
    m.block((-0.1317, 0, -0.03), (0.0007, 0.009, 0.004), "green")
    m.block((0.042, -0.046, -0.017), (0.012, 0.01, 0.011), "rubber")
    m.tube((0.044, -0.046, -0.017), (0.126, -0.046, -0.017), 0.0034, "ink", 12)
    m.tube((0.117, -0.046, -0.017), (0.119, -0.046, -0.017), 0.0036, "amber", 12)


def _computer(m):
    """Vented computer enclosure on dampers, heat sink, connectors and tilted Odin head."""
    for s in (-1, 1):
        for x in (-0.079, 0.027):
            pad = X * x + Y * (s * 0.036)
            m.tube(pad + Z * 0.011, pad + Z * 0.023, 0.005, "rubber")
            m.tube(pad + Z * 0.016, pad + Z * 0.019, 0.0056, "wire")
            _bolt(m, pad + Z * 0.074)
        # The rear edge must clear the swept blade tips at z = 27 mm.
        m.block((-0.0605, s * 0.045, 0.048), (0.061, 0.003, 0.049), "ink")
        for j in range(13):
            m.block((-0.029 + j * 0.0055, s * 0.045, 0.048), (0.003, 0.003, 0.049), "ink")
        for z in (0.027, 0.068):
            m.block((0.004, s * 0.045, z), (0.073, 0.0035, 0.01), "ink")
    for z in (0.024, 0.072):
        m.block((-0.0255, 0, z), (0.131, 0.093, 0.004), "ink")
    m.block((-0.089, 0, 0.048), (0.003, 0.089, 0.045), "rubber")
    m.block((-0.026, 0, 0.035), (0.116, 0.084, 0.002), "steel")
    for j in range(14):
        m.block((-0.035, j * 0.005 - 0.0325, 0.05), (0.089, 0.002, 0.025), "rubber")
    for i in range(3):
        m.block((-0.091, 0.021 - i * 0.018, 0.044), (0.006, 0.014, 0.011), "metal")
        m.block((-0.094, 0.021 - i * 0.018, 0.044), (0.001, 0.012, 0.009), "rubber")
    m.block((-0.092, -0.033, 0.044), (0.003, 0.004, 0.002), "green")

    # Wide front glass and side fins. Inclination is an appearance estimate.
    centre = Vector((0.074, 0, 0.058))
    tilt = radians(20)
    facing, up = X * cos(tilt) + Z * sin(tilt), Z * cos(tilt) - X * sin(tilt)
    axes = (facing, Y, up)
    m.block((0.077, 0, 0.021), (0.059, 0.082, 0.02), "carbon")
    m.block(centre, (0.043, 0.092, 0.059), "ink", axes=axes)
    for i in range(3):
        m.block(
            centre + facing * 0.022 + Y * (i - 1) * 0.03,
            (0.0018, 0.029, 0.055),
            "rubber",
            axes=axes,
        )
    port = centre + facing * 0.023 - Y * 0.03
    m.tube(port, port + facing * 0.001, 0.011, "wire", 24)
    m.tube(port + facing * 0.001, port + facing * 0.0015, 0.007, "camera", 24)
    for s in (-1, 1):
        for i in range(9):
            m.block(
                centre + Y * s * 0.049 + up * (i - 4) * 0.006,
                (0.041, 0.006, 0.002),
                "wire",
                axes=axes,
            )
    for i in range(-4, 5):
        m.block(
            centre + up * 0.031 + facing * i * 0.004,
            (0.002, 0.086, 0.003),
            "wire",
            axes=axes,
        )


def _cameras(mesh_type, m, world):
    """Keep the YAML lens centres fixed even when the reference photograph differs."""
    for name in ("down", "gimbal"):
        config = world["cameras"][name]
        rotation = Euler(tuple(map(radians, config["rpy_deg"])), "XYZ").to_matrix()
        forward, side, up = (rotation @ unit for unit in (X, Y, Z))
        lens = Vector(config["offset"])
        swivel = name == "gimbal"
        if swivel:
            for s in (-1, 1):
                axis = side * s
                p = lens - forward * 0.014 + axis * 0.021
                m.block(p - forward * 0.022, (0.01, 0.01, 0.012), "wire")
                m.bar(p - forward * 0.024, p, 0.007, "carbon")
                m.tube(p - axis * 0.004, p + axis * 0.005, 0.009, "ink", 16)
                _bolt(m, p + axis * 0.005, axis)
        mount = mesh_type(name, lens) if swivel else m
        mount.block(
            lens - forward * 0.019,
            (0.018, 0.032, 0.028),
            "ink",
            axes=(forward, side, up),
        )
        mount.tube(lens - forward * 0.015, lens - forward * 0.004, 0.012, "wire", 20)
        mount.tube(lens - forward * 0.005, lens - forward * 0.0007, 0.011, "rubber", 24)
        mount.tube(lens - forward * 0.0008, lens, 0.008, "camera", 24)
        mount.tube(lens, lens + forward * 0.0004, 0.0055, "rubber", 24)
        if swivel:
            mount.add().location = lens


def _corner(m, hub, radius):
    """Layered quarter guards, radial webs and a curved carbon arch above each prop."""
    arm = hub.normalized()
    rim = RIM_FRACTION * radius
    for scale, z, width in (
        (1, RAIL_Z[1], 0.003),
        (1, RAIL_Z[0], 0.004),
        (0.72, RAIL_Z[0], 0.003),
    ):
        prev = None
        for j in range(25):
            theta = (j - 12) * pi / 48
            p = hub + (arm * cos(theta) + Z.cross(arm) * sin(theta)) * rim * scale
            if prev is not None:
                m.bar(prev + Z * z, p + Z * z, 0.0025, "carbon", width)
            if j % 6 == 0 and z < 0 and scale == 1:
                m.bar(hub + Z * z, p + Z * z, 0.0025, "carbon", 0.005)
                m.tube(p + Z * z, p + Z * RAIL_Z[1], 0.0019, "ink", 8)
                _bolt(m, p - arm * 0.001 + Z * (RAIL_Z[1] + 0.00125))
            prev = p

    # Shape the over-motor bend with a shallow straight centre section.
    points = [Z * 0.115, hub * 0.52 + Z * 0.085, hub + arm * (0.58 * rim) + Z * 0.065]
    for i in range(1, 11):
        theta = i * pi / 20
        points.append(hub + arm * ((0.58 + 0.412 * sin(theta)) * rim) + Z * (0.0335 + 0.0315 * cos(theta)))
    for a, b in itertools.pairwise(points):
        m.bar(a, b, 0.004, "carbon", 0.005)
    _bolt(m, arm * 0.019 + Z * 0.112)


def _motor(m, hub):
    """Carbon arm, aluminium motor clamp, wound stator and three ESC leads."""
    u = hub.normalized()
    v = Z.cross(u)
    m.tube(hub * 0.24, hub - u * 0.025, 0.01, "carbon", 16)
    m.tube(hub - u * 0.059, hub - u * 0.016, 0.012, "pipe", 16)
    m.block(hub - u * 0.026 - Z * 0.008, (0.055, 0.028, 0.007), "pipe", axes=(u, v, Z))
    for s in (-1, 1):
        _bolt(m, hub - u * 0.047 + v * s * 0.009 + Z * 0.0075)
        _bolt(m, hub - u * 0.024 + v * s * 0.009 + Z * 0.0075)
    for i, tile in enumerate(("wire", "pipe", "rubber")):
        shift = (i - 1) * 0.004 * v - Z * 0.007
        _loom(
            m,
            (
                hub * 0.38 + shift,
                hub * 0.6 + shift - Z * 0.012,
                hub * 0.75 + shift - Z * 0.012,
                hub + shift,
            ),
            0.0015,
            tile,
        )
    m.tube(hub - Z * 0.02, hub - Z * 0.006, 0.021, "pipe", 24)
    m.tube(hub - Z * 0.006, hub + Z * 0.012, 0.016, "rubber", 20)
    for j in range(12):
        a = j * pi / 6
        p = hub + (X * cos(a) + Y * sin(a)) * 0.016
        m.tube(p - Z * 0.005, p + Z * 0.003, 0.003, "safety", 8)
    # The observer replaces the fast-moving blades with an exposure integral.
    # Keep the rotationally symmetric hub opaque throughout this transition.
    axis = hub + Z * HEIGHT_M
    m.tube(axis - Z * 0.026, axis - Z * 0.012, 0.0215, "wire", 32)
    m.tube(axis - Z * 0.017, axis - Z * 0.014, 0.022, "metal", 32)
    m.tube(axis - Z * 0.012, axis + Z * 0.005, 0.009, "ink", 20)
    for i in range(6):
        angle = i * pi / 3
        p = (X * cos(angle) + Y * sin(angle)) * 0.02
        m.bar(axis - Z * 0.011, axis + p - Z * 0.011, 0.003, "wire", 0.007)
    m.tube(axis + Z * 0.005, axis + Z * 0.009, 0.007, "metal", 16)
    m.tube(axis + Z * 0.009, axis + Z * 0.010, 0.004, "wire", 12)
    m.tube(axis + Z * 0.010, axis + Z * 0.011, 0.002, "metal", 12)


def _rotor(m, radius, spin):
    """Build three handed, cambered airfoils in the shaft frame."""
    stations = (
        (0.048, 0.005, 0.0, 0.002),
        (0.12, 0.007, 0.002, 0.003),
        (0.23, 0.010, 0.004, 0.004),
        (0.38, 0.0125, 0.006, 0.0045),
        (0.56, 0.013, 0.006, 0.0037),
        (0.71, 0.012, 0.003, 0.0025),
        (0.83, 0.010, -0.001, 0.0017),
        (0.90, 0.0075, -0.004, 0.0009),
        (0.92, 0.004, -0.005, 0.0006),
        (TIP[0], 0.0001, TIP[2], 0.00004),
    )
    for blade in range(3):
        a = blade * 2 * pi / 3
        u = X * cos(a) + Y * sin(a)
        v = Z.cross(u)
        previous, last = None, 0.0
        for f, half, sweep, pitch in stations:
            ring = []
            for j in range(12):
                t = j * pi / 6
                c = cos(t)
                # The leading edge is higher in the direction of rotation.
                h = spin * c * pitch + half * (0.067 * sin(t) * (1 + 0.24 * spin * c) + 0.061 * sin(t) ** 2)
                ring.append(u * (radius * f) + v * (spin * sweep + half * c) + Z * h)
            if previous:
                for k in range(12):
                    a, b = (0.5 + 0.48 * cos(j * pi / 6) for j in (k - 1, k))
                    m.quad(
                        (previous[k - 1], previous[k], ring[k], ring[k - 1]),
                        "metal" if f > 0.23 else "ink",
                        ((last, a), (last, b), (f, b), (f, a)),
                    )
            previous, last = ring, f
        for j in range(1, 11, 2):
            m.quad((ring[0], ring[j], ring[j + 1], ring[j + 2]), "metal")

    # Share sections for smooth normals. UVs remain per face corner.
    unique, vertices = {}, []
    for j, face in enumerate(m.faces):
        indices = []
        for i in face:
            key = tuple(m.xyz[i])
            if key not in unique:
                unique[key] = len(vertices)
                vertices.append(m.xyz[i])
            indices.append(unique[key])
        m.faces[j] = indices
    m.xyz = vertices
    obj = m.add()
    obj.data.polygons.foreach_set("use_smooth", [True] * len(m.faces))
    obj.data.update()
    return obj


def build(mesh_type, world):
    """Export the original FCU frame and five individually articulated, translation-only nodes."""
    body = world["body"]
    radius, hub = body["rotor_radius_m"], body["hub_xy_m"]
    frame = mesh_type("airframe")
    _lower_deck(frame)
    _computer(frame)
    _cameras(mesh_type, frame, world)
    frame.tube(Z * 0.111, Z * 0.117, 0.015, "carbon", 12)
    for number, (sx, sy, spin) in enumerate(MOTORS, 1):
        centre = Vector((sx * hub, sy * hub, 0))
        _corner(frame, centre, radius)
        _motor(frame, centre)
        rotor = mesh_type(f"rotor{number}")
        _rotor(rotor, radius, spin).location = centre + Z * HEIGHT_M
    # Bridge the corners on both levels. The straight spans have their own
    # envelopes because the original five clearance spheres miss the middle.
    for _, centre, size in guard_rails(body):
        along = X if size[0] > size[1] else Y
        p = Vector((centre[0], centre[1], 0))
        for z in RAIL_Z:
            a = p - along * hub + Z * z
            frame.tube(a, a + along * (2 * hub), 0.0027, "carbon")
            for f in (0.0, 0.5, 1.0):
                post = a + along * (f * 2 * hub)
                sleeve = 0.004 if f == 0.5 else 0.003
                frame.tube(post - along * 0.006, post + along * 0.006, sleeve, "rubber")
        frame.tube(p + Z * RAIL_Z[0], p + Z * RAIL_Z[1], 0.003, "wire")
    frame.add()
