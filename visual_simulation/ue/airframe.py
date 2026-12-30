"""Machine the UE display quad around the six original FLU pivots.

Dimensions below are in mm. Only the finished display vertices are converted to
metres. The solver, phase samples, calibrated cameras and native GLB stay intact.
"""

from math import ceil, cos, pi, radians, sin, tau

import numpy as np

from ..factory.propeller import RAIL_Z, RIM_FRACTION, TIP
from ..factory.textures import crop_palette
from .hard_surface import Mesh, _grid, _unit

X, Y, Z = np.eye(3)
GLASS, EXPOSURE, BLADE = 7, 8, 9  # UE sections, separate from the factory's lights.
TILES = list(crop_palette())
PITCH = {"carbon": 64, "metal": 120, "wire": 120}  # Texture repeat in millimetres.
GIMBAL_RADIUS = 25.75  # Ball centred on the optical pole, clear of the 54 mm deck edge.
SECTORS = 120  # Equal divisions of each complete disk, including 40 per blade.


def _tile(vertices, name):
    """Read an atlas island without depending on Blender's primitive order."""
    col, row = (vertices[:, 6:8] * 8).astype(int).T
    return row * 8 + col == TILES.index(name)


def _airfoil(vertices):
    """Loft the original handed sections in the shaft frame, interpolating their exact stations."""
    x, y = vertices[:, :2].T
    stations = np.unique(x[np.abs(np.arctan2(y, x)) < pi / 3])
    rings = []
    for s in stations:
        # Weld UV duplicates and start each closed contour at its positive-Y chord edge.
        p = np.unique(vertices[x == s, :3], axis=0)
        a, b = (p[:, 1:] - p[:, 1:].mean(axis=0)).T
        order = np.argsort(np.arctan2(b, a))
        rings.append(p[np.roll(order, -np.argmax(a[order]))])
    p = np.asarray(rings, dtype=float)
    # Cubic Hermite in the span direction keeps the chord and pitch curves continuous.
    slope = np.gradient(p, stations, axis=0)
    length = np.diff(stations)[:, None, None]
    fine = []
    for t in (0, 0.25, 0.5, 0.75):
        q = t * t * (3 - 2 * t)
        fine.append((1 - q) * p[:-1] + q * p[1:] + length * t * (1 - t) * ((1 - t) * slope[:-1] - t * slope[1:]))
    return np.vstack((np.stack(fine, axis=1).reshape(-1, *p.shape[1:]), p[-1:]))


def _rotor(vertices, plane_z):
    """Integrate the projected swept chord of the same blade used for slower exposures."""
    mesh = Mesh()
    blade = _airfoil(vertices)
    around = np.roll(blade, -1, axis=1) - np.roll(blade, 1, axis=1)
    normals = _unit(np.cross(around, np.gradient(blade, axis=0)))
    stations = blade[:, 0, 0]
    chord = blade[..., 1]
    endpoints = np.stack((chord.argmin(axis=1), chord.argmax(axis=1)))
    edges, heights = blade[np.arange(len(stations)), endpoints, 1:].transpose(2, 0, 1)
    uv = np.empty((*blade.shape[:2], 2))
    uv[..., 0] = stations[:, None] / stations[-1]
    uv[..., 1] = 0.5 + blade[..., 1] / 0.05
    period = tau / 3
    ring = np.r_[np.arange(blade.shape[1]), 0]
    grid = _grid(len(ring), len(stations))
    for angle in (0, period, 2 * period):
        rot = np.array([(cos(angle), sin(angle), 0), (-sin(angle), cos(angle), 0), Z])
        mesh.add(
            blade[:, ring].transpose(1, 0, 2) @ rot,
            normals[:, ring].transpose(1, 0, 2) @ rot,
            uv[:, ring].transpose(1, 0, 2),
            "fan",
            grid,
            kind=BLADE,
        )
        # Close from the upper skin to its matching lower station. A triangle fan would
        # fold back at the concave trailing edge of this thin, cambered tip.
        tip = blade[-1] @ rot
        n = len(tip)
        faces = [(0, 1, n - 1), (n // 2 - 1, n // 2, n // 2 + 1)]
        for i in range(1, n // 2 - 1):
            faces.extend([(i, i + 1, n - i - 1), (i, n - i - 1, n - i)])
        mesh.add(tip, rot[0], uv[-1], "fan", faces, kind=BLADE)

    radii = np.hypot(stations, edges)
    # At constant radius the two swept edges have different spanwise coordinates.
    anchors = np.unique(radii[:, ::2])
    # A wide annulus near the hub makes the phase gradient jump across its
    # triangle diagonal. Limit radial spacing to the local arc length.
    steps = np.ceil(np.diff(anchors) / (anchors[:-1] * tau / SECTORS)).astype(int)
    knots = np.r_[0, np.cumsum(steps)]
    radius = np.interp(np.arange(knots[-1] + 1), knots, anchors)
    bounds = np.array([np.interp(radius, r, a) for r, a in zip(radii, np.arctan2(edges, stations))])
    center = bounds.mean(axis=0) / period
    half = (bounds[1] - bounds[0]) / (2 * period)
    phase = np.linspace(-1.5, 1.5, SECTORS + 1)  # Three periods, duplicated seam for interpolation.
    xy = np.column_stack((np.cos(phase * period), np.sin(phase * period), np.zeros_like(phase)))
    # UV1 gives the local phase relative to the blade centre and the half-width in
    # periods. Integrating the periodic box is exact even for multiple revolutions.
    uv1 = np.empty((len(radius), len(phase), 2))
    uv1[..., 0] = phase - center[:, None]
    uv1[..., 1] = half[:, None]
    uv = np.column_stack((radius / radius[-1], np.full(len(radius), 0.5)))
    # Use the same resin down to the dark spinner. A two-tone root would leave
    # a hard, apparently stationary ring inside the swept blade.
    points = radius[:, None, None] * xy
    mesh.add(points, Z, uv[:, None], "fan", _grid(*points.shape[:2]), kind=EXPOSURE, uv1=uv1)
    result, indices = mesh.finish()
    # UV2 on this rigid disk is free of plant levers. Signed edge heights in
    # metres let the shutter project blade pitch along oblique camera rays.
    film = result[:, 13] == EXPOSURE
    r = np.linalg.norm(result[film, :2], axis=1)
    for column, profile, z in zip((10, 11), radii, heights):
        result[film, column] = np.interp(r, profile, z)
    bell, faces = _spinning_hardware(plane_z)
    return np.vstack((result, bell)), np.concatenate((indices, faces + len(result)))


def _bands(dist, pitch):
    """Split a long surface at physical UV-repeat boundaries, duplicating seam vertices."""
    for i in range(ceil(dist[-1] / pitch)):
        start, stop = i * pitch, min(dist[-1], (i + 1) * pitch)
        values = np.r_[start, dist[(dist > start + 1e-5) & (dist < stop - 1e-5)], stop]
        pos = np.searchsorted(dist, values).clip(1, len(dist) - 1)
        weight = (values - dist[pos - 1]) / (dist[pos] - dist[pos - 1])
        yield pos, weight[:, None, None], (values - start) / pitch


class _Parts(Mesh):
    """Build machined parts with continuous bevel normals and metric UV islands."""

    def surface(self, p, n, u, v, tile, kind=None):
        """Orient U along the weave or tool direction, including around curved parts."""
        pitch = PITCH.get(tile, 96)
        if u[-1] > pitch or v[-1] > pitch:
            # Cut and interpolate only the large islands (not each rivet or chamfer).
            data = np.concatenate((p, n), axis=-1)
            for rows, ru, uu in _bands(u, pitch):
                strip = data[rows - 1] * (1 - ru) + data[rows] * ru
                for cols, rv, vv in _bands(v, pitch):
                    mix = rv.transpose(1, 0, 2)
                    part = strip[:, cols - 1] * (1 - mix) + strip[:, cols] * mix
                    self.add(
                        part[..., :3],
                        _unit(part[..., 3:]),
                        np.dstack(np.meshgrid(uu, vv, indexing="ij")),
                        tile,
                        _grid(len(rows), len(cols)),
                        kind=kind,
                    )
            return
        uv = np.empty((*p.shape[:2], 2))
        uv[..., 0] = 0.5 + (u[:, None] - u[-1] / 2) / pitch
        uv[..., 1] = 0.5 + (v - v[-1] / 2) / pitch
        self.add(p, n, uv, tile, _grid(*p.shape[:2]), kind=kind)

    def shell(self, center, size, tile, edge=0.5, axes=(X, Y, Z), *, bore=0, kind=None):
        """Project a gridded cuboid onto a smaller box swept by a cutter radius."""
        half = np.array(size) * 0.5
        edge = min(edge, 0.8 * half.min())
        core = half - edge

        def samples(axis):
            h = half[axis]
            step = np.array([0, 0.55, 1] if edge >= 1 else [0, 1]) * edge
            return np.r_[step - h, h - step[::-1]]

        for i in range(3):
            a, b = (i + 1) % 3, (i + 2) % 3
            sign = 1
            if half[a] < half[b]:
                a, b = b, a
                sign = -1
            u, v = samples(a), samples(b)
            for side in (-1, 1):
                points = np.empty((len(u), len(v), 3))
                points[..., a], points[..., b], points[..., i] = u[:, None], sign * side * v, side * half[i]
                base = points.clip(-core, core)
                normal = _unit(points - base)
                xyz = center + (base + edge * normal) @ axes
                if not bore or i:
                    self.surface(xyz, normal @ axes, u + half[a], v + half[b], tile, kind)
                    continue
                # The front camera barrel fills the central bore. Leave both sides open so
                # the iris is visible through the glass instead of a flat panel behind it.
                grid = _grid(len(u), len(v)).reshape(-1, 6)
                # A radial cut cannot wrap across two atlas cells. Fit the full
                # face when the new down-camera deck exceeds one weave repeat.
                pitch = max(PITCH.get(tile, 96), size[a], size[b])
                uv = 0.5 + np.dstack(np.meshgrid(u, v, indexing="ij")) / pitch
                self.add(xyz, normal @ axes, uv, tile, np.delete(grid, len(grid) // 2, axis=0), kind=kind)
                corner = np.arctan2(core[b], core[a])
                theta = np.sort(np.r_[np.linspace(0, tau, 65), corner, pi - corner, pi + corner, tau - corner])
                ray = np.column_stack((np.cos(theta), np.sin(theta)))
                lengths = np.min(core[[a, b]] / np.maximum(abs(ray), 1e-9), axis=1)
                q = np.stack((ray * bore, ray * lengths[:, None]))
                frame = np.array([axes[a], sign * side * axes[b]])
                self.add(
                    center + side * half[i] * axes[i] + q @ frame,
                    side * axes[i],
                    0.5 + q / pitch,
                    tile,
                    _grid(2, len(ray)),
                    kind=kind,
                )
        if bore:
            self.turn(center, axes[0], [(half[0], bore), (-half[0], bore)], tile, 64, kind=kind)

    def turn(self, base, axis, section, tile, n=32, *, kind=None, hex_from=None, cap=False):
        """Turn a profile of (axial position, radius), including recesses and lens domes."""
        h, r = np.array(section, dtype=float).T
        a = _unit(np.cross(axis, Z if abs(axis[2]) < 0.9 else X))
        b = np.cross(a, axis)
        theta = np.linspace(0, tau, n + 1)
        out = np.cos(theta)[:, None] * a + np.sin(theta)[:, None] * b
        radius = np.broadcast_to(r[:, None], (len(r), n + 1)).copy()
        if hex_from is not None:
            radius[hex_from:] *= cos(pi / 6) / np.cos(theta % (pi / 3) - pi / 6)
        xyz = base + h[:, None, None] * axis + radius[..., None] * out
        delta = np.diff(section, axis=0)
        tangent = _unit(delta)
        dh, dr = _unit(np.vstack((tangent[0], tangent[:-1] + tangent[1:], tangent[-1]))).T
        normals = dh[:, None, None] * out - dr[:, None, None] * axis
        run = np.r_[0, np.cumsum(np.linalg.norm(delta, axis=1))]
        self.surface(xyz, normals, run, theta * r.max(), tile, kind)
        if cap:
            # Include the true optical pole as a vertex instead of truncating the lens.
            pole = base if kind == GLASS else base + h[-1] * axis
            fan = np.column_stack((np.zeros(n), np.arange(2, n + 2), np.arange(1, n + 1)))
            uv = 0.5 + min(0.48, r[-1] / PITCH.get(tile, 96)) * np.column_stack((np.cos(theta), np.sin(theta)))
            self.add(np.vstack((pole, xyz[-1])), axis, np.vstack(([0.5, 0.5], uv)), tile, fan, kind=kind)

    def bolt(self, seat, axis=Z, r=2.2):
        """Countersunk hex drive with an actual recessed floor."""
        profile = [(0, 1), (0.44, 1), (0.63, 0.84), (0.63, 0.57), (0.54, 0.48), (0.16, 0.48)]
        self.turn(seat, axis, np.array(profile) * r, "metal", 18, hex_from=3)
        self.tube([seat, seat + axis * (0.18 * r)], 0.52 * r, "rubber", 6)

    def ribbon(self, path, right, width, thickness, *, cut_edge=False):
        """Continuous carbon laminate with softened edges along the bent centreline."""
        p = np.array(path)
        direction = _unit(np.gradient(p, axis=0))
        up = _unit(np.cross(direction, right))
        right = np.cross(up, direction)
        # Duplicate the axial normals on either side of each rounded corner.
        angle = (np.arange(4)[:, None] * 2 + np.arange(3)).ravel() * pi / 4
        outer = np.column_stack((np.cos(angle), np.sin(angle)))
        corners = np.repeat([[1, 1], [-1, 1], [-1, -1], [1, -1]], 3, axis=0)
        rim = corners * (np.array([width, thickness]) / 2 - 0.32) + 0.32 * outer
        rim, outer = (np.vstack((q, q[0])) for q in (rim, outer))
        normal = outer[:, :1] * right[:, None] - outer[:, 1:] * up[:, None]
        shell = p[:, None] + rim[:, :1] * right[:, None] - rim[:, 1:] * up[:, None]
        u, v = (np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))] for q in (p, rim))
        if cut_edge:
            # The narrow upper edge exposes the cut plies between the two bevels.
            for start, end, tile in ((0, 8, "carbon"), (8, 9, "wire"), (9, 12, "carbon")):
                band = slice(start, end + 1)
                self.surface(shell[:, band], normal[:, band], u, v[band] - v[start], tile, kind=0)
        else:
            self.surface(shell, normal, u, v, "carbon")

    def cable(self, control, radius, tile):
        """Continuous flexible wiring anchored at the two connector sockets."""
        t = np.linspace(0, 1, 16)
        s = 1 - t
        path = np.column_stack((s**3, 3 * t * s**2, 3 * t**2 * s, t**3)) @ control
        self.tube(path, radius, tile, 10, caps=False)

    def finish(self):
        vertices, indices = super().finish()
        vertices[:, :3] *= 0.001
        return vertices, indices


def _lens(m, pole, axis):
    """Recess a round stop and coated inner elements behind a shallow front window."""
    # Pole is the physical optical centre. The barrel ends almost flush with the glass.
    m.turn(
        pole,
        axis,
        [
            (-10, 11.6),
            (-5.2, 11.6),
            (-4.7, 11.2),
            (-4.7, 10.8),
            (-4.2, 10.8),
            (-3.9, 11.1),
            (-2.5, 11.1),
            (-2, 10.6),
            (-2, 9.6),
            (-3, 8.6),
            (-4.5, 8.6),
        ],
        "wire",
        48,
    )
    m.turn(
        pole,
        axis,
        [(-4.5, 8.8), (-2.3, 8.8), (-1.8, 9.3), (-1.1, 9.3), (-0.8, 9), (-0.8, 8.1), (-1.2, 7.7), (-7.5, 7.7)],
        "rubber",
        48,
    )
    m.turn(pole, axis, [(-2.1, 9.65), (-1.84, 9.9), (-1.84, 9.5), (-2, 9.3)], "metal", 48)

    def optical_surface(depth, curvature, outer, inner):
        r = np.linspace(outer, inner, 17)
        return np.column_stack((np.sqrt(curvature**2 - r * r) - curvature - depth, r))

    for d in (-2.0, -2.65, -3.3):
        m.turn(pole, axis, [(d, 7.78), (d, 7.32), (d - 0.4, 7.78)], "rubber", 64)
    # Recess the dark rear element behind a circular stop. The tinted specular
    # response of the two inner surfaces approximates an absorbing optical coating.
    m.turn(pole, axis, [(-6.5, 7.8), (-4, 7.8), (-3.87, 7.35), (-4.5, 6.85)], "ink", 64)
    m.turn(pole, axis, optical_surface(3.05, 22, 7.2, 4.7), "camera", 64, kind=1)
    m.turn(pole, axis, [(-3.9, 5.1), (-3.5, 4.7), (-3.6, 4.38), (-7.35, 4.38)], "rubber", 64)
    m.turn(pole, axis, optical_surface(6.52, 17, 4.54, 0.15), "camera", 64, cap=True, kind=1)
    # Limit the normal range to avoid concentrating rows of fixtures into spokes.
    m.turn(pole, axis, optical_surface(0, 31, 7.96, 0.22), "camera", 80, cap=True, kind=GLASS)


def _camera(m, lens, axis, side, *, swivel=False):
    """Separate stationary camera and moving gimbal, both referenced to the source lens."""
    up = np.cross(axis, side)
    axes = (axis, side, up)
    if swivel:
        # A long square back would intersect the top deck during two-axis levelling.
        angle = np.linspace(np.arcsin(11.1 / GIMBAL_RADIUS), pi / 2 - 0.01, 21)
        dome = GIMBAL_RADIUS * np.column_stack((np.sin(angle), np.cos(angle)))
        m.turn(lens, -axis, np.vstack(([(10.7, 12), (10.7, 22.9)], dome)), "ink", 64, cap=True)
        m.turn(lens, -axis, [(10.5, 21.7), (10.5, 23), (11, 23.2), (11.5, 22.9)], "wire", 64)
    else:
        m.shell(lens - 19.5 * axis, (17, 32, 28), "ink", 2.5, axes)
    m.shell(lens - 11.6 * axis, (3.2, 31.4, 27.4), "wire", 0.9, axes)
    m.turn(lens, axis, [(-11, 12), (-9, 12), (-8.5, 11.5), (-8.5, 9.5)], "metal", 40)
    for i in (-1, 1):
        for j in (-1, 1):
            m.bolt(lens - 10 * axis + 13 * i * side + 10.5 * j * up, axis, 1.24)
    _lens(m, lens, axis)


def _gimbal_mount(m, lens):
    """Seat the moving spherical shell in a pair of fixed concave rubber cups."""
    r = np.linspace(0.2, 7.4, 8)
    cup = np.column_stack((np.sqrt((GIMBAL_RADIUS + 0.3) ** 2 - r * r), r))
    for sign in (-1, 1):
        axis = sign * X
        pivot = lens - 14 * Y + 29 * axis
        m.shell(pivot - 22 * Y, (10, 10, 12), "wire")
        m.shell(pivot - 12 * Y, (6, 24, 7), "carbon", 0.87)
        m.turn(
            lens, _unit(21 * axis - 14 * Y), np.vstack((cup, [(27, 7.5), (31.5, 4.5)])), "rubber", 32, cap=True
        )
        m.turn(pivot, axis, [(-3, 8), (-2, 9), (4, 9), (5, 8)], "ink", 32, cap=True)
        m.bolt(pivot + 5 * axis, axis)


def _head(m):
    """Tilted front ranging head, split fascia, heat sink and gasket."""
    center = np.array([74, 0, 58])
    tilt = radians(20)
    front = cos(tilt) * X + sin(tilt) * Z
    up = np.cross(front, Y)
    axes = (front, Y, up)
    m.shell([76, 0, 19], (59, 82, 15), "carbon", 1.4)
    m.shell([76, 0, 26], (55, 77, 8), "rubber", 1.2)
    m.shell(center - 2.2 * front, (37, 92, 59), "ink", 2.8, axes)
    m.shell(center + 16 * front, (1.3, 90, 57), "rubber", 0.56, axes)
    for i in (-1, 0, 1):
        face = center + 18.7 * front + i * 30 * Y
        bore = 10.3 if i == -1 else 0
        m.shell(face, (5, 29.4, 55), "wire", 1.35, axes, bore=bore)
        m.shell(face + 2.42 * front, (0.95, 27.9, 53.5), "ink", 0.4, axes, bore=bore)
        if i == -1:
            _lens(m, face + 5.8 * front, front)
        for s in (-1, 1):
            if i:
                m.bolt(face + 2.82 * front + i * 10 * Y + s * 23 * up, front, 1.43)
    for s in (-1, 1):
        for j in range(-4, 5):
            m.shell(center - 2 * front + s * 48.4 * Y + j * 6 * up, (37, 6.8, 2.1), "wire", 0.49, axes)
    for j in range(-4, 5):
        m.shell(center + 30.6 * up + (j * 3.9 - 2) * front, (1.9, 84, 3.2), "wire", 0.45, axes)


def _computer(m):
    """Build an open vented compute enclosure on dampers above the FCU plate."""
    m.shell([-25.5, 0, 24], (131, 93, 4), "ink", 1.55)
    # Leave the slots open to both the light and the observer. Fins lie 7 mm below.
    m.shell([-25.5, 0, 72], (131, 20, 4), "ink", 0.5)
    for x, length in ((-81, 20), (30, 20)):
        m.shell([x, 0, 72], (length, 92.7, 3.8), "ink", 0.6)
    m.shell([-26, 0, 35], (116, 84, 2), "steel", kind=0)
    m.shell([-26, 0, 38], (93, 69, 4), "wire")
    for j in range(14):
        m.shell([-35, j * 5 - 32.5, 52], (89, 2, 25), "wire", 0.38)
    for s in (-1, 1):
        for x in (-79, 27):
            seat = x * X + s * 36 * Y
            m.turn(seat, Z, [(11, 5), (16, 5), (16, 4), (19, 4), (19, 5), (23, 5)], "rubber", 16)
            m.tube([seat + 16 * Z, seat + 19 * Z], 5.6, "metal", 16)
            m.turn(seat, Z, [(25, 3.5), (26.5, 3.5), (27, 2.6), (34, 2.6), (35, 3.2)], "wire", 16)
            m.bolt(seat + 74 * Z)
        m.shell([-60.5, s * 45, 48], (61, 3, 47), "ink", 0.72)
        for j in range(13):
            m.shell([-29 + j * 5.5, s * 45, 48], (3, 3, 35), "ink")
        for z in (28, 68):
            m.shell([4, s * 45, z], (73, 3.3, 8), "ink")
        for x in (-82, -38, 32):
            m.bolt([x, s * 46.5, 66], s * Y, 1.45)
        m.shell([-25.5, s * 39.25, 72], (131, 14.5, 4), "ink", 0.8)
        for i in range(10):
            m.shell([-71 + (i + 1) * 91 / 11, s * 21, 72], (4.6, 22.2, 4), "ink", 0.35)
    label = -61 * X - 46.62 * Y + 50 * Z
    m.quad([label + i * 19 * X + j * 6.25 * Z for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))], "label")
    m.shell([-89, 0, 48], (4, 89, 45), "ink", 0.91)
    for j in range(3):
        port = np.array([-92, 21 - j * 18, 44])
        m.shell(port, (2.6, 14.5, 11), "rubber")
        for s in (-1, 1):
            m.shell(port + s * 4.7 * Z, (6, 14.4, 1.45), "metal", 0.29)
            m.shell(port + s * 6.6 * Y, (6, 1.2, 8), "metal", 0.24)
        m.shell(port - 1.8 * X + 1.2 * Z, (1.8, 10, 1.4), "steel", kind=0)
        for k in (-3, -1, 1, 3):
            m.box(port - 2.76 * X + k * Y + 1.4 * Z, (0.24, 1, 0.5), "safety", kind=1)
    m.shell([-102, 21, 44], (16, 11.8, 7.7), "rubber", 0.86)
    m.turn([-109, 21, 44], -X, [(0, 3.8), (6, 3), (6.5, 2.1)], "ink", 18)
    m.turn([-113, 8, 11], Z, [(0, 5), (0.6, 5.6), (2, 5.6), (3, 4.2), (5, 3), (5.4, 2.1)], "rubber", 24, cap=True)
    m.cable([[-115, 21, 44], [-142, 21, 44], [-113, 8, 28], [-113, 8, 15]], 2.05, "rubber")
    m.shell([-92, -33, 44], (3, 5, 2.4), "green")


def _chassis(m, down):
    """CNC carbon decks, mount pillars, battery harness, pads and power plug."""
    for z in (-12, 10):
        m.shell([0, 0, z], (168, 108, 3), "carbon", 0.72)
        m.shell([-104.3, 0, z], (41.4, 61, 2.8), "carbon", 0.68)
    # The original calibrated down camera sits between the two plate extensions.
    m.shell(down + 3 * Z, (2.8, 36, 61), "carbon", 0.67, (-Z, X, -Y), bore=11.5)
    m.shell([86.5, 0, -12], (6.5, 61, 2.8), "carbon")
    m.shell([0, 0, -6], (103, 66, 2.2), "steel", kind=0)
    for i in range(8):
        socket = 48 * X + (i - 3.5) * 6 * Y
        m.shell(socket - 2.3 * Z, (8, 5, 5.3), "offwhite", 0.46)
        m.box(socket + 4 * X - 2 * Z, (0.5, 2.4, 1.7), "safety", kind=1)
    for sx in (-1, 1):
        m.shell([104.3, sx * 23.3, 10], (41.4, 14.4, 2.8), "carbon", 0.68)
        m.cable(
            [[52, sx * 15, -2], [81, sx * 14, 2], [66, sx * 43, 0], [48, sx * 38, -10]],
            1.45,
            "pipe" if sx > 0 else "rubber",
        )
        for sy in (-1, 1):
            p = sx * 77 * X + sy * 47 * Y
            m.tube([p - 11 * Z, p + 10 * Z], 2.8, "wire", 14)
            m.bolt(p + 11.5 * Z)
            m.bolt(p - 13.5 * Z, -Z)
            m.tube([sx * 35 * X + sy * 23 * Y + z * Z for z in (-11, -6)], 2.4, "wire", 16)
            foot = sx * 46 * X + sy * 30 * Y
            m.turn(
                foot,
                -Z,
                [(83, 7.8), (90, 7.8), (91, 7), (91, 9), (92, 10), (96, 10), (98, 8)],
                "rubber",
                24,
                cap=True,
            )
    m.shell([-7, 0, -21], (173, 87, 13), "carbon", 1.7)
    m.shell([-7, 0, -56], (166, 84, 57), "rubber", 4)
    for s in (-1, 1):
        m.shell([-7, s * 42, -55], (156, 3, 41), "ink", 1.2)
        m.shell([19, s * 43.7, -55], (47, 0.65, 19), "battery")
        label = 19 * X + s * 44.1 * Y - 55 * Z
        m.quad([label - i * s * 23 * X + j * 9 * Z for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))], "gate")
        x = -7 + 58 * s
        for y in (-35, 35):
            m.shell([x, y, -14], (14, 12, 2), "rubber", 0.6)
        m.shell([x, 0, -54], (13, 90, 65), "carbon", 3.5)
        m.shell([x, -46, -43], (16, 3, 11), "wire", 0.9)
        # Short flattened power loom feeds the keyed yellow connector at the rear.
        m.cable(
            [[-87, s * 5, -59], [-122, s * 7, -74], [-126, s * 6, -56], [-125, s * 5, -37]],
            3,
            "pipe" if s > 0 else "rubber",
        )
        m.tube([[-125, s * 5, -43], [-125, s * 5, -38]], 3.8, "rubber", 16)
    m.shell([-125, 0, -30], (13, 22, 20), "amber", 1.7)
    m.shell([-125, 0, -17], (11, 20, 10), "amber", 1.2)
    m.shell([42, -46, -17], (12, 10, 11), "rubber", 1.5)
    m.turn([44, -46, -17], X, [(0, 3.4), (79, 3.4), (82, 2.4)], "ink", 20, cap=True)
    m.tube([[117, -46, -17], [119, -46, -17]], 3.6, "amber", 20)


def _motor(m, hub):
    """Build the fixed clamp, leads and stator, plus rotationally symmetric bell surfaces."""
    u = _unit(hub)
    v = np.cross(Z, u)
    axes = (u, v, Z)
    m.turn(hub, u, [(-170, 10), (-24, 10)], "carbon", 32)
    m.turn(hub, u, [(-61, 10), (-60, 11.6), (-59, 12), (-19, 12), (-17, 10.8)], "pipe", 32, kind=1)
    m.turn(hub, u, [(-65, 10), (-64.6, 10.5), (-61, 10.5), (-60.5, 10)], "rubber")
    for s in (-1, 1):
        m.shell(hub - 39 * u + 10.6 * s * v - 0.4 * Z, (37, 7, 1.2), "rubber", 0.4, axes)
        m.shell(hub - 39 * u + 10.6 * s * v + 3.7 * Z, (37, 7.4, 7.3), "pipe", 1.4, axes)
        for dist in (26, 51):
            m.bolt(hub - dist * u + 10.6 * s * v + 7.35 * Z, r=2.62)
            m.tube([hub - dist * u + 10.6 * s * v - h * Z for h in (0.5, 6)], 1.74, "metal", 12)
    m.shell(hub - 26 * u - 8 * Z, (55, 28, 7), "pipe", 1.5, axes)
    # Each curved lead terminates at the motor housing, below the clamp.
    for i, tile in enumerate(("rubber", "pipe", "wire")):
        lateral = (i - 1) * 3.45 * v
        m.cable(
            [hub * f + lateral - h * Z for f, h in ((0.28, 6), (0.42, 15), (0.75, 14), (0.95, 13))], 1.58, tile
        )
    for dist in (89, 134):
        p = hub - dist * u
        m.turn(p, u, [(-2, 10), (-2, 10.7), (2, 10.7), (2, 10)], "rubber", 24)
        m.shell(p - 12 * Z, (4.2, 12, 6.6), "rubber", 0.8, axes)
    m.turn(hub, -Z, [(6, 19), (7.2, 21), (18.2, 21), (20, 19)], "pipe", 48, kind=1, cap=True)
    m.tube([hub - 8 * Z, hub - 5.9 * Z], 19.4, "wire", 36)
    m.turn(hub, Z, [(-6, 16), (-4.8, 16.8), (4, 16.8), (5, 15)], "wire")
    for j in range(12):
        a = j * pi / 6
        r = cos(a) * X + sin(a) * Y
        center = hub + 16.7 * r
        for h in (-4.4, -2.85, -1.3, 0.25, 1.8):
            m.turn(
                center + h * Z,
                Z,
                [(-0.79, 2.84), (-0.48, 3.27), (0, 3.36), (0.48, 3.27), (0.79, 2.84)],
                "safety",
                12,
                kind=1,
            )
    m.turn(
        hub,
        Z,
        [
            (1.8, 20),
            (2.9, 21.5),
            (9.6, 21.5),
            (10.2, 21),
            (13.8, 21),
            (15.2, 20),
            (15.2, 18.6),
            (14.4, 17.8),
            (3, 17.8),
        ],
        "wire",
        48,
    )
    m.turn(hub, Z, [(10.2, 21), (10.4, 21.4), (11.95, 21.4), (12.14, 21)], "metal", 48)
    # This recessed circular backing remains visible through the moving spokes.
    # At speed it carries the average tone of the vents without frozen spokes.
    m.turn(
        hub,
        Z,
        [(11, 18.2), (12.7, 18.2), (13.2, 17.5), (13.2, 17), (13.2, 10.4), (13.8, 9.5), (13.8, 8.6)],
        "battery",
        48,
    )
    m.turn(hub, Z, [(0, 8), (15, 9), (24, 9), (25.5, 9.5), (30, 9.5), (32, 7)], "ink")
    m.turn(hub, Z, [(31, 6), (32, 7), (32.7, 7), (33.1, 6.6), (33.1, 5)], "metal", 48)
    m.turn(hub, Z, [(32.5, 5.4), (36.1, 5.4), (36.5, 5), (36.5, 3.2)], "ink", 48)
    m.turn(hub, Z, [(35, 3.6), (37.5, 3.6), (38, 3), (38, 1.9), (37.2, 1.55)], "wire", 36)
    m.tube([hub + 36 * Z, hub + 37.3 * Z], 1.64, "rubber", 24)


def _spinning_hardware(plane_z):
    """Rotate the vent spokes and locknut with their own shaft during short exposures."""
    m = _Parts()
    # Shaft-local coordinates use the calibrated blade plane as their Z origin.
    hub = -1000 * plane_z * Z
    for i in range(6):
        a = i * pi / 3
        r = cos(a) * X + sin(a) * Y
        m.shell(hub + r * 13.4 + Z * 15.5, (13.4, 5.5, 2.8), "wire", 0.9, (r, np.cross(Z, r), Z))
    m.turn(
        hub,
        Z,
        [(32.9, 5.6), (33.6, 6.6), (36, 6.6), (36.7, 5.8), (36.7, 4.9), (36.2, 4.9)],
        "ink",
        36,
        hex_from=0,
    )
    vertices, indices = m.finish()
    vertices[:, 13] = BLADE
    return vertices, indices


def _corner(m, hub, radius):
    """Arc guards and webbing are continuous across each motor quadrant."""
    arm = _unit(hub)
    side = np.cross(Z, arm)
    low, high = np.multiply(RAIL_Z, 1000)
    phi = np.linspace(-pi / 4, pi / 4, 49)[:, None]
    radial = np.cos(phi) * arm + np.sin(phi) * side
    for scale, z, w in ((1, high, 3), (1, low, 4), (0.72, low, 3)):
        m.ribbon(hub + scale * radius * radial + z * Z, radial, w, 2.5)
    for direction in radial[::12]:
        post = hub + direction * radius
        start, end = post + Z * low, post + Z * high
        m.ribbon([hub + Z * low, start], np.cross(Z, direction), 5, 2.5)
        m.tube([start, end], 1.84, "ink", 16)
        m.turn(start, Z, [(1.2, 2.62), (4.6, 2.62), (5.3, 1.84)], "pipe", 16)
        m.turn(end, -Z, [(1.2, 2.36), (4.8, 2.36), (5.5, 1.84)], "wire", 16)
        m.bolt(end + Z * 1.25 - direction * 0.94, r=1.95)
    # Sweep the outer bend with a continuous tangent, keeping the tips unobstructed.
    theta = np.linspace(0, pi / 2, 24)[:, None]
    bend = hub + (0.58 + 0.412 * np.sin(theta)) * radius * arm + (high + 31.5 * np.cos(theta)) * Z
    # Match the horizontal tangent at the curved return. Seat the screw along the
    # local surface normal so it remains flush even on the sloped part of the arch.
    length = np.linalg.norm(hub) + 0.58 * radius
    t = np.linspace(0, 1, 22, endpoint=False)[:, None]
    arch = t * length * arm + (115 - 50 * t * (2 - t)) * Z
    m.ribbon(np.vstack((arch, bend)), side, 5, 4)
    u = 19 / length
    normal = _unit(Z + 100 * (1 - u) / length * arm)
    m.bolt(arm * 19 + Z * (115 - 50 * u * (2 - u)) + 1.8 * normal, normal, r=2.36)


def _rails(m, hub, rim, extent):
    """Bridge the four guard arcs and preserve the original outside sleeve dimension."""
    low, high = np.multiply(RAIL_Z, 1000)
    for normal in (X, -X, Y, -Y):
        axis = np.cross(Z, normal)
        p = normal * (hub + rim)
        for z in (low, high):
            mid = p + z * Z
            m.turn(mid, axis, [(-hub, 2.7), (hub, 2.7)], "carbon", 20)
            for d in (-hub, 0, hub):
                r = 3.0 if d else extent - hub - rim
                m.turn(mid + d * axis, axis, [(-6, 2.7), (-5.4, r), (5.4, r), (6, 2.7)], "rubber", 20)
        m.tube([p + low * Z, p + high * Z], 2.8, "wire", 16)


def aircraft_meshes(aircraft):
    """Replace the six display sections in their original local coordinate frames."""
    parts = {part.name: part for part in aircraft.parts}
    body = aircraft.meshes[parts["airframe"].mesh][0]
    # Recover the downward window's pole directly from the GLB's calibrated end cap.
    optical = body[_tile(body, "camera"), :3] * 1000
    poles = optical[optical[:, 2] == optical[:, 2].min()]
    down = (poles.min(axis=0) + poles.max(axis=0)) * 0.5
    side = parts["gimbal"].center * 1000
    m, moving = _Parts(), _Parts()
    _chassis(m, down)
    _computer(m)
    _head(m)
    _camera(m, down, -Z, Y)
    _camera(moving, np.zeros(3), Y, -X, swivel=True)
    _gimbal_mount(m, side)
    m.turn(np.zeros(3), Z, [(111, 14), (112, 15), (116, 15), (117, 14)], "carbon", 36, cap=True)
    m.tube([Z * 111, Z * 112], 14, "carbon", 36)
    result = {"gimbal": moving.finish()}
    hub_x = abs(parts["rotor1"].center[0]) * 1000
    rotor_span = aircraft.meshes[parts["rotor1"].mesh][0][:, 0].max() * 1000
    rim = RIM_FRACTION * rotor_span / TIP[0]
    for i in range(1, 5):
        rotor = parts[f"rotor{i}"]
        blades = aircraft.meshes[rotor.mesh]
        result[rotor.name] = _rotor(blades[0], rotor.center[2])
        hub = rotor.center * np.array([1000, 1000, 0])
        _motor(m, hub)
        _corner(m, hub, rim)
    _rails(m, hub_x, rim, body[:, 0].max() * 1000)
    result["airframe"] = m.finish()
    return result
