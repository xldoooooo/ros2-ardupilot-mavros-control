"""Build 03 from the photographed exterior and 04 from the same assembly.
Local FLU in millimetres. Only the exhibition geometry changes. The native
simulation rig, sensor extrinsics and recorded motor axes remain untouched.
"""

from math import cos, pi, radians, sin

import numpy as np

from ..factory.propeller import RAIL_Z, RIM_FRACTION, TIP
from .airframe import BLADE, GLASS, TILES, X, Y, Z, _lens, _Parts, _rotor, _tile
from .hard_surface import _grid, _unit

# Photo-based mount estimates. The roll spindle is above the computer shelf.
PIVOT = np.array([8.0, -31.0, 102.0])
CROWN = 150.0  # Upper guard junction, above both stabilised lens barrels.
RADIUS = 32.0  # Bend radius of the four continuous upper strips.
SLOPE = radians(11.5)
SOCKET = 14.0  # Horizontal distance to the inboard end of each carbon strip.
STRIP_WIDTH, STRIP_DEPTH = 2.9, 8.7
BLUE_LED, GREEN_LED = 14, 15  # Rigid surface IDs in Light.ush.
VENTS = -0.64 + 5.12 * np.arange(8)  # Centres of the vertical cooling slots.


def _plate(m, center, a, b, outline, thickness, tile, *, kind=None):
    """Cut a thin plate with a star-shaped outline, looking into the outward normal."""
    uv = np.asarray(outline)
    axis = np.cross(a, b)
    xy = uv[:, :1] * a + uv[:, 1:] * b
    corners = np.vstack(([0.0, 0.0], uv))
    coord = 0.5 + corners / max(64, 2.05 * np.max(abs(uv)))
    n = len(uv)
    fan = np.array([(0, i + 1, (i + 1) % n + 1) for i in range(n)])
    tip = np.vstack(([0.0, 0.0, 0.0], xy))
    # Glass is a single interface. Avoid back-face halos on the black sensor mask.
    m.add(center + tip + axis * (0.5 * thickness), axis, coord, tile, fan, kind=kind)
    if not thickness:
        return
    m.add(
        center + tip - axis * (0.5 * thickness),
        -axis,
        coord,
        tile,
        fan[:, ::-1],
        kind=kind,
    )
    delta = np.roll(xy, -1, axis=0) - xy
    normal = _unit(np.cross(delta, axis))
    edge = np.stack((xy, xy + delta), axis=1)
    strips = np.concatenate((edge, edge[:, ::-1]), axis=1)
    strips += np.array([-0.5, -0.5, 0.5, 0.5])[None, :, None] * thickness * axis
    indices = np.array([0, 1, 2, 0, 2, 3]) + np.arange(n)[:, None] * 4
    m.add(
        center + strips,
        normal[:, None],
        [[0.2, 0.48], [0.34, 0.48], [0.34, 0.52], [0.2, 0.52]],
        tile,
        indices,
        kind=kind,
    )


def _panel(m, center, a, b, w, h, corner, thickness, tile, *, kind=None):
    """Rounded front elevation independent of material thickness."""
    t = np.linspace(0, pi / 2, 6)
    shape = []
    for i, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        angle = t + i * pi / 2
        shape.extend(
            np.column_stack(
                (
                    sx * (w / 2 - corner) + corner * np.cos(angle),
                    sy * (h / 2 - corner) + corner * np.sin(angle),
                )
            )
        )
    _plate(m, np.asarray(center), a, b, shape, thickness, tile, kind=kind)


def _optic(m, pole, axis, scale):
    """Reuse the black iris, retaining ring and coated dome at a smaller diameter."""
    first = len(m.vertices)
    _lens(m, np.zeros(3), axis)
    for v in m.vertices[first:]:
        v[:, :3] = pole + v[:, :3] * scale


def _odin(m):
    """ODIN1, 100 wide by 62 high by 43 deep. The three optical panes are flush."""
    center = np.array([62.0, 0.0, 58.0])
    m.shell([62, 0, 24.8], (48, 102, 4), "carbon", 0.85)
    m.shell(center - 2.6 * X, (35.5, 93, 59), "ink", 2.85)
    # The rear rails are visible in profile between the upper case and the SLAM head.
    for s in (-1, 1):
        m.shell(center - 20.3 * X + s * 45 * Y, (2.4, 6, 57), "rubber", 0.64)
        for k in range(10):
            z = 6.45 * (k - 4.5)
            m.shell(
                center - 0.9 * X + s * 47.9 * Y + z * Z, (37.7, 4.2, 1.75), "ink", 0.62
            )
        for k in (-1, 1):
            m.bolt(center + s * 39 * Y + k * 15 * X + 30.9 * Z, Z, 1.85)
        m.shell(center + s * 40 * Y + 29.5 * Z, (39, 15, 2.7), "ink", 0.74)
        m.shell(center + s * 31.7 * Y + 29 * Z, (39, 2, 3.3), "rubber", 0.5)
    m.shell(center + 26 * Z, (39, 68, 2), "rubber")
    for i in range(-4, 5):
        m.shell(center + (4.15 * i - 0.8) * X + 28.5 * Z, (1.45, 63.4, 5), "ink", 0.42)
    _panel(m, center + 15.9 * X, Y, Z, 99.8, 61.8, 3.4, 1.8, "ink")
    for s in (-1, 1):
        m.shell(center + 19 * X + s * 49.25 * Y, (5.4, 1.45, 58.7), "ink")
        m.shell(center + 19 * X + s * 30.2 * Z, (5.4, 98.1, 1.4), "ink")
    # A recessed optical black backing gives the panes depth without exposed circuitry.
    for y, width in ((-30.0, 37.3), (4.3, 30.7), (34.35, 28.3)):
        front = center + y * Y
        if y > 30:
            # Cut through both masks so the iris is visible behind the glass.
            m.shell(front + 18.8 * X, (4.4, width, 59.4), "camera", 1.3, bore=7, kind=0)
            m.shell(front + 21.1 * X, (1.1, 21, 25), "rubber", 0.48, bore=6.5, kind=0)
            _optic(m, front + 22.05 * X, X, 0.6)
        else:
            _panel(m, front + 18.8 * X, Y, Z, width, 59.4, 2.25, 4.4, "camera", kind=0)
        _panel(m, front + 22.24 * X, Y, Z, width, 59.4, 2.25, 0, "camera", kind=GLASS)


def _indicators(m):
    """Right side of the photographed stack. Only the four lens faces emit."""
    # Two small housings between decks. The third light sits behind a vent
    # in the computer's existing liner, not on the outside of its cover.
    m.shell([-58, -23, 19.5], (29, 18, 8), "ink", .8)
    m.shell([6, -22, 15.5], (18, 24, 6.4), "rubber", .65)
    m.shell([VENTS[4], -43.5, 46], (3.5, 3, 3.5), "ink")
    for x, y, z, kind in (
        (-62, -32, 19.5, BLUE_LED),
        (-57, -32, 19.5, GREEN_LED),
        (6, -34, 16, BLUE_LED),
        (VENTS[4], -45, 46, BLUE_LED),
    ):
        seat = np.array([x, y, z])
        m.turn(seat, -Y, [(0, 1.55), (.45, 1.55), (.6, 1.3), (.6, 1)], "ink", 16)
        m.turn(seat, -Y, [(.55, 1.04), (.82, 1), (1, .75)], "camera", 16, kind=kind, cap=True)
        # The cap pole is the point-light anchor (UV3.x). UE reads its position
        # and outward normal directly, so moving a lens also moves its light.
        m.vertices[-1][0, 12] = 1


def _computer_sides(m):
    """Cut the long fin opening and eight vents out of each continuous side sheet."""
    slots = VENTS[:, None] + [-1.13, 1.13]
    x = np.r_[-91.5, -80, -22.5, -16, slots.ravel(), 39.5]
    z = np.array([23.5, 27.5, 35, 38.5, 59, 68.5, 87])
    sheet = np.ones((len(x) - 1, len(z) - 1), dtype=bool)
    sheet[2:, -1] = False  # Step down to the gimbal shelf.
    sheet[1:3, 1:3] = False
    sheet[4::2, 2:4] = False
    faces = _grid(len(x), len(z)).reshape(*sheet.shape, 6)[sheet].reshape(-1, 3)
    used, indices = np.unique(faces.ravel(), return_inverse=True)
    faces = indices.reshape(-1, 3)
    # Only exposed edges get a return into the case, including the slot reveals.
    edges = np.stack((faces, np.roll(faces, -1, axis=1)), axis=-1).reshape(-1, 2)
    _, first, count = np.unique(np.sort(edges, axis=1), axis=0, return_index=True, return_counts=True)
    a, b = edges[first[count == 1]].T
    p = (x[:, None, None] * X + z[:, None] * Z).reshape(-1, 3)[used]
    uv = .5 + (p[:, [0, 2]] - [-26, 55]) / 140
    for sign in (-1, 1):
        inner, outer = p + sign * 45 * Y, p + sign * 48 * Y
        m.add(outer, sign * Y, uv, "ink", faces[:, ::-sign])
        m.add(inner, -sign * Y, uv, "ink", faces[:, ::sign])
        walls = np.stack((inner[a], inner[b], outer[b], outer[a]), axis=1)
        m.quad(walls[:, ::-sign], "ink")


def _computer(m):
    """Stepped, unlabelled cover with a ventilated front shelf and rear heat sink."""
    for x in (-75, -35, -7, 28, 70):
        for s in (-1, 1):
            p = x * X + s * 40 * Y
            m.turn(p, Z, [(12.3, 2.6), (12.8, 2.35), (23, 2.35), (23.5, 2.6)], "carbon", 16)
    _computer_sides(m)
    m.shell([-26, 0, 25.5], (131, 90, 4), "ink")
    m.shell([-57, 0, 68], (69, 90, 38), "ink", 1.5)
    m.shell([-57, 0, 87.3], (69.2, 96, 1.7), "battery", 0.65)
    m.shell([8.5, 0, 67], (62, 90, 3), "ink")
    m.shell([-89.6, 0, 45], (4.3, 90, 40), "ink")
    m.shell([-22.2, 0, 53], (128, 84, 27), "rubber")
    for s in (-1, 1):
        for i in range(29):
            m.shell([-79 + i * 2.26, 39 * s, 32.5], (1.05, 7, 11.5), "metal", 0.24)
        for x in (-6, 35):
            for z in (31, 62):
                m.turn(
                    [x, s * 48, z],
                    s * Y,
                    [(0, 1.2), (0.25, 1.12)],
                    "rubber",
                    12,
                    cap=True,
                )
        for x in (-84, -49, -30):
            for y in (12 * s, 42 * s):
                m.turn(
                    [x, y, 88.15],
                    Z,
                    [(0, 1.85), (0.27, 1.7), (0.27, 0.82), (0.08, 0.82)],
                    "rubber",
                    12,
                )
    # The large flat rear face has a shallow rebate instead of the old USB loom.
    m.shell([-91.9, 0, 57], (1, 94, 58), "rubber", 0.5)
    m.shell([-92.8, 0, 52], (2, 92, 43), "ink", 0.77)
    _indicators(m)


def _gimbal(m, sign):
    """Damped mount on the shelf, twin trunnions and a level, cable-free camera."""
    pivot = PIVOT * [1, -sign, 1]
    a = sign * Y
    # The rubber posts and outriggers stay on the platform. The yoke levels with the camera.
    for s in (-1, 1):
        m.shell(pivot + 24 * s * X - 31 * Z, (5, 45, 5), "wire", 0.6)
        for dy in (-15, 15):
            p = pivot + s * 20 * X + dy * a
            m.turn(
                p,
                Z,
                [(-33.5, 3.1), (-32, 3.1), (-32, 2), (-28, 2), (-28, 3.2), (-26, 3.2)],
                "rubber",
                16,
            )
            m.bolt(p - 25.8 * Z, Z, 1.45)
    m.shell(pivot - 27 * Z, (45, 39, 2.6), "carbon", 0.69)
    m.shell(pivot - 13 * a - 20 * Z, (24, 13, 13), "ink", 1.75)
    m.turn(
        pivot, a, [(-21, 10), (-20, 12), (-13, 12), (-12, 11.2)], "ink", 32, cap=True
    )
    cam = _Parts()
    cam.shell(-10 * Z - 9 * a, (41, 5, 7), "wire", 1.6)
    for side in (-1, 1):
        arm = 19.5 * side * X
        cam.shell(arm - 6.5 * a - 4.9 * Z, (4, 16, 15), "ink", 1.8)
        cam.turn(
            np.zeros(3),
            side * X,
            [
                (10, 8.5),
                (10.5, 10),
                (15, 10),
                (15, 9.3),
                (15.6, 9.3),
                (15.6, 10),
                (20.8, 10),
                (22.2, 8.7),
            ],
            "battery",
            32,
            cap=True,
        )
        cam.turn(np.zeros(3), side * X, [(22, 7.2), (22.5, 7.1)], "ink", 24, cap=True)
    cam.shell(np.zeros(3), (23.5, 20, 21), "ink", 3.5)
    _panel(cam, a * 10, -sign * X, Z, 20, 18.6, 2.2, 1.5, "safety", kind=1)
    cam.shell(a * 11.2, (16.4, 1.3, 15.2), "rubber", 0.5)
    _optic(cam, a * 17, a, 0.58)
    return pivot, cam.finish()


def _tail(m, antennas):
    """Recessed charge block between the two shelves, separate pushbutton below."""
    rear = np.array([-165.0, 0.0, 0.8])
    for s in (-1, 1):
        m.shell(rear + 13 * X + s * 22 * Y, (29, 3.8, 21), "ink", 1.0)
        m.bolt(rear + s * 16 * Y - 1.2 * X, -X, 2.6)
    m.shell(rear + 11.1 * X, (24, 45, 20), "rubber", 2)
    _panel(m, rear - X, -Y, Z, 39, 12.6, 3, 1.6, "ink")
    _panel(m, rear - 3.3 * X, -Y, Z, 25.2, 9.7, 4.6, 4.6, "battery")
    for s in (-1, 1):
        plug = rear + s * 8.54 * Y
        m.turn(
            plug,
            -X,
            [(5, 2.8), (5.85, 2.65), (5.85, 1.9), (5.15, 1.65)],
            "amber",
            28,
            kind=1,
            cap=True,
        )
        m.turn(plug, -X, [(5, 1.25), (5.65, 1.19)], "safety", 20, kind=1, cap=True)
    for row in (-1, 0, 1):
        for i in range(4):
            c = rear + (i - 1.5) * 2.7 * Y + row * 2.74 * Z
            m.turn(c, -X, [(5.5, 0.64), (5.7, 0.58)], "rubber", 10, cap=True)
    # The pushbutton is on the closed battery end cap, not a loose cable.
    m.shell([-136, 0, -34], (52, 49, 42), "ink", 1.8)
    m.shell([-162, 0, -37.8], (4, 49, 34.4), "ink", 0.95)
    m.shell([-162, 0, -17.5], (4, 23, 8.3), "ink", 0.72)
    for s in (-1, 1):
        m.shell([-162, s * 20, -17.5], (4, 9, 8.3), "ink", 0.72)
        m.shell([-162, s * 13.5, -17.5], (1.4, 4, 8.3), "rubber", 0.45)
    push = -164 * X - 24 * Z
    m.turn(
        push, -X, [(0, 9.5), (1, 9.7), (1.6, 9.2), (1.6, 7.1), (0.9, 6.9)], "metal", 36
    )
    m.turn(push, -X, [(0.3, 7.3), (1, 7.2)], "rubber", 32, cap=True)
    m.turn(push, -X, [(0.8, 6.6), (1.45, 6.3)], "metal", 32, cap=True)
    if antennas:
        m.shell([-116, 0, 13.1], (11, 17, 1.5), "rubber")
        for s in (-1, 1):
            m.cable(
                [
                    [-87, 3 * s, 25],
                    [-117, 4 * s, 13],
                    [-150, 5 * s, 17],
                    [-178, 4 * s, 11],
                ],
                0.83,
                "offwhite",
            )


def _chassis(m, antennas):
    """Faceted carbon sandwich, forward inspection window and padded battery cradle."""
    for z in (-12, 11):
        octagon = [
            (84, 42),
            (48, 82),
            (-48, 82),
            (-83.5, 42),
            (-83.5, -42),
            (-48, -82),
            (48, -82),
            (84, -42),
        ]
        _plate(m, z * Z, X, Y, octagon, 2.6, "carbon")
        _panel(m, [-126, 0, z], X, Y, 85, 58, 4, 2.6, "carbon")
        # An actual aperture in the forward extension keeps the down lens exposed.
        if z < 0:
            m.shell([107, 0, z], (2.6, 46, 72), "carbon", 0.7, (-Z, X, -Y), bore=10)
            _panel(m, [151, 0, z], X, Y, 42, 72, 3.8, 2.6, "carbon")
        else:
            _panel(m, [128, 0, z], X, Y, 88, 72, 3.8, 2.6, "carbon")
    for x, y in (
        (-160, 23),
        (-127, 23),
        (-85, 29),
        (162, 30),
        (119, 30),
        (88, 30),
        (-45, 75),
        (0, 75),
        (45, 75),
    ):
        for s in (-1, 1):
            base = x * X + s * y * Y
            m.tube([base - 11.8 * Z, base + 10 * Z], 2.65, "ink", 12)
            m.bolt(base + 12.3 * Z, r=2.65)
            m.bolt(base - 13.3 * Z, -Z, 2.65)
    # Seat the optics within the two decks, clear of the propeller sweep.
    m.shell([107, 0, -2], (20, 22, 13), "ink", 1.6)
    _optic(m, 107 * X - 15 * Z, -Z, 0.74)
    m.shell([0, 0, 0], (105, 98, 21), "rubber", 2)
    # Plain enclosed battery ends, slotted lower plate, foam strips and standoffs.
    m.shell([-6, 0, -45], (213, 86, 61), "ink", 2)
    for s in (-1, 1):
        m.shell([-6 + s * 92, 0, -45], (30, 90, 61.5), "ink", 1.3)
        m.shell([-6 + s * 65, 0, -76], (21, 112, 2.7), "carbon", 0.84)
        m.shell([-6, s * 61, -76], (102, 16, 2.7), "carbon", 0.84)
        for t in (-1, 1):
            seat = (-6 + s * 51) * X + 49 * t * Y
            m.turn(
                seat,
                Z,
                [(-76, 3), (-74, 3.3), (-72, 2.6), (-15, 2.6), (-14, 3.4), (-13, 3.4)],
                "wire",
                12,
            )
            m.bolt(seat - 77.3 * Z, -Z, 2.4)
            m.shell([-6 + s * 68, 43 * t, -80], (22, 23, 6), "rubber", 1.9)
        for x in (-45, 0, 45):
            _panel(m, [-6 + x, s * 43, -81], X, Y, 19, 46, 7, 7, "rubber")
        _panel(m, [-6 + s * 72, 0, -81], X, Y, 19, 45, 7, 7, "rubber")
        a = _unit(0.925 * X + 0.38 * s * Y)
        _panel(m, [-6 + s * 30, 0, -81], a, np.cross(Z, a), 40, 16, 6, 7, "rubber")
    for i in range(-5, 6):
        m.shell([-6, i * 10, -76], (110, 5, 2.6), "carbon", 0.58)
    _tail(m, antennas)


def _motor(m, hub):
    """Red split clamp, gloss-black bell and silver shaft hardware."""
    a = _unit(hub)
    b = np.cross(Z, a)
    axes = (a, b, Z)
    m.turn(hub, a, [(-162, 10), (-28, 10)], "carbon", 28, cap=True)
    m.turn(hub, a, [(-52, 10), (-51, 12), (-33, 12), (-32, 10)], "pipe", 28, kind=1)
    m.shell(hub - 31 * a - 9 * Z, (47, 26, 4), "pipe", 1.3, axes, kind=1)
    for s in (-1, 1):
        m.shell(hub - 42 * a + 10 * s * b, (20, 6, 3.5), "ink", 0.5, axes)
        m.shell(
            hub - 42 * a + 10 * s * b + 5.6 * Z,
            (20, 6, 7.4),
            "pipe",
            1.25,
            axes,
            kind=1,
        )
        m.shell(hub - 23 * a + 11.2 * s * b, (26, 4.1, 17), "pipe", 1.4, axes, kind=1)
        for d in (35, 48):
            m.turn(
                hub - d * a + 9.7 * s * b,
                Z,
                [(9, 2.1), (10.5, 2.1)],
                "rubber",
                12,
                cap=True,
            )
    m.turn(
        hub, -Z, [(6, 19), (7, 21), (15, 21), (16, 20)], "pipe", 40, kind=1, cap=True
    )
    m.turn(hub, Z, [(-6, 14), (-4, 15), (1, 15), (1, 17), (2, 18)], "ink", 32)
    # The camera island is a smooth black coating (roughness .08). Keep a
    # cylindrical land between the bevels so the grey streaks follow the lights.
    m.turn(
        hub,
        Z,
        [
            (-2, 18),
            (-1.7, 19.55),
            (-1.35, 19.94),
            (-1, 20),
            (-0.6, 20),
            (8.6, 20),
            (9, 20),
            (9.6, 19.84),
            (10, 19),
        ],
        "camera",
        64,
        kind=0,
    )
    m.turn(
        hub,
        Z,
        [(10, 19), (11, 18.7), (14, 18), (14.6, 16.8), (13, 15.5)],
        "pipe",
        48,
        kind=1,
    )
    m.turn(hub, Z, [(10, 17), (12, 16), (12, 9)], "rubber", 36)
    m.turn(
        hub, Z, [(0, 8), (16, 9), (24, 8), (25.6, 8), (30, 8), (32, 6)], "camera", 36
    )
    m.turn(hub, Z, [(31, 6), (32.7, 7.1), (33.1, 6.7), (33.1, 5)], "metal", 36)
    m.turn(
        hub,
        Z,
        [(32.5, 5.3), (36, 5.3), (36.4, 4.9), (36.4, 3.1)],
        "metal",
        36,
        hex_from=0,
    )
    m.turn(
        hub, Z, [(35, 3.2), (37, 3.2), (37.3, 2.8), (37.3, 2.4)], "wire", 24, cap=True
    )
    m.turn(hub, -Z, [(15.6, 18), (20, 18)], "carbon", 32, cap=True)
    for d in (X, -X, Y, -Y):
        m.bolt(hub + d * 10 - 20 * Z, -Z, 2.55)


def _crown(m, axis, side):
    """One quadrant of the arched, slotted fitting. Neighbouring arcs meet at 45°."""
    half = 4.5
    gap = STRIP_WIDTH / 2
    angle = np.linspace(0, pi / 4, 13)
    arc = SOCKET - (SOCKET - half) * np.column_stack((np.sin(angle), np.cos(angle)))
    rim = np.vstack((arc[::-1] * [1, -1], [SOCKET, -gap], [SOCKET, gap], arc))
    # The central web flattens at the apex. Both skins run straight down the
    # sloping forks, leaving the laminate visible all the way to the slot stop.
    rings = np.linspace(0, 1, 9)[1:, None, None] * rim
    u, v = (np.vstack(([0, 0], rings.reshape(-1, 2))) / SOCKET).T
    fall = .5 * SOCKET * np.tan(SLOPE) * (1 + u**2 + v**2 - (u * v)**2)
    mid = SOCKET * (u[:, None] * axis + v[:, None] * side) + (CROWN - 3 - fall[:, None]) * Z
    gradient = (u * (1 - v**2))[:, None] * axis + (v * (1 - u**2))[:, None] * side
    up = _unit(Z + np.tan(SLOPE) * gradient)
    up[u == 1] = sin(SLOPE) * axis + cos(SLOPE) * Z
    n = len(rim)
    fan = [(0, i, i + 1) for i in range(1, n)]
    faces = np.vstack((fan, 1 + _grid(len(rings), n).reshape(-1, 3)))
    root = len(arc) - 1
    slope = cos(SLOPE) * axis - sin(SLOPE) * Z
    layers = []
    for sign in (-1, 1):
        p = mid + sign * 4.3 * up
        m.add(p, sign * up, .5 + p[:, :2] / 96, "ink", faces if sign > 0 else faces[:, ::-1])
        edge = p[-n:]
        # Extend only the two cheeks. The strip itself fills the middle opening.
        tips = edge[root:root + 4] + 23 * slope
        for i in (0, 2):
            cheek = [edge[root + i], tips[i], tips[i + 1], edge[root + i + 1]]
            m.quad(cheek[::sign], "ink", uv=.5 + np.asarray(cheek[::sign])[:, :2] / 96)
        layers.append(np.vstack((edge[:root + 1], tips[:2], edge[root + 1:root + 3],
                                 tips[2:], edge[root + 3:])))
    # Keep a continuous UV scale and smooth normals around each concave fillet.
    # The ends of the forks and the slot walls retain their sharp corners.
    wall = np.stack(layers, axis=1)
    for curve in (wall[:len(arc)], wall[-len(arc):]):
        run = curve.mean(axis=1)
        distance = np.r_[0, np.cumsum(np.linalg.norm(np.diff(run, axis=0), axis=1))]
        normal = _unit(np.cross(np.gradient(run, axis=0), curve[:, 1] - curve[:, 0]))
        m.surface(curve, normal[:, None], distance, np.array([0, 8.6]), "ink")
    bottom, top = wall[root:-root].transpose(1, 0, 2)
    m.quad(np.stack((bottom[:-1], bottom[1:], top[1:], top[:-1]), axis=1), "ink")

    # Each through fastener has a recessed screw head and a collared hex nut.
    for d in (5.5, 17.5):
        center = (CROWN - 3) * Z + (SOCKET / cos(SLOPE) + d) * slope
        out = side if side[0] < 0 else -side
        head = [(0, 2.6), (.75, 2.6), (1.1, 2.3), (1.1, 1.35), (.3, 1.35)]
        m.turn(center - half * out, -out, head, "ink", 18, hex_from=3, kind=1, cap=True)
        seat = center + half * out
        nut = [(0, 2.55), (.25, 2.95), (2.2, 2.95), (2.55, 2.55), (2.55, 1.9)]
        m.turn(seat, out, nut, "ink", 18, hex_from=0, kind=1)
        collar = [(2.5, 2.18), (3.05, 2.18), (3.3, 1.96), (3.3, 1.55), (2.9, 1.45)]
        m.turn(seat, out, collar, "wire", 20, cap=True)
        m.turn(seat, out, [(2.9, 1.28), (3.2, 1.18)], "ink", 16, kind=1, cap=True)


def _upper_strip(m, hub, rim):
    """Straight tangent from the centre fitting, then a single radiused return."""
    axis = _unit(hub)
    side = np.cross(Z, axis)
    radius = np.linalg.norm(hub) + rim
    _crown(m, axis, side)
    pitch = SLOPE
    tangent = radius - RADIUS * (1 - sin(pitch))
    height = CROWN - 3 - tangent * np.tan(pitch)
    along = np.linspace(SOCKET, tangent, 9)[:, None]
    straight = along * axis + (CROWN - 3 - along * np.tan(pitch)) * Z
    phi = np.linspace(pitch, pi / 2, 21)[1:, None]
    turn = (radius - RADIUS + RADIUS * np.sin(phi)) * axis + (
        height + RADIUS * (np.cos(phi) - cos(pitch))
    ) * Z
    foot = radius * axis + 34 * Z
    m.ribbon(np.vstack((straight, turn, foot)), side, STRIP_WIDTH, STRIP_DEPTH, cut_edge=True)
    for s in (-1, 1):
        m.shell(foot + 8 * Z + s * 3 * side, (10, 3, 19), "ink", 0.87, (axis, side, Z))
        for h in (4, 13):
            m.bolt(foot + h * Z + s * 4.5 * side, s * side, 1.68)


def _overrun(axis):
    """Arc beyond the motor centreline. The aft pair turns farther inboard."""
    return radians(22 if axis[0] < 0 else 12)


def _guard(m, hub, rim):
    """Broad carbon arc, seven vertical spacers and a three-spoke lower web."""
    axis = _unit(hub)
    side = np.cross(Z, axis)
    low, high = np.multiply(RAIL_Z, 1000)
    start = pi / 4 + _overrun(hub[0] * X)
    end = pi / 4 + _overrun(hub[1] * Y)
    if hub[0] * hub[1] < 0:
        start, end = end, start
    phi = np.linspace(-start, end, 67)[:, None]
    radial = np.cos(phi) * axis + np.sin(phi) * side
    for z in (low, high):
        m.ribbon(hub + rim * radial + z * Z, radial, 7.4, 2.45)
    m.ribbon(hub + 0.67 * rim * radial + low * Z, radial, 6.2, 2.55)
    for d in (radial[0], axis, radial[-1]):
        m.ribbon([hub + low * Z, hub + low * Z + d * rim], np.cross(Z, d), 7, 2.55)
    for d in radial[::11]:
        p = hub + rim * d
        m.tube([p + low * Z, p + high * Z], 2.3, "ink", 12)
        m.bolt(p + (high + 1.23) * Z, r=1.9)
        m.bolt(p + (low - 1.23) * Z, -Z, 1.9)
    _upper_strip(m, hub, rim)


def _bridge(m, half, rim):
    """Join the extended corner sectors with paired straight carbon tubes."""
    low, high = np.multiply(RAIL_Z, 1000)
    for a in (X, Y, -X, -Y):
        side = np.cross(Z, a)
        span = half - rim * sin(_overrun(a))
        center = (half + rim * cos(_overrun(a))) * a
        for z in (low, high):
            p = center + z * Z
            m.turn(p, side, [(-span, 3.15), (span, 3.15)], "carbon", 16)
            for pos in (-span + 6, 0, span - 6):
                m.turn(
                    p + pos * side,
                    side,
                    [(-10, 3.2), (-9, 4.7), (9, 4.7), (10, 3.2)],
                    "ink",
                    16,
                )
        # _guard already joins both ends with round spacers. A second square
        # spacer at either joint would intrude into the swept blade tips.
        m.shell(
            center + (low + high) * 0.5 * Z,
            (7.6, 7, high - low),
            "ink",
            1,
            (a, side, Z),
        )


def components(rig, model):
    """Return model-local meshes and their FLU pivots. Only 04 mirrors the gimbal."""
    if model not in ("03", "04"):
        raise ValueError(model)
    m = _Parts()
    _chassis(m, antennas=model == "03")
    _computer(m)
    _odin(m)
    parts = {"gimbal": _gimbal(m, -1)}
    if model == "04":
        parts["gimbal2"] = _gimbal(m, 1)
    rotors = [p for p in rig.parts if p.name.startswith("rotor")]
    span = rig.meshes[rotors[0].mesh][0][:, 0].max() * 1000
    rim = RIM_FRACTION * span / TIP[0]
    for part in rotors:
        hub = part.center * [1000, 1000, 0]
        _motor(m, hub)
        _guard(m, hub, rim)
        blade, faces = _rotor(rig.meshes[part.mesh][0], part.center[2])
        # Preserve the calibrated pitch, phase and sweep. Change only the finish
        # of the hardware riding on the shaft (red spokes, metal locknut).
        for old, new in (("wire", "pipe"), ("ink", "metal")):
            selected = _tile(blade, old) & (blade[:, 13] == BLADE)
            xy = np.array(
                [(TILES.index(t) % 8, TILES.index(t) // 8) for t in (old, new)]
            )
            blade[selected, 6:8] += (xy[1] - xy[0]) / 8
        parts[part.name] = part.center * 1000, (blade, faces)
    _bridge(m, abs(rotors[0].center[0]) * 1000, rim)
    parts["airframe"] = np.zeros(3), m.finish()
    return parts
