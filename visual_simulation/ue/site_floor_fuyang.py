"""Fuyang display hardware, in ENU metres. Reuse the packed hall finishes."""

import numpy as np

from .hard_surface import Mesh
from .industrial import _channel


def _fastener(m, x):
    """An actual countersink in the wearing plate, with the bolt below its rim."""
    angle = np.linspace(0., 2. * np.pi, 17)
    radial = np.column_stack((np.cos(angle), np.sin(angle)))

    def loop(radius, z):
        return np.column_stack((radial * radius + (x, 0.), np.full(len(angle), z)))

    square = loop(.0145 / np.max(np.abs(radial), axis=1, keepdims=True), .033)
    rim = loop(.0106, .033)
    seat = loop(.0092, .0315)
    for outer, inner, tile in ((square, rim, "duct"), (rim, seat, "wire")):
        m.quad(np.stack((outer[:-1], outer[1:], inner[1:], inner[:-1]), axis=1), tile)
    m.tube([(x, 0., .031), (x, 0., .0315)], .0093, "inlet", 16)
    m.tube([(x, 0., .0315), (x, 0., .0324)], .0053, "wire", 6)
    m.box((x, 0., .006), (.067, .045, .006), "duct")


def _wear(m, a, b, rng):
    """Divide the top skin into two broken contact bands and a sound centre.

    Share their edges with the surrounding metal. No floating decals or
    coplanar overlays at shallow camera angles.
    """
    count = max(2, round((b - a) / .027))
    edges = np.linspace(a, b, count + 1)
    edges[1:-1] += rng.uniform(-.32, .32, count - 1) * (b - a) / count
    paths = np.zeros((count + 1, 6, 3))
    paths[:, :, 0] = edges[:, None]
    paths[:, :, 2] = .033
    paths[:, :, 1] = (-.0145, -.012, -.010, .010, .012, .0145)
    for i in (1, 3):
        centre = paths[:, i, 1] + .001 + rng.uniform(-.001, .001, count + 1)
        radius = rng.uniform(.0002, .0013, count + 1)
        paths[:, i, 1], paths[:, i + 1, 1] = centre - radius, centre + radius
    panels = np.stack((paths[:-1, :-1], paths[1:, :-1], paths[1:, 1:], paths[:-1, 1:]), axis=2)
    finish = np.zeros((count, 5), int)
    finish[:, 1::2] = rng.choice(4, (count, 2), p=(.36, .32, .24, .08))
    for i, tile in enumerate(("duct", "bin", "wire", "ink")):
        if np.any(finish == i):
            m.quad(panels[finish == i], tile)


def _track(variant):
    """Keep both 45 x 35 mm return interfaces, track centres and inset unchanged."""
    m = Mesh()
    rng = np.random.default_rng([802, variant])
    m.box((0., 0., .002), (2., .043, .004), "patina")
    for side in (-1, 1):
        m.box((0., side * .019, .0145), (2., .004, .021), "metal")
        m.box((0., side * .019, .033), (2., .006, .004), "patina")
        m.box((0., side * .01525, .032), (2., .0015, .002), "wire")
    _channel(m, -1., 1., 0., .028, .045, .006, "duct", .0012)
    start = -1.
    for x in (-.84, -.44, -.04, .36, .45, .76):
        _wear(m, start, x - .0145, rng)
        _fastener(m, x)
        start = x + .0145
    _wear(m, start, 1., rng)
    return m.finish()


def _anchor():
    """Two folded feet around the existing 44 mm post. +Y is into the rack."""
    m = Mesh()
    for side in (-1, 1):
        x = side * .032
        m.box((x, .0335, .003), (.020, .065, .006), "patina")
        m.box((side * .0235, .023, .016), (.003, .043, .020), "bin")
        m.box((side * .024, .007, .010), (.004, .012, .008), "carton4")
        screw = side * .0335
        m.tube([(screw, .013, .006), (screw, .013, .007)], .0073, "earth", 12)
        m.tube([(screw, .013, .007), (screw, .013, .011)], .0056, "wire", 6)
    m.box((0., .055, .003), (.044, .022, .006), "bin")
    return m.finish()


def fuyang_hardware():
    for i, name in enumerate(("fy-rail", "fy-rail-1", "fy-rail-2")):
        yield name, [_track(i)], {}
    yield "fy-anchor", [_anchor()], {}
