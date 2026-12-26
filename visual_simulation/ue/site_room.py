"""Factory perimeter, track returns and overhead services in local ENU metres."""

import numpy as np

from ..factory.rig import Part
from .hard_surface import Mesh
from .industrial import _Assembly, _ceiling_light, _channel, _vent
from .interior import _lining, _wall


def _panel(door):
    """Place the inner plane at the hall boundary, with the wall thickness outside."""
    m = Mesh()
    if door:
        _wall(m, 1.70, 3.50, False)
        # The hall floor ends at x=.150. Close the recess under the leaf
        # seals (107 mm) and both recessed jambs (55 mm) with a sill pan.
        m.box((.096, 0, .002), (.108, 2.788, .004), "duct")
        m.box((.052, 0, .021), (.018, 1.832, .034), "metal")
        m.box((.090, 0, .007), (.058, 1.832, .006), "duct")
        for x in (.072, .090, .108):
            m.box((x, 0, .0105), (.003, 1.832, .001), "metal")
    else:
        _lining(m, 2., 3.50)
        # Fold the 22 mm setback back to the boundary at both ends.
        # At a right-angle corner two recessed linings would leave a slit.
        for x in (-.999, .999):
            m.box((x, -.139, 1.774), (.002, .022, 3.324), "duct")
    v, ids = m.finish()
    if door:
        v[:, 0] -= .150
    else:
        v[:, 1] += .150
    return v, ids


def _plenum():
    """A continuous blank panel also covers the space above the transverse aisles."""
    m = Mesh()
    m.box((0., 0., .057), (2., 1.70, .114), "roof")
    for x in (-.5, .5):
        m.box((x, 0., -.002), (.012, 1.70, .004), "duct")
    return m.finish()


def _overhead():
    """Supply ducts and suspended work lamp anchored to the underside of the roof."""
    m = _Assembly(Part("ceiling", 0, np.zeros(3), 0, 0), 0., 0.)
    m.box((0., 0., -.0845), (.083, 1.24, .169), "duct")
    _vent(m, -.264, 0., -.061)
    for y in (-.57, .57):
        m.tube([(-1.5, y, -.066), (1.5, y, -.066)], .043, "duct", 16, caps=False)
        for x in (-.15, 1.49):
            m.tube([(x - .010, y, -.066), (x + .010, y, -.066)], .046, "metal", 16)
            m.tube([(x, y, -.024), (x, y, 0)], .005, "metal")
    _ceiling_light(m, .75, .15, -.191, 1.220)
    for x in (.75 - .3782, .75 + .3782):
        m.box((x, .15, -.084), (.012, .025, .168), "metal")
    return m.finish(), m.lights


def _rail():
    """A 45 mm wide inverted channel. Both bands sit within the 35 mm envelope."""
    m = Mesh()
    m.box((0., 0., .002), (2., .043, .004), "patina")
    for sign in (-1, 1):
        m.box((0, sign * .019, .0165), (2., .004, .025), "metal")
        m.box((0, sign * .015, .0325), (2., .005, .005), "metal")
    _channel(m, -1., 1., 0., .030, .045, .006, "tray", .0015)
    for x in (-.865, -.365, .135, .635):
        m.tube([(x, 0, .033), (x, 0., .0338)], .0081, "duct", 12)
        m.tube([(x, 0, .0338), (x, 0., .035)], .0054, "metal", 6)
        m.box((x, 0., .006), (.067, .045, .006), "duct")
    return m.finish()


def _return():
    """Form both bends from one swept pipe, terminating under the two rail heads."""
    m = Mesh()
    angle = np.linspace(0, np.pi / 2, 15)
    corner = np.column_stack((.084 - .064 * np.sin(angle), -.126 - .064 * np.cos(angle),
                              np.full_like(angle, .0175)))
    corner = np.vstack(((.090, -.19, .0175), corner))
    m.tube(np.vstack((corner, corner[::-1] * (1, -1, 1))), .0175, "patina", 16)
    for y in (-.19, .19):
        m.box((.0815, y, .0175), (.017, .045, .035), "metal")
    return m.finish()


def room_modules():
    fixture, lights = _overhead()
    yield "wall", [_panel(False)], {}
    yield "door", [_panel(True)], {}
    yield "roof", [_plenum()], {}
    yield "ceiling", [fixture], {"fixtures": lights}
    yield "rail", [_rail()], {}
    yield "return", [_return()], {}
