"""Shared shelves and reversible aisle faces for the interactive factory.

Units are ENU metres. Decks are centred on the rack. Each aisle face starts
at y=0 and extends in +y, so the opposite face uses a half-turn about Z.
The shelf lip is z=0. Lamps have a separate pivot on the deck above them.
"""

from random import Random

import numpy as np

from ..factory.rig import Part
from .hard_surface import Mesh
from .industrial import (
    _Assembly, _channel, _cleat, _curve, _dripper, _end_plate, _fold, _lamp_bank, _LED_Y,
    _post_flanks, _pot, _slot_row, _splice, _sticker, _vent,
)

DEPTH = .70
HALF = DEPTH / 2
POTS = (-.75, -.25, .25, .75)
# Name suffix, half-depth and three tube axes. Diameter and deck drop are
# independent of the available width, even on a 450 mm nursery rack.
BANKS = (("", HALF, _LED_Y), ("-55", .275, (.016, .136, .256)),
         ("-50", .250, (.016, .1235, .231)), ("-45", .225, (.016, .111, .206)))


def _face(name):
    return _Assembly(Part(name, 0, np.zeros(3), 0, 0), 0., 0.)


def _shelf(top=False):
    """One shared cross section, with a continuous sole plate below both gutters."""
    m = Mesh()
    if top:
        m.box((0, 0, -.040), (2., DEPTH, .010), "duct")
    else:
        m.box((0, 0, -.1225), (2., DEPTH - .034, .004), "tray")
        m.box((0, 0, -.109), (2., DEPTH - .194, .024), "patina")
        m.box((0, 0, -.080), (2., .014, .034), "tray")
        rib = [(-14, 0), (-9, -4), (-6, -5), (6, -5), (9, -4), (14, 0)]
        for y in (-.234, 0, .234):
            _fold(m, -1, 1, (y, -.124), rib, "tray")
        for y in (-.255, .255):
            _channel(m, -1, 1, y, -.096, .007, .026, "tray", .0014, .0007)
    return m.finish()


def _end():
    m = Mesh()
    _end_plate(m, 0., 1, DEPTH)
    # Seat the four moulded ribs on the folded return even on the unused
    # outside face of a perimeter rack, where there is no tub to support them.
    for y in (.144, .212, DEPTH - .17, DEPTH - .105):
        m.box((.0125, y, -.101), (.018, .008, .018), "shell")
    v, ids = m.finish()
    v[:, 1] -= HALF
    return v, ids


def _foot(m):
    m.box((0, .022, .007), (.044, .044, .014), "metal")


def _column(h, lod, foot=False):
    """A 50 mm punch pitch with the lip of each stamp clear of the telescoping joint."""
    m = Mesh()
    if lod == 0:
        _post_flanks(m, 0., h)
        m.box((0, .0426, h / 2), (.038, .002, h), "wire")
        m.quad([(-.020, .001, 0), (.020, .001, 0), (.020, .001, .014), (-.020, .001, .014)], "panel")
        rng = Random(802)
        for row in range(round(h / .05)):
            lo = .014 + row * .05
            scuff = rng.uniform(.35, .85) if rng.random() < .075 else 0.
            tile = "enamel" if row % 14 in (2, 3) else "post"
            _slot_row(m, 0., lo, min(h, lo + .05), tile, scuff, row, 1)
    else:
        m.box((0, .0225, h / 2), (.044, .043, h), "post", kind=1)
        # Retain the paired holes at middle distance without the recessed side walls.
        if lod == 1:
            for row in range(round(h / .05)):
                z = .024 + row * .05
                for x in (-.011, .011):
                    m.quad([(x - .003, .0008, z), (x + .003, .0008, z),
                            (x + .003, .0008, z + .019), (x - .003, .0008, z + .019)], "wire")
    if foot:
        _foot(m)
    return m.finish()


def _bracket():
    m = Mesh()
    for side in (-1, 1):
        _cleat(m, 0, 0, side)
    m.box((0, .190, -.116), (.036, .302, .024), "duct")
    return m.finish()


def _fascia(m, lod):
    """The front rail stays in place when trays or feed ports change."""
    if lod == 0:
        section = [(22, -104), (9, -104), (6, -105), (5.5, -107), (5.5, -109), (6.5, -110),
                   (5.5, -111), (5.5, -121), (6.5, -122), (5.5, -123), (8, -128),
                   (43, -128), (43, -126), (17, -124), (9, -126), (8, -106), (22, -106), (22, -104)]
        _fold(m, -1, 1, (0, 0), section, "shutter", pitch=.22)
    else:
        m.box((0, .024, -.116), (2, .037, .024), "shutter")


def _trough(variant, lod):
    m = _face(f"strawberry-{variant}")
    _fascia(m, lod)
    rng = Random(219 + variant)
    forms = ((-.75, .25), (.75,), (-.25, .75))[variant]
    for x in POTS:
        if lod == 0:
            # Either two or three crowns can occupy each pot. Leave a strip of
            # substrate clear for both arrangements, including the module ends.
            roots = np.array([(x + i * .10, .175) for i in range(-2, 3)])
            _pot(m, x - .25, x + .25, .341, roots, rng)
        else:
            m.box((x, .223, -.0535), (.476, .234, .087), "shell")
            m.box((x, .223, -.008), (.471, .230, .004), "earth")
            for y in (.105, .342):
                m.box((x, y, -.006), (.482, .009, .008), "shell")
        if x in forms:
            if lod == 0:
                _sticker(m, x, .082, .028, -.066)
            elif lod == 1:
                # Mid-distance tubs have a flat front instead of a draft.
                m.box((x, .10585, -.066), (.082, .0005, .028), "label")
    # Long white support pipe, with one sleeve and two saddle straps per bay.
    m.tube([(-1., .082, -.022), (1., .082, -.022)], .022, "board", (24, 12, 8)[lod])
    if lod == 0:
        _splice(m, 0.)
    for x in (-.5, .5):
        if lod < 2:
            m.tube([(x - .006, .082, -.0233), (x + .006, .082, -.0233)], .0233, "tray", 16)
        m.box((x, .105, -.034), (.040, .030, .008), "tray")
    return m.finish()


def _nursery_base():
    """The plug cassette is part of the crop module. Its feet sit at -55 mm."""
    m = Mesh()
    _fascia(m, 0)
    m.box((0, .21, -.076), (2, .267, .042), "tray")
    for y in (.07, .345):
        m.box((0, y, -.071), (2, .008, .052), "duct")
    return m.finish()


def _feed(variant, lod):
    """Each optional branch is connected to a continuous main at y=63 mm."""
    m = _face(f"feed-{variant}")
    rng = Random(802 + variant)
    m.tube([(-1, .063, -.089), (1, .063, -.089)], .008, "rubber", (14, 8, 6)[lod])
    for x in POTS:
        for side in (-1, 1):
            # The bend terminates outside the central inspection sticker.
            offset = rng.uniform(.143, .164)
            distance = rng.uniform(.068, offset - .052)
            _dripper(m, x + side * offset, -side * distance, rng, -1., lod=lod)
        if lod < 2:
            m.tube([(x - .004, .063, -.089), (x + .004, .063, -.089)], .0094, "tray", 10)
            m.box((x, .054, -.097), (.009, .025, .018), "tray")
    # A shutoff valve at the supply end of the bay.
    m.tube([(-.958, .063, -.089), (-.933, .063, -.089)], .010, "ink", 8)
    m.tube([(-.946, .063, -.089), (-.946, .063, -.066)], .004, "metal")
    m.box((-.946, .063, -.067), (.024, .006, .009), "pipe")
    return m.finish()


def _riser():
    m = Mesh()
    # Keep the vertical supply beside the transverse 36 mm cleat. The
    # stainless straps reach back to the rear web of the upright.
    x = -.031
    m.tube([(x, .053, 0), (x, .053, 1.)], .007, "rubber", 10)
    m.tube([(x, .053, 0), (x, .053, .018)], .012, "duct", 10)
    for z in (.23, .72):
        m.tube([(x, .053, z), (x, .053, z + .006)], .0093, "metal", 12)
        m.box((-.024, .044, z + .003), (.020, .007, .006), "tray")
    return m.finish()


def _lamps(depth, lanes):
    levels = []
    for lod in range(3):
        m, wiring = _face("lamp"), Mesh()
        _lamp_bank(m, -1., 1., 0., 0, depth=depth, wiring=wiring, lod=lod, lanes=lanes)
        levels.append(m.finish())
    # The harness can be switched off without hiding the clips or emitting arcs.
    cable = _curve((-.965, .113, -.015), (-.922, .121, -.072),
                   (-.932, .041, -.084), (-.987, .056, -.046), 18)
    wiring.tube(cable, .0032, "rubber", 8)
    wiring.box((-.987, .056, -.046), (.018, .021, .024), "ink")
    wiring.tube([(-.987, .043, -.046), (-.987, .049, -.046)], .005, "metal", 10)
    return levels, m.lights, wiring.finish()


def _fan():
    """Turn the ventilator towards the header aisle and seat its duct on a cradle."""
    m = Mesh()
    _vent(m, 0., 0., 0.)
    front, ids = m.finish()
    front[:, :3] = front[:, [2, 1, 0]] * [.80, .80, -.80] + [-.258, 0, .185]
    front[:, 3:6] = front[:, [5, 4, 3]] * [1, 1, -1]
    m = Mesh()
    m.tube([(-.22, 0., .185), (-.041, 0., .185)], .153, "icefan", 32)
    m.tube([(-.043, 0., .185), (-.035, 0., .185)], .145, "inlet", 32)
    m.tube([(-.04, 0., .185), (-.012, 0., .185)], .063, "duct", 20)
    for y in (-.170, .170):
        m.box((-.153, y, .185), (.211, .019, .334), "icefan")
        for z in (.053, .317):
            m.tube([(-.263, y, z), (-.253, y, z)], .0052, "metal", 6)
    m.box((-.139, 0., .001), (.238, .405, .022), "tray")
    for y in (-.18, .18):
        m.box((-.132, y, -.062), (.264, .023, .104), "duct")
    rear, other = m.finish()
    return np.vstack((front, rear)), np.r_[ids, other + len(front)]


def rack_modules():
    """Yield unique assets. The layout defines the number of actual instances."""
    yield "deck", [_shelf()], {}
    yield "cap", [_shelf(True)], {}
    yield "end", [_end()], {}
    yield "fan", [_fan()], {}
    for label, height in (("post", 3.2), ("post05", .5), ("post01", .1)):
        yield label, [_column(height, lod, label == "post") for lod in range(3)], {}
    m = Mesh()
    _foot(m)
    yield "foot", [m.finish()], {}
    yield "cleat", [_bracket()], {}
    yield "tray", [_nursery_base()], {}
    for variant in range(3):
        suffix = "" if variant == 0 else f"-{variant}"
        yield "bed" + suffix, [_trough(variant, lod) for lod in range(3)], {}
        yield "irrigation" + suffix, [_feed(variant, lod) for lod in range(3)], {}
    yield "riser", [_riser()], {}
    for suffix, depth, lanes in BANKS:
        lamps, fixtures, wires = _lamps(depth, lanes)
        for index, fixture in enumerate(fixtures):
            fixture["outer"] = index == 0
        yield "lamp" + suffix, lamps, {"fixtures": fixtures}
        yield "power" + suffix, [wires], {}
