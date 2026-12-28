"""Shared shelves and reversible aisle faces for the interactive factory.

Units are ENU metres. Decks are centred on the rack. Each aisle face starts
at y=0 and extends in +y, so the opposite face uses a half-turn about Z.
The shelf lip is z=0. Lamps have a separate pivot on the deck above them.
"""

from random import Random

import numpy as np

from ..factory.rig import Part
from . import soil
from .hard_surface import Mesh, _grid, _unit
from .industrial import (
    _Assembly, _channel, _cleat, _curve, _dripper, _end_plate, _fold, _lamp_bank, _LED_Y,
    _post_flanks, _pot, _slot_row, _splice, _sticker,
)

DEPTH = .70
HALF = DEPTH / 2
POTS = (-.75, -.25, .25, .75)
# Name suffix, half-depth and three tube axes. Diameter and deck drop are
# independent of the available width, even on a 450 mm nursery rack.
BANKS = (("", HALF, _LED_Y), ("-55", .275, (.016, .136, .256)),
         ("-50", .250, (.016, .1235, .231)), ("-45", .225, (.016, .111, .206)))


def _face(name):
    return _Assembly(Part(name, 0, np.zeros(3), 0, 0), 0., 0., formed=True)


def _shelf(top=False):
    """One shared cross section, with a continuous sole plate below both gutters."""
    m = Mesh(formed=True)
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
    m = Mesh(formed=True)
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


def _trough(variant, lod, mix=0):
    m = _face(f"strawberry-{variant}")
    _fascia(m, lod)
    rng = Random(219 + variant)
    forms = ((-.75, .25), (.75,), (-.25, .75))[variant]
    for index, x in enumerate(POTS):
        seed = [219 + variant, index, mix]
        if lod == 0:
            # Either two or three crowns can occupy each pot. Leave a strip of
            # substrate clear for both arrangements, including the module ends.
            roots = np.array([(x + i * .10, .175) for i in range(-2, 3)])
            _pot(m, x - .25, x + .25, .341, roots, rng, soil_seed=seed)
        else:
            m.box((x, .223, -.0535), (.476, .234, .087), "shell")
            soil.surface(m, np.array([x - .2355, .108]), np.array([x + .2355, .338]), seed, lod=lod, fed=True)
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


def soil_variants():
    """Keep the same tub mould, labels and irrigation style for each soil mix."""
    for variant, name in enumerate(("bed", "bed-1", "bed-2")):
        for mix in range(1, 4):
            yield f"{name}-soil-{mix}", [_trough(variant, lod, mix) for lod in range(3)], {}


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
    """West-facing circulation blower. All axial profiles are (x, radius) in mm."""
    m = Mesh(formed=True)
    axis = np.array([0., 0., .184])
    sides = 56
    angle = np.linspace(0, 2 * np.pi, sides + 1)
    radial = np.column_stack((np.zeros_like(angle), np.cos(angle), np.sin(angle)))
    along = np.array([1., 0., 0.])

    def turn(profile, tile, form):
        """Roll from the bore out to the shoulder, with arc-length UVs and smooth normals."""
        path = np.asarray(profile, dtype=float) * .001
        x, radius = path.T
        tangent = _unit(np.diff(path, axis=0))
        dx, dr = _unit(np.vstack((tangent[0], tangent[:-1] + tangent[1:], tangent[-1]))).T
        rings = radial[:, None, :]
        xyz = axis + along * x[:, None] + rings * radius[:, None]
        normal = rings * dx[:, None] - along * dr[:, None]
        length = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        uv = np.stack(np.meshgrid(angle / (2 * np.pi), length / length[-1], indexing="ij"), axis=2)
        m.add(xyz, normal, uv, tile, _grid(len(angle), len(path)), form=form)

    def span(section, low, high, tile):
        """Sweep one XZ quadrilateral in Y, allowing each edge to follow a round bore."""
        a = [(x, y, z) for (x, z), y in zip(section, np.broadcast_to(low, 4))]
        b = [(x, y, z) for (x, z), y in zip(section, np.broadcast_to(high, 4))]
        m.quad([a, b[::-1]] + [[a[i-1], b[i-1], b[i], a[i]] for i in range(4)], tile)

    # The dark cavity is seen only through six pitched slats in the white intake.
    turn([(-224, 56), (-265, 56), (-271, 58), (-274, 63), (-274, 84), (-272, 89),
          (-267, 92), (-224, 92)], "board",
         [(0, .77), (0, .52), (.18, .09), (.69, 0), (.37, 0), (.63, 0),
          (.18, 0), (0, .57)])
    m.tube([(-.224, 0, .184), (-.221, 0, .184)], .056, "inlet", sides)
    for z in axis[2] + np.arange(-5, 6, 2) * .009:
        blade = [(-.264, z - .0055), (-.244, z + .004), (-.244, z + .0055), (-.264, z - .004)]
        half = np.sqrt(.0564**2 - (np.asarray(blade)[:, 1] - axis[2])**2)
        span(blade, -half, half, "offwhite")

    # Pressed drum halves, including the narrow raised seam around the joint.
    turn([(-224, 92), (-223, 107), (-217, 125), (-205, 140), (-191, 151),
          (-175, 156), (-159, 157), (-156, 160), (-149, 160), (-146, 157),
          (-126, 154), (-110, 147), (-98, 134), (-90, 113), (-88, 89)], "icefan",
         [(0, .76), (0, .08), (.03, 0), (.06, 0), (.11, 0),
          (.05, 0), (0, .68), (.9, 0), (.86, 0), (0, .66),
          (.04, 0), (.07, 0), (.03, 0), (0, .06), (0, .57)])
    m.tube([(-.088, 0, .184), (-.024, 0, .184)], .089, "duct", sides)
    m.tube([(-.024, 0, .184), (-.013, 0, .184)], .063, "fan", 24)
    for out in radial[[6, 22, 34, 50]]:
        p = axis - .1525 * along
        m.tube([p + .159 * out, p + .163 * out], .004, "metal", 6)

    # Cable gland on top of the case and a short loop to the rear terminal box.
    m.tube([(-.131, 0, .335), (-.131, 0, .349)], .012, "rubber", 12)
    m.box((-.049, .018, .277), (.032, .044, .022), "wire")
    cable = _curve((-.131, 0, .348), (-.131, 0, .369),
                   (-.049, .018, .344), (-.049, .018, .287))
    m.tube(cable, .0045, "rubber", 8, caps=False)

    # A sheet-metal saddle seats on the tray and cradles the circular joint.
    y = np.r_[-.165, np.linspace(-.124, .124, 17), .165]
    top = np.r_[.018, .184 - np.sqrt(.16**2 - y[1:-1]**2), .018]
    front, rear = -.160, -.145
    for a, b, za, zb in zip(y, y[1:], top, top[1:]):
        m.quad([[(front, a, .015), (front, a, za), (front, b, zb), (front, b, .015)],
                [(rear, a, .015), (rear, b, .015), (rear, b, zb), (rear, a, za)],
                [(front, a, za), (rear, a, za), (rear, b, zb), (front, b, zb)]], "tray")
    m.quad([[(front, y[0], .015), (rear, y[0], .015), (rear, y[0], top[0]), (front, y[0], top[0])],
            [(front, y[-1], .015), (front, y[-1], top[-1]), (rear, y[-1], top[-1]), (rear, y[-1], .015)]],
           "tray")
    m.box((-.1525, 0, .0135), (.082, .350, .003), "metal")
    m.box((-.139, 0, .001), (.238, .405, .022), "tray")
    for side in (-1, 1):
        y = side * .18
        span([(-.252, -.026), (0., -.114), (0., -.010), (-.252, -.010)], y - .0115, y + .0115, "duct")
        for x in (-.179, -.126):
            m.tube([(x, side * .155, .015), (x, side * .155, .020)], .006, "metal", 6)
    return m.finish()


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
