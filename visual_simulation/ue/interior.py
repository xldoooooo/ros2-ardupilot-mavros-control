"""Build presentation-only insulated walls, swing doors and utilities.
Work in metres with +X facing the room at the west end, -Y at the north side.
The Rig still owns all wall origins and collision envelopes.
"""

from math import pi

import numpy as np

from .hard_surface import Mesh, _unit

# Keep the two centre lines and clear inspection apertures of factory.grow.room.
_PANE = (.681, .819)
_PANE_Z = 1.79
_FACE = .063  # A 50 mm leaf sits behind its architrave, leaving room for the pull.
_SILL = .042  # The original 35 mm guide rails pass beneath the cut-down sample walls.


def _rectangle(x, y, z, width, height, radius):
    """Trace a rounded section anticlockwise from +X, with matching corner vertices."""
    quadrant = np.arange(4)[:, None]
    angles = ((quadrant + np.linspace(0, 1, 6)) * (pi / 2)).ravel()
    arc = np.column_stack((np.cos(angles), np.sin(angles)))
    centres = np.repeat([[1, 1], [-1, 1], [-1, -1], [1, -1]], angles.size // 4, axis=0)
    yz = (y, z) + centres * (np.array((width, height)) / 2 - radius) + radius * arc
    return np.column_stack((np.full(len(angles), x), yz))


def _join(m, a, b, tile, *, region=None):
    """Form rolled edges and deep reveals. Project flat faces once across the opening."""
    p = np.stack((a, np.roll(a, -1, 0), np.roll(b, -1, 0), b), axis=1)
    if region is None:
        m.quad(p, tile)
    else:
        y, z, width, height = region
        uv = .5 + (p[..., 1:] - (y, z)) / (width, -height)
        m.quad(p, tile, uv=uv)


def _cover(m, x, y, z, width, height, radius, depth, tile):
    """Press a shallow cover against an existing surface, rounding the exposed edge."""
    roll = min(.002, depth * .5, radius * .6)
    back = _rectangle(x, y, z, width, height, radius)
    lip = back + (depth - roll, 0, 0)
    face = _rectangle(x + depth, y, z, width - 2 * roll, height - 2 * roll, radius - roll)
    _join(m, back, lip, tile)
    _join(m, lip, face, tile)
    uv = .5 + (face[:, 1:] - (y, z)) / (width, -height)
    k = np.arange(len(face))
    fan = np.column_stack((np.full_like(k, len(k)), k, np.roll(k, -1)))
    m.add(np.vstack((face, face.mean(0))), (1, 0, 0), np.vstack((uv, (.5, .5))), tile, fan)


def _glazing(m, y):
    """Return the cut-out rim. Keep the pane, rolled retaining bead and gasket distinct."""
    w, h = _PANE
    origin = (_FACE - .008, y, _PANE_Z)
    glass = _rectangle(*origin, w, h, .044)
    # A shallow crown in the glass distorts the reflected light strips at grazing angles.
    rings = np.arange(1, 9)[:, None, None] / 8
    offsets = (glass - origin) * rings
    slope = offsets[..., 1:] * (2 / np.array(_PANE))
    surface = offsets + origin
    surface[..., 0] -= .0012 * np.square(slope).sum(axis=2)
    n = _unit(np.concatenate((np.ones_like(slope[..., :1]), slope * (.0048 / np.array(_PANE))), axis=2))
    uv = .5 + .5 * slope * (np.sign(y), -1)
    ids = np.arange(offsets.shape[0] * offsets.shape[1]).reshape(offsets.shape[:2])
    a, b = ids[:-1], ids[1:]
    c, d = np.roll(b, -1, 1), np.roll(a, -1, 1)
    sides = np.stack((a, b, c, a, c, d), axis=2)
    fan = np.column_stack((np.full_like(ids[0], ids.size), ids[0], np.roll(ids[0], -1)))
    m.add(np.vstack((surface.reshape(-1, 3), origin)), np.vstack((n.reshape(-1, 3), (1, 0, 0))),
          np.vstack((uv.reshape(-1, 2), (.5, .5))), "window", np.r_[sides.ravel(), fan.ravel()])
    # All dimensions are relative to the clear opening. The bead is proud of the door skin.
    edge = surface[-1]
    for excess, height, finish in ((0., .058, "rubber"), (.005, .063, "rubber"),
                                   (.008, .066, "wire"), (.011, .068, "metal"),
                                   (.017, .068, "duct"), (.021, .064, "metal"), (.022, _FACE, "rubber")):
        ring = _rectangle(height, y, _PANE_Z, w + 2 * excess, h + 2 * excess, .044 + excess)
        _join(m, ring, edge, finish)
        edge = ring
    return edge


def _pull(m, side):
    """Bend a continuous stainless handle into two gasketed sockets on the meeting stile."""
    y = side * .117
    points = [(_FACE + .008, y, .968)]
    for z, sign in ((1.001, -1), (1.269, 1)):
        t = np.linspace(0, pi / 2, 7)[::-sign]
        points.extend((.099 + .033 * np.sin(a), y, z + sign * .033 * np.cos(a)) for a in t)
        foot = z + sign * .033
        m.tube([(_FACE, y, foot), (.066, y, foot)], .027, "rubber", 20)
        m.tube([(.066, y, foot), (.075, y, foot)], .0245, "metal", 20)
    points.append((_FACE + .008, y, 1.302))
    m.tube(points, .014, "metal", 18, caps=False)
    if side > 0:
        m.tube([(_FACE, .058, 1.122), (.068, .058, 1.122)], .023, "wire", 20)
        m.tube([(.068, .058, 1.122), (.071, .058, 1.122)], .017, "metal", 20)
        m.box((.0713, .058, 1.122), (.0006, .003, .018), "ink")


def _hardware(m, side):
    """Mount the closer body to the leaf and its sliding arm to the fixed header."""
    _pull(m, side)
    for z in (.248, 1.329, 2.447):
        _cover(m, _FACE, side * .888, z, .049, .112, .005, .005, "metal")
        m.tube([(.090, side * .921, z - .057), (.090, side * .921, z + .057)], .011, "metal", 12)
        for dz in (-.044, .044):
            m.box((.081, side * .902, z + dz), (.026, .039, .016), "metal")
    _cover(m, _FACE, side * .689, 2.573, .278, .068, .010, .048, "duct")
    _cover(m, .111, side * .689, 2.573, .271, .062, .008, .003, "metal")
    m.box((.110, side * .487, 2.704), (.020, .638, .024), "wire")
    m.box((.123, side * .487, 2.706), (.006, .638, .018), "metal")
    m.tube([(.095, side * .772, 2.607), (.095, side * .772, 2.661)], .014, "wire", 12)
    m.tube([(.095, side * .772, 2.659), (.112, side * .415, 2.659)], .009, "metal", 10)
    m.tube([(.112, side * .415, 2.650), (.112, side * .415, 2.692)], .013, "wire", 12)


def _door(m, side):
    """Cut a 681 × 819 mm port into the skin with a rounded folded outside edge."""
    y = side * .460
    p = (y, (2.685 + _SILL) / 2, .905, 2.685 - _SILL)
    back = _rectangle(_FACE - .050, *p, .009)
    edge = back + (.047, 0, 0)
    skin = _rectangle(_FACE, *p[:2], p[2] - .006, p[3] - .006, .006)
    _join(m, back, edge, "duct")
    _join(m, edge, skin, "offwhite")
    _join(m, skin, _glazing(m, y), "tray", region=p)
    _cover(m, _FACE, y, .191, .879, .271, .008, .0025, "metal")
    for yy in (y - .417, y + .417):
        for z in (.077, .305):
            m.tube([(.0655, yy, z), (.067, yy, z)], .0045, "wire", 8)
    _hardware(m, side)


def _return_air(m):
    """Recess a two-bay extract grille with fixed 45 degree vanes at 3/4 inch pitch."""
    mid, pitch = 3.071, .01905
    h = 12 * pitch
    m.box((.092, 0, mid), (.008, 1.228, h + .008), "inlet")
    for side in (-1, 1):
        m.box((.116, side * .621, mid), (.044, .022, h + .04), "duct")
        m.box((.116, 0, mid + side * (h + .020) / 2), (.044, 1.220, .020), "duct")
        for dz in (-.087, .087):
            m.tube([(.138, side * .621, mid + dz), (.140, side * .621, mid + dz)], .004, "wire", 8)
    m.box((.114, 0, mid), (.036, .017, h), "duct")
    # Two banks share a narrow central mullion. The upright lip catches the ceiling light.
    for side in (-1, 1):
        a, b = sorted((side * .0085, side * .610))
        for j in range(12):
            low = mid - .5 * h + j * pitch
            m.quad([(.112, a, low + .018), (.112, b, low + .018),
                    (.130, b, low), (.130, a, low)], "duct")
            m.quad([(.130, a, low), (.130, b, low), (.130, b, low + .002), (.130, a, low + .002)], "metal")


def _services(m):
    """Use the original cabinet, cable penetrations and control box locations."""
    _cover(m, .089, -1.31, 1.81, .48, .64, .013, .048, "duct")
    _cover(m, .137, -1.31, 1.81, .468, .628, .009, .003, "ink")
    _cover(m, .140, -1.31, 1.81, .460, .620, .008, .005, "offwhite")
    m.quad([(.1453, -1.371, 1.82), (.1453, -1.249, 1.82), (.1453, -1.249, 1.942),
            (.1453, -1.371, 1.942)], "danger")
    m.tube([(.145, -1.117, 1.81), (.150, -1.117, 1.81)], .017, "metal", 12)
    for y in (-1.44, -1.39, -1.34):
        m.tube([(.113, y, 2.13), (.113, y, 3.415)], .012, "wire", 10)
        for low, high in ((2.13, 2.164), (3.396, 3.415)):
            m.tube([(.113, y, low), (.113, y, high)], .018, "metal", 6)
    # Terminate all three conduits at a covered junction on the plenum.
    m.box((.115, -1.39, 3.4475), (.057, .235, .065), "duct")
    _cover(m, .1435, -1.39, 3.4475, .223, .058, .005, .004, "metal")
    for z in (2.236, 2.83, 3.325):
        m.box((.108, -1.39, z), (.040, .162, .017), "duct")
    _cover(m, .089, 1.15, 1.53, .135, .180, .011, .045, "offwhite")
    _cover(m, .134, 1.15, 1.542, .103, .058, .006, .004, "inlet")
    _cover(m, .138, 1.15, 1.539, .084, .026, .004, .002, "ice")


def _bottom(m, x, depth, width, tile, sample):
    """Only the short mock-up has continuous tracks crossing the relocated threshold."""
    bands = [(-width / 2, width / 2)]
    if sample:
        # 45 mm rails centred 190 mm either side of the stripe. Give each 2.5 mm per side.
        bands = [(-width / 2, -.215), (-.165, .165), (.215, width / 2)]
    for a, b in bands:
        m.box((x, (a + b) / 2, .020), (depth, b - a, .040), tile)


def _wall(m, half, height, sample):
    """Carry the door set and utilities on a sandwich panel inside the original box."""
    _bottom(m, -.133, .034, 2 * half, "wall", sample)
    m.box((-.133, 0, (height + .040) / 2), (.034, 2 * half, height - .040), "wall")
    m.box((-.014, 0, (height + 2.685) / 2), (.204, 1.912, height - 2.685), "wall")
    # The full roof starts at the front of the wall proxy. Bridge the recessed
    # skin to the plenum and overlap the side returns by 2 mm to close the seam.
    m.box((.118, 0, height - .010), (.064, 2 * (half - .304), .020), "duct")
    for side in (-1, 1):
        y = side * (half + .956) / 2
        m.box((-.0135, y, height / 2), (.205, half - .956, height), "wall")
        # Fold the skirting into the jamb without carrying a ledge across the door.
        m.box((.092, y, .056), (.006, half - .956, .112), "duct")
        m.box((.093, y, .113), (.008, half - .956, .002), "metal")
        # Close the 61 mm setback where the end skin meets the side wall.
        m.box((.1195, side * (half - .142), height / 2), (.061, .284, height), "wall")
        m.box((.1195, side * (half - .295), height / 2), (.061, .022, height), "duct")
        m.box((.065, side * .938, 1.339), (.074, .042, 2.678), "duct")
        m.box((.105, side * .939, 1.339), (.006, .040, 2.678), "metal")
        m.box((.033, side * .914, 1.339), (.018, .006, 2.678), "rubber")
    m.box((.090, 0, 2.710), (.020, 1.920, .050), "duct")
    m.box((.034, 0, 1.363), (.026, .0148, 2.642), "rubber")
    m.box((.051, .0075, 1.363), (.010, .028, 2.637), "wire")
    _bottom(m, .014, .058, 1.836, "wire", sample)
    _return_air(m)
    _services(m)
    for side in (-1, 1):
        _door(m, side)


def _lining(m, length, height):
    """Press two shallow ribs into each metre of painted sheet between the sealed joints."""
    # A solid back and full-length channels take the lining right up to the plenum.
    m.box((0, .011, height / 2), (length, .278, height), "wall")
    m.box((0, -.139, height - .032), (length, .022, .064), "duct")
    m.box((0, -.139, .053), (length, .022, .106), "duct")
    m.box((0, -.138, .109), (length, .020, .006), "offwhite")

    # U, depth towards the aisle and outgoing finish from a recessed joint to mid-sheet.
    # The 4.5 mm crown folds back into the original 135 mm face on either side.
    rib = 1 / 3
    u, depth, finish = zip(
        (0, .131, "wire"), (.002, .131, "wire"), (.003, .137, "duct"),
        (.005, .138, "wall"), (.009, .138, "wall"), (.013, .135, "wall"),
        (.022, .135, "wall"), (rib - .022, .135, "duct"), (rib - .016, .1355, "duct"),
        (rib - .011, .1395, "offwhite"), (rib + .011, .1395, "duct"),
        (rib + .016, .1355, "duct"), (rib + .022, .135, "wall"),
    )
    u = np.r_[u, 1 - np.asarray(u[::-1])]
    depth = np.r_[depth, depth[::-1]]
    finish = np.array(finish + finish[-2::-1])

    # Keep the original half panels at both ends and the same factory.grow seam centres.
    count = round(length)
    panel = np.arange(count + 1)[:, None]
    x = np.clip(panel - .5 + u, 0, count)
    y = -depth - .00066 * np.sin(7.39 * panel) * np.sin(pi * u)**2
    i, j = np.nonzero(np.diff(x) > 0)
    corners = i[:, None], j[:, None] + [0, 1, 1, 0]
    faces = np.empty((len(i), 4, 3))
    faces[..., 0] = (x[corners] / count - .5) * length
    faces[..., 1] = y[corners]
    uv = np.empty((len(i), 4, 2))
    local = x[corners] - i[:, None] + .5
    uv[..., 0] = .04 + .92 * np.where(i[:, None] % 2, local, 1 - local)
    # Alternate the existing paint grain over four courses without drawing horizontal seams.
    for band in range(4):
        faces[..., 2] = .112 + (height - .176) / 4 * (band + np.array([0, 0, 1, 1]))
        uv[..., 1] = [.04, .04, .96, .96] if band % 2 else [.96, .96, .04, .04]
        for tile in np.unique(finish):
            selected = finish[j] == tile
            # Use the grey swatch for the flexible seal without its metal response.
            m.quad(faces[selected], tile, kind=0, uv=uv[selected])


def interior_meshes(hall, *, sample=False):
    """Return static wall meshes at their original pivots for presentation.build."""
    result = {}
    for part in hall.parts:
        if part.name not in ("west", "east", "north", "south"):
            continue
        xyz = hall.meshes[part.mesh][0][:, :3]
        length, width, height = map(float, np.ptp(xyz, axis=0))
        m = Mesh()
        if part.name in ("north", "south"):
            _lining(m, length, height)
        else:
            _wall(m, width / 2, height, sample)
        vertices, indices = m.finish()
        vertices[:, 2] -= part.center[2]
        if part.name in ("east", "south"):
            axis = 0 if part.name == "east" else 1
            vertices[:, [axis, axis + 3]] *= -1
            indices = indices.reshape(-1, 3)[:, ::-1].ravel()
        result[part.name] = vertices, indices
    return result
