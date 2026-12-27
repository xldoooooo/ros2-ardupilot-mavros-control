"""Build the GLB materials, berry atlas and metric epoxy floor.

The colour atlas is sRGB. The linear RGB atlas holds height (0.5 flat),
roughness and either leaf transmission, fruit scattering or LED lens coverage.
"""

from pathlib import Path

import cv2
import numpy as np

from ..factory.textures import crop_palette

TILE = 512  # 8 × 8 tiles make a 4096² atlas.
PAD = 0.025  # Original per-tile gutter in factory.blender.Mesh.quad.
UV = ((np.arange(TILE, dtype=np.float32) + 0.5) / TILE - PAD) / (1 - 2 * PAD)
FRUIT = ("ripe", "blush", "greenfruit", "whitefruit")
SKINS = 2  # Rows and columns of independent skins inside each fruit tile.
SKIN_PAD = SKINS * PAD  # Preserve the original gutter width in atlas texels.
CALYX = ("ply", "pallet")  # Reserved hall slots 18 and 19 for long and short sepals.
ZINC = ("post", "enamel", "panel", "shutter")  # Ordered as the four quadrants in equipment.png.
TUBS = ("shell", "carton5")  # Moulded PVC and the more exposed panels below the feed lines.
SLAB_PPM = 336  # Two metres per scan, just under 3 mm per texel.


def _noise(rng, columns, rows=None, *, xy=None):
    """Interpolate independent scales of mottling, wrapping across the fruit seam."""
    grid = rng.standard_normal((rows or columns, columns), dtype=np.float32)
    if xy is None:
        u, v = np.meshgrid(UV * columns, UV * len(grid))
    else:
        u, v = xy[0] * columns, xy[1] * len(grid)
    return cv2.remap(grid, u, v, cv2.INTER_CUBIC, borderMode=cv2.BORDER_WRAP)


def _mix(a, b, weight):
    t = np.clip(weight, 0, 1)[..., None]
    return (1 - t) * np.float32(a) + t * np.float32(b)


# The first five strips follow scans/pack.py. Values describe the pigment of
# young, shaded and older blades in sRGB, before the LED spectrum is applied.
FOLIAGE = {
    "foliar0": (57, 108, 52),
    "foliar1": (38, 74, 40),
    "foliar2": (94, 141, 57),
    "foliar3": (44, 91, 50),
    "oldleaf": (98, 104, 39),
}


def _scans(x, y):
    """Read matching colour, displacement and roughness, with no network dependency."""
    folder = Path(__file__).with_name("scans")
    rgb = cv2.imread(str(folder / "color.jpg"))
    data = cv2.imread(str(folder / "physical.png"), cv2.IMREAD_GRAYSCALE)
    equipment = cv2.imread(str(folder / "equipment.png"))
    names = (*FOLIAGE, "earth", "rust", "coir", "wood")
    if (rgb is None or rgb.shape != (len(names) * TILE, TILE, 3) or
            data is None or data.shape != (len(names) * TILE, 2 * TILE) or
            equipment is None or equipment.shape != (2 * TILE, TILE, 3)):
        raise ValueError(f"缺少或损坏的扫描材质，检查 {folder}")

    def layer(image):
        return cv2.remap(image, x * (image.shape[1] - 1), y * (image.shape[0] - 1), cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_REPLICATE).astype("f4")

    samples = {}
    for i, name in enumerate(names):
        span = slice(i * TILE, (i + 1) * TILE)
        height, rough = np.hsplit(data[span], 2)
        samples[name] = layer(rgb[span])[..., ::-1], layer(height) / 255, layer(rough) / 255
    steel = [tile for row in np.vsplit(equipment[:TILE], 2) for tile in np.hsplit(row, 2)]
    for name, image in zip((*ZINC, *TUBS), (*steel, *np.vsplit(equipment[TILE:], 2)), strict=True):
        tone, rough, height = cv2.split((layer(image) - 128) / 128)
        samples[name] = tone, height, rough
    return samples


def _leaf(name, scan, x, y, rng):
    """Separate the scanned vein relief from the blade curvature already in the mesh."""
    rgb, displacement, roughness = scan
    fleck = _noise(rng, 36)
    broad = _noise(rng, 7)
    mid = x - 0.5 + 0.0018 * np.sin(12 * y) + 0.0015 * broad
    rib = np.exp(-(mid / (0.0019 + 0.005 * y))**2)
    margin = np.minimum(np.abs(mid) * 2, 1)**9
    # Lateral veins have a pronounced narrow peak in the measured roughness.
    vascular = np.clip((roughness - cv2.GaussianBlur(roughness, (0, 0), 2)) * 20, 0, 1)
    vascular = np.maximum(vascular, rib)
    bundle = cv2.GaussianBlur(np.maximum(0, vascular - 0.22), (7, 7), 0.94)
    pigment = np.float32(FOLIAGE[name])
    reference = (142, 166, 62) if name == "oldleaf" else (115, 150, 67)
    colour = pigment + (rgb - np.float32(reference)) * np.float32([0.72, 0.74, 0.48])
    colour *= (1 + 0.048 * broad + 0.03 * fleck)[..., None]
    colour = _mix(colour, (170, 162, 70), margin * (0.10 + 0.045 * fleck))
    colour = _mix(colour, (145, 177, 86), 0.68 * bundle + 0.16 * vascular)
    if name == "oldleaf":
        # Keep the warm senescent tissue, but mute the dark lesions in this scan.
        colour = _mix(colour, (92, 71, 37), np.clip((78 - colour[..., 1]) / 55, 0, 0.68))
        relief = displacement - cv2.GaussianBlur(displacement, (0, 0), 12)
        height = 0.56 + 1.9 * relief - 0.077 * vascular - 0.16 * bundle - 0.05 * rib + 0.018 * fleck
        rough = 0.53 + 0.84 * (roughness - 0.37) + 0.034 * broad + 0.023 * fleck
        light = 0.5 - 0.22 * vascular - 0.11 * rib - 0.08 * bundle + 0.08 * margin + 0.03 * fleck
        rough += 0.12
        light *= 0.68
        return colour, height, rough, np.clip(light, 0.045, 0.75)

    def blur(a, sigma):
        return cv2.GaussianBlur(a, (0, 0), sigma)

    # On an 8-14 cm leaflet, isolate the 2-10 mm swell between veins from
    # the larger mesh curvature. Local RMS compensates for uneven scan depth.
    tissue = blur(displacement, 1.7) - blur(displacement, 19)
    rms = np.sqrt(blur(tissue * tissue, 24))
    swell = np.tanh(tissue / (0.006 + 0.89 * rms))
    # The broad trough follows each vascular bundle. Taper displacement
    # towards the tip and base as the UV island converges there.
    branches = np.clip(blur(bundle, 3.2) * 3.25, 0, 1)
    cell = np.tanh((blur(roughness, 1.2) - blur(roughness, 6)) / 0.019)
    body = np.clip(np.minimum(y, 1 - y) * 9, 0, 1)
    tissue_depth = 0.344 * swell - 0.159 * branches - 0.072 * cell + 0.021 * fleck
    height = 0.59 + body * (tissue_depth - 0.072 * rib - 0.076 * vascular)
    rough = 0.596 + 0.86 * (roughness - 0.37) + 0.027 * broad + 0.017 * fleck
    rough += 0.035 * branches - 0.039 * swell
    light = 0.521 - 0.133 * vascular - 0.116 * rib - 0.216 * branches
    light += 0.078 * margin + 0.019 * fleck - 0.052 * swell
    return colour, height, rough, np.clip(light, 0.045, 0.75)


def _vein_network(u, v, rng):
    """Trace the boundaries between neighbouring cells in the curved sepal."""
    sites = rng.uniform(0.09, 0.91, (32, 32, 2)).astype("f4")
    i, j = np.floor(u).astype("i4"), np.floor(v).astype("i4")
    # The gap between the two nearest sites vanishes along the fine vein.
    first = second = np.full_like(u, np.inf)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            a, b = sites[(j + dy) % 32, (i + dx) % 32].transpose(2, 0, 1)
            distance = (u - i - dx - a)**2 + (v - j - dy - b)**2
            second = np.minimum(second, np.maximum(first, distance))
            first = np.minimum(first, distance)
    return np.exp(-((np.sqrt(second) - np.sqrt(first)) / 0.116)**2)


def _calyx(name, scans, x, y, rng):
    """Rebuild the sepal veins at fruit scale while keeping scanned surface detail."""
    short = name == CALYX[1]
    rgb, displacement, roughness = scans["foliar2" if short else "foliar0"]
    broad = _noise(rng, 5, 9)
    fine = _noise(rng, 50, 100)
    mid = x - 0.5 + 0.003 * broad
    side = np.minimum(2 * np.abs(mid), 1)
    # The mesh narrows at both the tip and the attachment to the pedicel.
    width = np.maximum(np.sin(np.pi * y), 0)**0.77 * (0.84 + 0.27 * y)
    u = mid * (11 if short else 16) * (0.19 + 0.81 * width) + 0.17 * _noise(rng, 8, 14)
    v = y * (13 if short else 16) + 0.83 * side**2 + 0.16 * _noise(rng, 9, 12)
    network = _vein_network(u + 0.021 * fine, v, rng)
    rib = np.exp(-(mid / (0.008 + 0.011 * y))**2)
    lateral = np.zeros_like(x)
    for start in (0.23, 0.45, 0.67, 0.88):
        path = start - (0.09 + 0.22 * start) * side * (0.73 + 0.27 * side)
        path += rng.uniform(-0.065, 0.065) * mid + 0.004 * broad
        lateral = np.maximum(lateral, np.exp(-((y - path) / (0.007 - 0.003 * side))**2))
    root = np.exp(-((1 - y) / 0.29)**2)
    margin = np.exp(-((1 - np.abs(2 * x - 1)) / 0.034)**2)
    pigment = np.float32((85, 130, 42) if short else (51, 101, 37))
    colour = pigment + (0.62 * (rgb[..., 1] - 150) + 7 * broad + 3.2 * fine)[..., None]
    colour = _mix(colour, (158, 183, 65), 0.25 * root)
    veins = 0.62 * rib + 0.36 * lateral + (0.218 + 0.17 * root + 0.044 * broad + 0.035 * fine) * network
    colour = _mix(colour, (173, 194, 82), veins)
    colour = _mix(colour, (198, 210, 139), 0.56 * margin)
    tissue = displacement - cv2.GaussianBlur(displacement, (0, 0), 3)
    height = 0.5 + width * (0.042 * rib + 0.022 * lateral + 0.011 * network + 0.006 * fine + 0.70 * tissue)
    rough = 0.49 + 0.025 * broad + 0.018 * fine - 0.03 * network + 0.83 * (roughness - 0.375)
    light = 0.52 + 0.1 * margin - 0.17 * rib - 0.1 * lateral - 0.08 * network + 0.035 * fine
    return colour, height, rough, light


def _seed_layout(rng, variant=0):
    """Unroll a golden-angle spiral over the swollen shoulder and tapering nose."""
    count = (191, 162, 222, 204)[variant] + rng.integers(-6, 7)
    i = np.arange(count)
    # Approximate cumulative area along a typical receptacle. Space out
    # the last few turns and keep the sockets off the two collapsed poles.
    y = np.interp((i + .5) / count, (0, .09, .24, .56, .79, .93, 1),
                  (.035, .102, .21, .46, .68, .85, .967))
    a = 2 * np.pi * ((i * .38196601125 + rng.random()) % 1)
    drift = np.sin(2 * a + 7 * y) + .55 * np.sin(3 * a - 11 * y)
    x = (a / (2 * np.pi) + .009 * drift + rng.uniform(-.006, .006, count)) % 1
    y += (.015 * np.cos(a - 8 * y) + rng.uniform(-.009, .009, count)) * np.minimum(1, 6 * y * (1 - y))
    scale = np.sqrt(196 / count)
    taper = np.interp(y, (.03, .19, .5, .76, .97), (.64, 1, .98, .77, .45))
    size = scale * rng.uniform(.72, 1.16, count)
    width = .0105 * size / taper**.72
    length = .024 * size * rng.uniform(.86, 1.14, count) * np.sqrt(taper)
    # Cut through one kernel's centre, away from the other kernels. A
    # glancing cut through the edge of a dome leaves a sliver at the seam.
    gaps = np.abs(x[:, None] - x)
    clearance = np.minimum(gaps, 1 - gaps) / width
    np.fill_diagonal(clearance, np.inf)
    x = (x - x[clearance.min(axis=1).argmax()]) % 1
    tilt = .16 * drift + rng.uniform(-.36, .36, count)
    patch = np.sin(a * 3 + 9 * y + rng.uniform(0, 6)) + .6 * np.cos(a * 4 - 14 * y)
    tint = np.clip(.49 + rng.normal(0, .19, count) + .12 * drift + rng.uniform(-.09, .09), 0, 1)
    # Neighbours share some of the swelling, while seed colour, pocket
    # depth, width and the side where the lip fades are independent.
    # Soft limits avoid a plateau of identical floors in the deepest patches.
    depth = .63 + .51 * np.tanh(.30 + .74 * patch + rng.normal(0, .56, count))
    spread = rng.uniform(1.19, 1.60, count)
    skew = rng.uniform(-.28, .28, count)
    return np.column_stack((x, y, width, length, tilt, tint, depth, spread, skew))


def achene_positions(name, variant=0):
    """Shared socket records for the two atlases and the displaced mesh."""
    return _seed_layout(np.random.default_rng(854 + FRUIT.index(name) + 101 * variant), variant)


def socket_power(u, v, depth, spread, skew, *, slopes=False):
    """Squared depression and optional negative half derivatives in the seed frame."""
    a, b = np.tanh(u), np.tanh(v)
    x, y = u * (1 + skew * a), v * (1 + .13 * b)
    r = (x**2 + y**2) / spread**2
    power = depth**2 * np.exp(-2.12 * r**1.38)
    if not slopes:
        return power
    scale = 2.12 * 1.38 * power * r**.38 / spread**2
    dx = scale * x * (1 + skew * (a + u * (1 - a**2)))
    dy = scale * y * (1 + .13 * (b + v * (1 - b**2)))
    return power, dx, dy


def _pockets(x, y, rng=None, *, name=None, variant=0):
    """Stamp a tapering achene in each recessed socket, wrapping around the seam."""
    hollow, raised, kernel, gold = (np.zeros_like(x) for _ in range(4))
    positions = achene_positions(name, variant) if name else _seed_layout(rng, variant)
    for cx, cy, width, length, tilt, tint, depth, spread, skew in positions:
        # Bound each local evaluation by its support even across both UV gutters.
        dx, dy = 5.8 * width, 4 * length
        for centre in (cx, cx - 1, cx + 1):
            if centre + dx < x[0, 0] or centre - dx > x[0, -1]:
                continue
            left, right = np.searchsorted(x[0], (centre - dx, centre + dx))
            top, bottom = np.searchsorted(y[:, 0], (cy - dy, cy + dy))
            box = np.s_[top:bottom, left:right]
            v = (y[box] - cy) / length
            # Subtract before rounding the periodic copy of the centre.
            # Otherwise a float32 atlas can give the two half-kernels
            # different colours and normals at exactly U=0 and U=1.
            delta = np.subtract(x[box], centre, dtype=np.float64).astype(x.dtype, copy=False)
            u = delta / width + tilt * v
            # Blend neighbours in quadrature, as in fruit._dimples. A hard
            # maximum leaves a straight highlight between adjacent sockets.
            hollow[box] += socket_power(u, v, depth, spread, skew)
            # Slightly offset the pointed seed below the centre of its pocket.
            r = (u * (2.36 + 0.47 * v))**2 + ((v - 0.11) * 1.84)**2
            seed = np.clip((1.19 - r) / 0.38, 0, 1)
            seed = seed * seed * (3 - 2 * seed)
            dome = (np.sqrt(1 - 0.84 * np.minimum(r, 1)) - 0.4) / 0.6
            raised[box] = np.maximum(raised[box], dome * (1 - .19 * v) * (.26 + .54 * depth))
            kernel[box] = np.maximum(kernel[box], seed)
            # Faint longitudinal striations follow the tilted seed, not the fruit axis.
            fibre = np.cos(29 * (u * (1 + 0.2 * v) + 0.03 * v**2) + 31 * tint)
            tip = np.exp(-((u / 0.068)**2 + ((v - 0.555) / 0.12)**2))
            gold[box] = np.maximum(gold[box], (tint + 0.052 * fibre - 0.26 * tip) * seed)
    return np.sqrt(hollow), raised, kernel, gold


def _berry(name, x, y, rng, variant=0):
    """Separate the waxy skin and achene finishes across the ripening gradient."""
    bloom = _noise(rng, 23, 11, xy=(x, y))
    pores = _noise(rng, 320, 162, xy=(x, y))
    # Draw the same broad colour field before any resolution-specific detail.
    blush = _noise(rng, 7, 4, xy=(x, y))
    if x.shape[1] > TILE:
        pores += _noise(rng, 1232, 622, xy=(x, y)) * .84
    pit, dome, seed, gold = _pockets(x, y, name=name, variant=variant)
    # Broad, uneven colour fronts go around the fruit. The mesh rotates
    # and stretches this field with the sockets, including at the seam.
    taper = np.clip(np.minimum(y, 1 - y) * 8, 0, 1)
    angle = 2 * np.pi * (x % 1) + 2.4 * variant
    cheek = taper * (.68 * np.sin(angle + 3 * y) + .32 * blush)
    stage = y + .105 * cheek - .032 * bloom * taper
    shoulder = np.exp(-((stage - .045) / .18)**2)
    if name == "ripe":
        colour = _mix((143, 8, 25), (228, 44, 25), .48 + .37 * shoulder - .45 * cheek + .12 * bloom * taper)
        colour = _mix(colour, (235, 154, 74), shoulder**3 * (.32 - .30 * cheek + .09 * bloom * taper))
    elif name == "blush":
        # Let broad cheeks advance together. Fine mottling belongs to the
        # skin below, not to the position of the ripening front.
        advance = (.23, .28, .20, .18)[variant] * np.sin(angle + 1.15 * y + .57)
        advance += (.018, .016, .038, .014)[variant] * np.tanh(blush)
        stage = y + (-.31, -.03, -.10, .24)[variant] + np.sin(np.pi * np.clip(y, 0, 1)) * advance
        # One smooth ivory-to-red ramp with a broad rose tint in the middle.
        red = .5 + .5 * np.tanh(3.65 * (stage - .46))
        colour = _mix((220, 225, 174), (211, 34, 30), red)
        colour += (red * (1 - red))[..., None] * np.float32((120, 74, 88))
    elif name == "whitefruit":
        # Preserve the legacy tile ID. The larger unripe fruit are still
        # pale green throughout, including at the tip and on the lit side.
        colour = _mix((142, 180, 91), (189, 219, 137), .24 + .66 * stage + .13 * cheek)
    else:
        colour = _mix((117, 158, 71), (176, 206, 110), .18 + .6 * stage + .14 * cheek)
    # The narrow contact inside a pocket is darker than the raised flesh
    # between sockets. Keep this boundary separate from the dry kernel.
    # Fine, interrupted folds gather in the skin between groups of sockets.
    grain = _noise(rng, 117, 84, xy=(x, y))
    folds = np.exp(-9 * (grain + .11 * pores)**2) * np.clip(.5 + .34 * bloom, 0, 1) * taper
    rim = 9.48 * pit * np.maximum(0, 1 - pit)**3 * np.clip(.52 + .36 * grain, 0, 1)
    colour *= (1 + (.037 * bloom + .025 * pores) * taper + .031 * rim - .29 * pit**2
               - .055 * y**5 - .044 * folds)[..., None]
    # The cuticle scatters a little more light at pale groups of epidermal cells.
    cells = np.clip((pores - 1.55) * 1.2, 0, 1) * taper
    # Unpremultiply the pigment to avoid dark fringes at the contact line.
    tint = gold / np.maximum(seed, 0.09)
    if name in ("ripe", "blush"):
        colour = _mix(colour, (232, 146, 110), .24 * cells)
        achene = _mix((130, 32, 24), (182, 90, 42), tint / .52)
        achene = _mix(achene, (212, 164, 84), (tint - .48) / .36)
        achene = _mix(achene, (170, 166, 66), (tint - .84) / .16)
        if name == "blush":
            achene = _mix(achene, (171, 174, 81), (.59 - stage) * 1.35)
    else:
        colour = _mix(colour, (224, 221, 136), .16 * cells)
        achene = _mix((97, 119, 39), (197, 213, 116), tint)
    achene *= (.86 + .23 * dome - .037 * bloom + .035 * pores)[..., None]
    specks = np.clip(2 * pores - 4, 0, 1)
    achene = _mix(achene, (99, 61, 27), 0.37 * specks)
    colour = _mix(colour, achene, seed)
    # Near meshes displace the broad sockets. Retain a rounded lip and the
    # higher-frequency seed and cuticle relief under grazing light.
    # Break up identical rings of reflected light without painting highlights.
    height = .55 + (.021 * bloom + .006 * pores) * taper - .39 * pit + .172 * dome + .017 * rim
    height -= .022 * folds * (1 - seed)
    # Vary wax coverage over groups of cells. Limit the smoothest patches
    # so a bright emitter doesn't form a sharp white stripe around each pit.
    wax = (.034 * bloom + .017 * pores + .029 * blush + .021 * grain) * taper + .025 * folds
    rough = np.clip(.405 + wax, .34, .49) + .007 * rim + .018 * pit
    if name in ("greenfruit", "whitefruit"):
        rough += .085
    achene_rough = .46 + .011 * pores + .014 * bloom + .035 * specks
    rough += (achene_rough - rough) * seed
    light = .37 + (.027 * bloom + .014 * grain) * taper + .07 * shoulder + .077 * cells - .028 * folds
    return colour, height, rough, light * (1 - 0.84 * seed)


def _receptacle(x, y, rng):
    """Place small pistils in a spiral around the dome in botany._flower."""
    # V = 0.56 + 0.40 sin(phi). Unroll the cap onto a disk so the grain
    # converges to one point at V = 0.96 without forming radial streaks.
    fall = np.maximum(0, 0.96 - y)
    radius = 0.49 * fall / np.sqrt(fall + 0.004)
    angle = np.pi * 2 * x
    xy = (radius * np.cos(angle), radius * np.sin(angle))
    # Roughly half the disk is visible on the front of the receptacle.
    i = np.arange(418)
    phi = i * np.pi * (3 - np.sqrt(5)) + rng.uniform(-0.018, 0.018, len(i))
    radial = np.sqrt((i + 0.5) / len(i))
    dots = np.zeros((TILE, TILE), "f4")
    center, span = (TILE - 1) / 2, TILE - 12
    u = np.rint(center + 0.5 * span * radial * np.cos(phi)).astype(int)
    v = np.rint(center + 0.5 * span * radial * np.sin(phi)).astype(int)
    dots[v, u] = rng.uniform(0.68, 1.0, len(i))
    dome = cv2.GaussianBlur(dots, (0, 0), 4.1) * 142
    cells = cv2.remap(dome, center + span * xy[0], center + span * xy[1], cv2.INTER_LINEAR)
    fine = _noise(rng, 170, xy=xy)
    grains = np.clip(0.22 + 0.69 * cells + 0.08 * fine, 0, 1)
    colour = _mix((180, 116, 16), (247, 198, 44), grains)
    # The bases of the filaments use the bottom third of the UV range.
    colour = _mix(colour, (238, 207, 113), 1 - 3 * y)
    return colour, 0.36 + 0.25 * grains + 0.026 * fine, 0.61 + 0.04 * fine, 0.16


def _flower(name, x, y, rng):
    """Paint vascular streaks along the organ instead of across the UV seam."""
    if name == "bud":
        return _receptacle(x, y, rng)
    fine = _noise(rng, 220)
    if name == "stalk":
        # U follows the stem. Seven rolling bundles run along the petiole.
        fibre = _noise(rng, 7, 33)
        bundles = _noise(rng, 4, 7)
        rib = (0.5 + 0.5 * np.cos(2 * np.pi * (7 * y + 0.055 * bundles)))**2
        tint = 0.29 + 0.12 * fibre + 0.13 * bundles + 0.29 * rib + 0.045 * fine
        colour = _mix((79, 122, 31), (166, 202, 81), tint)
        # Individual trichome strips pick up a paler, translucent fibre at (0, 0).
        hair = np.exp(-(x**2 + np.minimum(y, 1 - y)**2) / 0.00007)
        colour = _mix(colour, (184, 212, 135), hair)
        height = 0.48 + 0.091 * rib + 0.027 * fibre + 0.008 * fine
        return colour, height, 0.55 + 0.037 * fibre + 0.1 * hair, 0.34 + 0.37 * hair
    folds = _noise(rng, 8, 3)
    veins = _noise(rng, 21, 3)
    centre = np.exp(-((1 - y) * 3.1)**2)
    crease = np.maximum(0, veins - 0.3)
    colour = _mix((216, 217, 204), (188, 165, 52), centre * (0.52 + 0.23 * veins))
    colour += (4 * folds - 6.4 * crease + 1.4 * fine)[..., None]
    taper = np.clip(5 * np.minimum(y, 1 - y), 0, 1)
    relief = 0.51 + (0.059 * folds - 0.030 * crease + 0.006 * fine) * taper
    return colour, relief, 0.52 + 0.023 * folds, 0.64 - 0.21 * centre - 0.058 * crease


def _carbon(x, y, rng):
    """Two-over, two-under 2.8 mm twill under clear resin on a 64 mm UV island."""
    u = (x + y) * 16 + 0.021 * _noise(rng, 8)
    v = (x - y) * 16 + 0.021 * _noise(rng, 8)
    warp = (np.floor(u) + np.floor(v)) % 4 < 2
    across = np.where(warp, u, v)
    tow = np.sin(np.pi * (across % 1))**0.42
    fibres = 0.62 * np.sin(12 * np.pi * across) + 0.38 * _noise(rng, 358)
    level = 23 + (17 + 29 * warp + 5 * fibres) * tow
    colour = level[..., None] * np.float32([0.96, 0.99, 1.06])
    height = 0.44 + 0.13 * tow + 0.013 * fibres
    rough = 0.41 - 0.13 * tow + 0.068 * warp + 0.021 * fibres
    return colour, height, rough, 0


# Base colour (sRGB) and roughness. Metal directions follow the UV islands
# milled in airframe.py. Shading and reflections are evaluated by UE.
FINISH = {
    "metal": ((184, 187, 188), 0.29),
    "wire": ((91, 96, 100), 0.39),
    "ink": ((53, 56, 59), 0.48),
    "rubber": ((29, 31, 33), 0.73),
    "pipe": ((176, 40, 28), 0.32),
    "shell": ((216, 215, 205), 0.51),
    "offwhite": ((204, 206, 198), 0.46),
    "tray": ((220, 221, 212), 0.38),
    "duct": ((176, 180, 177), 0.47),
    "patina": ((198, 196, 181), 0.57),
    "supply": ((43, 44, 38), 0.57),
    "fan": ((77, 81, 83), 0.45),
    "inlet": ((28, 31, 32), 0.72),
}
AIRCRAFT = {
    "steel": ((41, 70, 74), 0.54),
    "safety": ((185, 94, 39), 0.30),
    "battery": ((66, 71, 74), 0.44),
    "fan": ((158, 160, 163), 0.40),
    "camera": ((13, 20, 29), 0.08),
}
HALL = {
    "rubber": ((48, 51, 53), 0.47),
    "wall": ((210, 217, 219), 0.48),
    "board": ((218, 220, 214), 0.34),  # 44 mm PVC fruit support.
}


def _finish(name, material, rng):
    """Vary grain direction on machined alloy, polymer, paint and elastomer."""
    base, rough = material
    if name == "camera":
        return np.broadcast_to(np.float32(base), (TILE, TILE, 3)), 0.5, rough, 0
    brushed = name in ("metal", "wire", "safety")
    grain = _noise(rng, 8 if brushed else 368, 416)
    wear = _noise(rng, 12)
    value = (0.042 if brushed else 0.023) * grain + 0.012 * wear
    colour = np.float32(base) * (1 + value[..., None])
    height = 0.5 + (0.084 if name == "rubber" else 0.042) * grain
    finish = rough + 0.033 * grain + 0.016 * wear
    if name == "wall":
        # Long paint flow on the insulated panels. The seams are geometry.
        flow = _noise(rng, 94, 4)
        colour += (2.4 * flow)[..., None]
        height += 0.054 * flow
        finish += 0.029 * flow
    elif name == "shell":
        peel = _noise(rng, 154, 81)
        height += 0.1 * peel
        finish += 0.06 * peel
    elif name == "board":
        # Shallow traces left by extrusion run along U on a 333 × 138 mm patch.
        stria = _noise(rng, 7, 174)
        seam = np.exp(-((UV[:, None] - 0.648) / 0.005)**2)
        colour += (2.3 * stria - 5 * seam)[..., None]
        height += 0.053 * stria + 0.21 * seam
        finish += 0.042 * stria + 0.021 * wear
    return colour, height, finish, 0


def _slot_wear(x, y):
    """Fall off over ~2 mm around the two mirrored keyholes in each 50 mm band."""
    # Distance to the actual sheared edges of industrial._slot_row, measured in mm.
    u, v = np.abs((x - 0.5) * 80), y * 100 % 50
    row = (20, 22, 29, 32, 39, 40)
    inner = np.interp(v, row, (9, 7, 7, 11, 11, 12))
    outer = np.interp(v, row, (13, 15, 15, 15, 15, 14))
    dx = np.maximum(np.maximum(inner - u, u - outer), 0)
    dy = np.maximum(np.maximum(20 - v, v - 40), 0)
    return np.exp(-(dx**2 + dy**2) / 2.1).astype("f4")


def _steel(name, scan, rust, x, y, rng):
    """Reflective zinc grains, local tool wear and the less reflective painted beam."""
    tone, height, rough = scan
    if name == "shutter":
        peel = _noise(rng, 241, 138)
        coat = np.float32((180, 186, 188)) + (19 * tone + 2.6 * peel)[..., None]
        return coat, 0.5 + 0.19 * height + 0.043 * peel, 0.48 + 0.112 * rough + 0.03 * peel, 0

    crystal = cv2.GaussianBlur(tone, (0, 0), 1.7)
    colour = np.float32((187, 193, 198)) + (22 * tone + 14 * crystal)[..., None]
    relief = 0.51 + 0.52 * height + 0.044 * crystal
    finish = 0.36 + 0.17 * rough + 0.042 * (name != "post")
    if name != "panel":
        wear = _slot_wear(x, y)
        oxide = rust[0]
        exposed = np.clip((oxide[..., 0] - oxide[..., 2]) / 70 + 0.30 - 0.42 * tone, 0, 1)
        # The cut edges themselves have separate geometry and material islands.
        bloom = wear * exposed * (0.74 if name == "enamel" else 0.32)
        colour = _mix(colour, oxide * np.float32((0.72, 0.64, 0.52)), bloom)
        relief -= 0.17 * bloom
        finish += 0.24 * bloom - 0.09 * wear * (1 - exposed)
    return colour, relief, finish, 0


def _pvc(name, scan, y, rng):
    """Scale the scanned mineral runs to the wall under the rolled tub rim."""
    tone, height, rough = scan
    aged = name == "carton5"
    base = (205, 202, 191) if aged else (213, 212, 202)
    streak = cv2.GaussianBlur(tone, (0, 0), 2.2, sigmaY=14)
    edge = 1 - np.clip(y, 0, 1)
    line = np.exp(-((edge - 0.051 + 0.012 * _noise(rng, 16, 2)) / 0.031)**2)
    flow = np.clip(edge + 0.24 * _noise(rng, 12, 3) + 0.21, 0.16, 1)
    if aged:
        # Tank runs are longer than the exposed tub. Keep the scanned fine
        # cracks, but let each mineral trail dry at a different distance.
        reach = 0.48 + 0.25 * _noise(rng, 9, 1) + 0.048 * _noise(rng, 37, 7)
        feed = np.clip(0.62 + 0.42 * _noise(rng, 9, 2), 0.08, 1)
        running = np.clip((reach - y) * 3.7, 0, 1) * feed
        fade = (1 - running) * streak
        tone = tone - 0.92 * fade
        rough = rough + 0.6 * fade
        flow *= running
        tide = np.exp(-((reach - y) / 0.022)**2)
        line = feed * (line + 1.1 * tide * np.clip(-streak, 0, 1))
    stain = np.clip(-streak - 0.06, 0, 1) * flow
    stain = (stain + 0.24 * line) * (0.51 if aged else 0.32)
    colour = _mix(np.float32(base) + (17 * tone)[..., None], (126, 100, 69), stain)
    return colour, 0.5 + 0.79 * height + 0.14 * stain, 0.39 + 0.19 * rough + 0.23 * stain, 0


def _weathering(name, rust, y, rng):
    """Use a scanned oxide pattern at exposed fasteners and protected paint elsewhere."""
    rgb, relief, roughness = rust
    grain, scuff = _noise(rng, 235), _noise(rng, 17)
    base = np.float32([187, 191, 190]) + (2.5 * grain + 3.2 * scuff)[..., None]
    burn = (rgb[..., 0] - rgb[..., 2]) / 145
    if name == "carton4":
        mask = np.clip(1.8 * burn + 0.29 * scuff + 0.17 * grain + 0.27, 0, 1)
    elif name == "carton7":
        mask = np.clip((burn - 0.39) * 1.5 + 0.125 * scuff, 0, 1)
    else:
        # Minor chipping concentrates along folded flanges.
        edge = np.minimum(y, 1 - y)
        mask = np.clip(1.21 * burn + 0.17 * scuff - 0.51 - 4 * edge, 0, 1)
    oxide = rgb * np.float32([0.62, 0.49, 0.41]) + (7.5 * grain)[..., None]
    colour = _mix(base, oxide, mask)
    rough = roughness + 0.032 * grain + 0.23 * mask
    return colour, 0.51 + 0.88 * (relief - 0.5) - 0.14 * mask + 0.045 * grain, rough, 0


def _substrate(name, scans, rng):
    """Blend fibrous matter and soil. Water collects below the highest loose grains."""
    if name == "bin":
        # Individual perlite particles have their own angular mesh.
        pores = _noise(rng, 26) + 0.55 * _noise(rng, 108)
        colour = np.float32([166, 155, 135]) + (13 * pores)[..., None]
        return colour, 0.47 + 0.14 * pores, 0.72 + 0.046 * pores, 0
    if name == "wrap":
        fibre = _noise(rng, 8, 135) + 0.52 * _noise(rng, 23, 237)
        colour = _mix((87, 49, 21), (184, 132, 70), 0.55 + 0.31 * fibre)
        return colour, 0.5 + 0.093 * fibre, 0.62 + 0.079 * fibre, 0
    if name == "wood":
        rgb, height, rough = scans["wood"]
        return rgb * np.float32([1.19, 1.14, 1.18]), 0.5 + 2.2 * (height - 0.71), rough - 0.24, 0

    soil, bed, _ = scans["earth"]
    fibre, pile, rough = scans["coir"]
    chips, bark, _ = scans["wood"]
    grain = pile - cv2.GaussianBlur(pile, (0, 0), 18)
    relief = grain + 0.52 * (bed - cv2.GaussianBlur(bed, (0, 0), 21))
    mulch = np.clip(8 * (bark - 0.75) + 0.25 * _noise(rng, 14), 0, 1)
    wet = np.clip(0.41 - 5.5 * relief - 0.68 * mulch, 0, 1)
    colour = _mix(0.26 * soil + 0.74 * fibre, chips, mulch) * (1 - 0.25 * wet[..., None])
    return colour, 0.47 + 2.2 * relief + 0.2 * mulch, rough + 0.08 - 0.38 * wet, 0


def _window(x, y, rng):
    """Reflect the aisle off the polished face of a frosted inspection pane."""
    # Signed distance in mm to the 681 × 819 opening with 44 mm corner radii.
    w = np.abs(x - 0.5) * 681 - (681 / 2 - 44)
    h = np.abs(y - 0.5) * 819 - (819 / 2 - 44)
    edge = 44 - np.minimum(np.maximum(w, h), 0) - np.hypot(np.maximum(w, 0), np.maximum(h, 0))
    seal = np.clip((6 - edge) * 0.5, 0, 1)
    grain = _noise(rng, 277)
    haze = _noise(rng, 8)
    runs = _noise(rng, 131, 8)
    # Condensation gathers at the cooler bead. Vertical tracks interrupt the dry residue.
    band = np.exp(-np.maximum(edge, 0) / 43)
    film = np.clip((0.62 + 0.15 * haze + 0.18 * runs + 0.075 * grain) * band, 0, 1)
    bottom = np.clip((y - 0.75) * 4, 0, 1)
    tide = np.exp(-((edge - 16 - 4 * haze - 1.3 * runs) / 4)**2) * (0.23 + 0.77 * bottom)
    tracks = np.clip(runs - 0.74, 0, 1) * np.sqrt(band) * np.clip(0.68 + 0.31 * haze, 0, 1)
    frost = 1.5 * grain + 1.4 * haze + (34 * film + 14 * tide + 9 * tracks)
    glass = np.float32([75, 87, 85]) + frost[..., None]
    # Finish.ush allows lower roughness on this tile alone. All highlights come from the scene.
    rough = 0.055 + 0.006 * haze + 0.003 * grain + (0.254 * film + 0.10 * tide - 0.105 * tracks)
    height = 0.5 + 0.14 * seal + 0.008 * grain + (0.02 * film + 0.021 * tide + 0.048 * tracks)
    return _mix(glass, (44, 49, 49), seal), height, np.maximum(0.052, rough) + 0.19 * seal, 0


def _label(rng):
    """Faded inspection form printed on a 100 × 60 mm pot sticker."""
    form = np.zeros((TILE, TILE), "u1")
    cv2.rectangle(form, (28, 34), (484, 478), 110, 3)
    cv2.rectangle(form, (28, 34), (484, 114), 180, -1)
    for row in range(153, 450, 39):
        cv2.line(form, (30, row), (482, row), 106, 2)
        for start in (48, 230):
            stop = start + rng.integers(40, 132)
            cv2.line(form, (start, row - 18), (stop, row - 18), 153, 7)
    for col in (202, 376):
        cv2.line(form, (col, 112), (col, 477), 122, 3)
    fade = np.clip(0.76 + 0.18 * _noise(rng, 8) + 0.13 * _noise(rng, 46), 0, 1)
    colour = _mix((206, 210, 200), (40, 104, 122), form * fade / 255)
    return colour, 0.5 + 0.017 * _noise(rng, 245), 0.66 - 0.14 * fade, 0


def _serial():
    """A 38 × 12.5 mm simulated inventory sticker, independent of the site tags."""
    # Code 39 bar/space widths for *SIM-02* including start/stop sentinels.
    codes = ("121121211", "112111221", "112112211", "212111121",
             "121111212", "111221211", "112211112", "121121211")
    print_mask = np.zeros((168, TILE), "u1")
    x = 50
    for i, digit in enumerate("1".join(codes)):
        width = 4 * int(digit)
        if i % 2 == 0:
            print_mask[23:96, x:x + width] = 255
        x += width
    cv2.putText(print_mask, "SIM-02", (183, 139), cv2.FONT_HERSHEY_SIMPLEX, 1.25, 242, 3, cv2.LINE_AA)
    ink = cv2.resize(print_mask, (TILE, TILE)).astype("f4") / 255
    return _mix((193, 195, 189), (32, 35, 38), ink), 0.5, 0.54, 0


def _battery_label():
    """A 46 × 18 mm side label on the pack, without branding or a claimed rating."""
    mask = np.zeros((200, TILE), "u1")
    cv2.rectangle(mask, (26, 24), (486, 176), 94, 2, cv2.LINE_AA)
    cv2.rectangle(mask, (66, 59), (279, 141), 242, 5, cv2.LINE_AA)
    cv2.rectangle(mask, (280, 81), (291, 119), 242, -1)
    for x in (105, 241):
        cv2.line(mask, (x - 14, 100), (x + 14, 100), 234, 6, cv2.LINE_AA)
    cv2.line(mask, (241, 86), (241, 114), 234, 6, cv2.LINE_AA)
    bolt = np.int32([(179, 69), (152, 104), (171, 104), (163, 131), (194, 95), (174, 95)])
    cv2.fillPoly(mask, [bolt], 234, cv2.LINE_AA)
    triangle = np.int32([(392, 52), (445, 141), (339, 141)])
    cv2.polylines(mask, [triangle], True, 228, 5, cv2.LINE_AA)
    cv2.line(mask, (392, 85), (392, 108), 242, 7, cv2.LINE_AA)
    cv2.circle(mask, (392, 123), 5, 242, -1, cv2.LINE_AA)
    ink = cv2.resize(mask, (TILE, TILE)).astype("f4") / 255
    return _mix((55, 60, 63), (177, 184, 183), ink), 0.5, 0.56 - 0.11 * ink, 0


def _diodes(x, y):
    """A 200 × 22 mm diffuser section over sixteen chips. UE drives their emission."""
    pitch = 16 * x
    dx, dy = np.abs(pitch % 1 - 0.5) * 12.5, np.abs(y - 0.5) * 22
    face = (dx**6 + dy**6)**(1 / 6)
    lens = np.clip(3.5 - face, 0, 1)
    pink = np.floor(pitch) % 8 == 3
    # Diffusion beyond a pink chip fades to neutral at half the 12.5 mm pitch.
    halo = np.clip((6.25 - np.hypot(dx, dy)) / 3.25, 0, 1)
    halo = halo**2 * (3 - 2 * halo)
    chip = _mix((249, 249, 246), (245, 133, 160), pink * np.maximum(lens, halo))
    field = 0.22 + 0.78 * np.exp(-(dy / 8.6)**4)
    colour = _mix((125, 128, 126), chip, 0.81 * lens + 0.19 * field)
    return colour * field[..., None], 0.51 + 0.036 * lens, 0.31, lens


def _ceiling(x, rng):
    """Three metre-long painted panel widths per bay, with recessed sealed joints."""
    dist = np.abs((3 * x + 0.5) % 1 - 0.5)
    seam = np.clip((0.009 - dist) / 0.006, 0, 1)
    grain = _noise(rng, 320)
    paint = 2.5 * _noise(rng, 16, 4) + 1.7 * grain - 46 * seam
    colour = np.float32((185, 190, 188)) + paint[..., None]
    return colour, 0.51 - 0.33 * seam + 0.012 * grain, 0.49 + 0.16 * seam + 0.032 * grain, 0


def _write(output, role, fine, relief):
    """Write only finished material pairs to the selected export directory."""
    output.mkdir(parents=True, exist_ok=True)
    for kind, image in (("fine", fine), ("relief", relief)):
        path = output / f"{role}-{kind}.png"
        if not cv2.imwrite(str(path), image, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
            raise OSError(f"无法写入材质图集 {path}")


def _maps(patch, height, rough, light):
    """OpenCV writes BGR. On disk R is height and B carries light transmission."""
    colour = np.clip(patch[..., ::-1], 0, 255).astype("u1")
    relief = np.empty_like(colour)
    for channel, value in enumerate((light, rough, height)):
        relief[..., channel] = np.rint(np.clip(value, 0, 1) * 255)
    return colour, relief


def _concrete(rng, width, height):
    """Blend shifted and quarter-turned scans so no long run repeats every two metres."""
    path = Path(__file__).with_name("scans") / "epoxy.png"
    tile = cv2.imread(str(path))
    if tile is None or tile.shape != (2 * SLAB_PPM, 2 * SLAB_PPM, 3):
        raise ValueError(f"缺少或损坏的地面扫描材质，检查 {path}")
    side = len(tile)
    overlap = side // 6
    fade = np.minimum(np.arange(side, dtype="f4") / overlap, 1)
    field = np.zeros((height, width, 3), "u1")
    for y in range(0, height, side - overlap):
        for x in range(0, width, side - overlap):
            sample = np.rot90(tile, rng.integers(4))
            sample = np.roll(sample, rng.integers(side, size=2), axis=(0, 1))
            patch = field[y:y + side, x:x + side]
            h, w = patch.shape[:2]
            weight = np.ones((h, w), "f4")
            if x:
                weight *= fade[:w]
            if y:
                weight *= fade[:h, None]
            patch[:] = cv2.blendLinear(patch, sample[:h, :w], 1 - weight, weight)
    return field


def refine_slab(output: Path, scene):
    """Retain each site's floor colour difference and leave light spill to UE."""
    source = cv2.imread(str(output / "slab.jpg"))
    if source is None:
        raise ValueError(f"缺少或损坏的地面底图，检查 {output / 'slab.jpg'}")
    crop = scene["world"]["crop"]
    xmin, ymin, xmax, ymax = scene["background"]["bounds"]
    edge = crop["aisle_width_m"] / 2
    # The outer fifth of the original slab is clear of tracks and baked light.
    pigment = source[:max(1, len(source) // 5)].mean(axis=(0, 1))[::-1].astype("f4")
    # The reference JPG includes ambient illumination. Use the cooler, darker
    # blue-grey of the epoxy itself for the directly lit presentation surface.
    pigment *= np.float32((0.70, 0.76, 0.80))
    rng = np.random.default_rng(crop["seed"])
    width = min(12288, round((xmax - xmin) * SLAB_PPM))
    height = round((ymax - ymin) * SLAB_PPM)
    scan = _concrete(rng, width, height)
    fine, relief = np.empty_like(scan), np.empty_like(scan)
    # A slow field breaks up the roller tracks. Water collects along the beds.
    def variation(rows, cols):
        values = rng.standard_normal((height // rows + 1, width // cols + 1), dtype="f4")
        return cv2.resize(values, (width, height), interpolation=cv2.INTER_CUBIC)

    stains = variation(33, 60)
    stains += 0.44 * variation(9, 13)
    runoff = variation(28, 95)
    y = np.abs(ymax - (np.arange(height, dtype="f4")[:, None] + 0.5) * (ymax - ymin) / height)
    x = xmin + (np.arange(width, dtype="f4") + 0.5) * (xmax - xmin) / width
    # Work in strips to limit peak export memory. R, G, B in the scan hold
    # luminance, roughness and height. The output uses the usual UE channels.
    for start in range(0, width, 1024):
        area = np.s_[:, start:start + 1024]
        disp, rough, luma = cv2.split(scan[area].astype("f4"))
        wear = stains[area]
        grain = (luma - 65) / 9
        track = np.exp(-((y - 0.19 + 0.004 * wear) / 0.024)**4) * np.clip(0.7 + 0.21 * grain, 0, 1)
        # Match the original 9 mm joints on a 2.8 m pitch, including their origin.
        dx = np.abs((x[start:start + 1024] - 0.0045 + 1.4) % 2.8 - 1.4)
        joint = np.clip((0.006 - dx + 0.00075 * grain) / 0.003, 0, 1)
        # Short smooth pools beside the feed lines, with darker porous joints.
        distance = np.abs(y - (edge - 0.071))
        water = 0.81 * runoff[area] + 0.48 * wear + 0.105 * grain - 0.77 - distance / 0.165
        wet = np.clip(water * 4.5, 0, 1)
        tide = np.exp(-((water + 0.08) / 0.108)**2)
        seal = np.exp(-(dx / 0.014)**2) * np.clip(0.6 + 0.18 * wear, 0, 1)
        tone = 6.7 * grain + 2.4 * wear - 11 * track - 28 * joint - 11 * seal - 22 * wet + 7 * tide
        colour = pigment + tone[..., None]
        surface = 0.51 + (0.027 * (disp - 151) + 0.017 * grain) * (1 - 0.9 * wet) - 0.39 * joint
        finish = 0.56 + 0.013 * (rough - 173) - 0.11 * track + 0.13 * joint - 0.34 * wet
        fine[area], relief[area] = _maps(colour, surface, finish, 0)
    _write(output, "slab", fine, relief)


def _skin_tile(name, width, height):
    """Pack matching layouts in the existing slot, supersampling the small atlas."""
    w, h = width // SKINS, height // SKINS
    fine = np.empty((height, width, 3), "u1")
    relief = np.empty_like(fine)
    u, v = [((np.arange(n, dtype="f4") + .5) / n - SKIN_PAD) / (1 - 2 * SKIN_PAD)
            for n in (max(TILE, w), max(TILE, h))]
    x, y = np.meshgrid(u, v)
    for variant in range(SKINS**2):
        row, col = divmod(variant, SKINS)
        box = np.s_[row * h:(row + 1) * h, col * w:(col + 1) * w]
        rng = np.random.default_rng(802 + tuple(crop_palette()).index(name) + 101 * variant)
        maps = _maps(*_berry(name, x, y, rng, variant))
        for dest, layer in zip((fine, relief), maps):
            dest[box] = cv2.resize(layer, (w, h), interpolation=cv2.INTER_AREA) if w < TILE else layer
    return fine, relief


def refine_berries(output: Path):
    """Export the four skin tiles in the fixed FRUIT order used by the UE importer."""
    width, height = 4096, 2048  # Near the shoulder the circumference is ~2× the fruit height.
    fine = np.empty((2 * height, 2 * width, 3), "u1")
    relief = np.empty_like(fine)
    for i, name in enumerate(FRUIT):
        row, col = divmod(i, 2)
        box = np.s_[row * height:(row + 1) * height, col * width:(col + 1) * width]
        fine[box], relief[box] = _skin_tile(name, width, height)
    _write(output, "berries", fine, relief)


def refine(atlas_jpg: bytes, output: Path, *, aircraft: bool = False):
    """Write an sRGB base and linear relief map without modifying the input atlas."""
    source = cv2.imdecode(np.frombuffer(atlas_jpg, "u1"), cv2.IMREAD_COLOR) if atlas_jpg else None
    if source is None or source.shape[0] != source.shape[1] or source.shape[0] % 8:
        raise ValueError("需要 GLB 中的 8×8 正方形图集")
    fine = cv2.resize(source, (TILE * 8, TILE * 8), interpolation=cv2.INTER_CUBIC)
    relief = np.empty_like(fine)
    x, y = np.meshgrid(UV, UV)
    scans = {} if aircraft else _scans(x, y)
    finishes = FINISH | (AIRCRAFT if aircraft else HALL)
    for index, name in enumerate(crop_palette()):
        row, col = divmod(index, 8)
        box = np.s_[row * TILE:(row + 1) * TILE, col * TILE:(col + 1) * TILE]
        rng = np.random.default_rng(802 + index)
        if not aircraft and name in ZINC:
            channels = _steel(name, scans[name], scans["rust"], x, y, rng)
        elif not aircraft and name in TUBS:
            channels = _pvc(name, scans[name], y, rng)
        elif name in finishes:
            channels = _finish(name, finishes[name], rng)
        elif aircraft and name == "carbon":
            channels = _carbon(x, y, rng)
        elif aircraft and name == "label":
            channels = _serial()
        elif aircraft and name == "gate":
            channels = _battery_label()
        elif not aircraft and name in FOLIAGE:
            channels = _leaf(name, scans[name], x, y, rng)
        elif not aircraft and name in CALYX:
            channels = _calyx(name, scans, x, y, rng)
        elif not aircraft and name in FRUIT:
            fine[box], relief[box] = _skin_tile(name, TILE, TILE)
            continue
        elif not aircraft and name in ("petal", "stalk", "bud"):
            channels = _flower(name, x, y, rng)
        elif not aircraft and name in ("earth", "wood", "wrap", "bin"):
            channels = _substrate(name, scans, rng)
        elif not aircraft and name == "window":
            channels = _window(x, y, rng)
        elif not aircraft and name in ("carton4", "carton6", "carton7"):
            channels = _weathering(name, scans["rust"], y, rng)
        elif not aircraft and name == "label":
            channels = _label(rng)
        elif not aircraft and name == "grow":
            channels = _diodes(x, y)
        elif not aircraft and name == "roof":
            channels = _ceiling(x, rng)
        else:
            relief[box] = (0, 66 if name == "lamp" else 148, 128)
            continue
        fine[box], relief[box] = _maps(*channels)
    _write(output, "aircraft" if aircraft else "hall", fine, relief)
