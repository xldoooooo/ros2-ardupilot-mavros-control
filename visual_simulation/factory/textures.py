"""Generate the original factory atlas and a metric concrete floor offline."""

import cv2
import numpy as np

# One 8-by-8 atlas shared by every exported material. RGB values are sRGB.
PALETTE = {
    "steel": "294765",
    "enamel": "135294",
    "post": "1464a7",
    "safety": "f47721",
    "amber": "f9ba23",
    "hazard": "ffc426",
    "ink": "1d2936",
    "metal": "99a6b0",
    "concrete": "a4afb6",
    "wall": "d2dde3",
    "panel": "acc1cb",
    "shutter": "9ab0c2",
    "window": "b0dfff",
    "roof": "93a2ad",
    "wire": "36404d",
    "pipe": "cf4033",
    "wood": "c4955d",
    "board": "b69066",
    "ply": "c6965e",
    "pallet": "986f47",
    "bin": "187e83",
    "blue": "2876b2",
    "band": "354a56",
    "wrap": "bdcdd5",
    "carton0": "bc895e",
    "carton1": "e0b57c",
    "carton2": "c79666",
    "carton3": "d7a574",
    "carton4": "bb906c",
    "carton5": "dab690",
    "carton6": "ad805f",
    "carton7": "efc58e",
    "label": "eee8d8",
    "gate": "135284",
    "exit": "007661",
    "danger": "ffc426",
    "red": "ff2f17",
    "green": "1af6ca",
    "ice": "e0f7ff",
    "lamp": "ffffff",
    "shell": "f1f0e8",
    "carbon": "263544",
    "rubber": "141d28",
    "camera": "13588b",
    "battery": "556778",
    "offwhite": "e2e5eb",
    "fan": "617685",
    "logo": "f56920",
    **{f"bay{i}": "183766" for i in range(16)},
}
TILE = 256
FONT = cv2.FONT_HERSHEY_DUPLEX


def _label(a, text, xy, size, color=(255, 255, 255), weight=2):
    cv2.putText(a, text, xy, FONT, size, color, weight, cv2.LINE_AA)


def _shipping(a, xy, seed, rng):
    """Decorative thermal label. No machine-readable identifier."""
    x, y = xy
    paper, ink = (239, 241, 243), (51, 43, 34)
    cv2.rectangle(a, xy, (x + 89, y + 66), paper, -1)
    _label(a, f"R-{seed + 410}", (x + 4, y + 16), 0.46, ink, 1)
    for j in range(x + 5, x + 84, 3):
        cv2.line(a, (j, y + 22), (j, y + 42), ink, int(rng.integers(1, 3)))
    for j in (48, 54, 60):
        cv2.line(a, (x + 5, y + j), (x + int(rng.integers(40, 80)), y + j), ink)


def _tile(name, color, rng):
    """Draw shipping tape, pressed sheet metal, placards and local contact shading."""
    x, y = np.meshgrid(np.arange(TILE), np.arange(TILE))
    base = np.frombuffer(bytes.fromhex(color), np.uint8)[::-1]
    value = np.ones(x.shape)
    grain = 1.7
    if name.startswith("carton") or name in ("bin", "blue", "wrap"):
        value -= 0.25 * (y / TILE) ** 7 + 0.18 * (abs(x / 128 - 1)) ** 10
        value -= 0.09 * np.exp(-(((y - 16) / 4) ** 2))
        grain = 5
    if name in ("wood", "ply", "pallet", "board"):
        value += rng.normal(0, 0.048, (TILE, 1)) + 0.045 * np.sin(0.28 * y + 0.02 * x)
        value -= 0.2 * (abs(y / 128 - 1)) ** 10
    if name in ("panel", "shutter", "roof", "window", "wrap"):
        pitch = 48 if name == "window" else 12 if name != "wrap" else 4
        value -= 0.23 * ((y % pitch) < 3) - 0.085 * ((y % pitch) == 3)
        value += 0.1 * np.cos(x / 48)
    if name == "post":
        value -= 0.26 * (abs(x / 128 - 1)) ** 9
        value -= 0.5 * ((abs(x - 128) < 28) & (y % 18 < 9))
    if name in ("safety", "enamel", "metal"):
        value += 0.17 * (y < 20) - 0.17 * (y > 207)
        value += 0.07 * np.sin(0.015 * x) * np.sin(0.012 * y)
    if name == "safety":
        grain = 4
        value[(y > 147) & (rng.random(y.shape) < 0.037)] -= 0.24
    if name == "hazard":
        value -= 0.85 * (((x + 0.4 * y) // 52) % 2)
    if name == "carbon":
        value -= 0.23 * ((x // 6 + y // 4) % 2)
    if name == "battery":
        value -= 0.6 * ((x > 32) & (x < 219) & (y % 19 < 6))
    a = np.clip(base * value[..., None] + rng.normal(0, grain, (TILE, TILE, 1)), 0, 255).astype("uint8")
    ink = (52, 43, 34)
    if name.startswith("carton"):
        i = int(name[-1])
        center = 128 + 10 * (i % 3 - 1)
        tape = a[:, center - 12 : center + 12]
        tape[:] = (tape * 0.88 + 20).astype("uint8")
        cv2.line(a, (center, 0), (center, 255), (76, 99, 124), 1)
        cv2.line(a, (0, 17), (255, 17), (70, 89, 116), 1)
        _shipping(a, (16 if i % 2 else 146, 40 + (i * 11) % 57), i, rng)
        for j in (20, 34):
            cv2.arrowedLine(a, (j, 216), (j, 189), ink, 2, tipLength=0.2)
        _label(a, f"BOX 0{i + 1}", (57, 216), 0.47, ink, 1)
    elif name in ("bin", "blue", "wrap", "ply"):
        for j in (8, 111, 237):
            cv2.line(a, (j, 0), (j, 255), ink, 5)
        _shipping(a, (133, 68), 27 + list(PALETTE).index(name), rng)
    elif name.startswith("bay"):
        number = int(name[3:]) + 1
        cv2.rectangle(a, (0, 0), (255, 255), (225, 242, 252), 12)
        _label(a, f"{number:02d}", (21, 201), 5.4, weight=13)
    elif name == "gate":
        _label(a, "DOCK   04", (14, 146), 1.29, weight=3)
        cv2.line(a, (14, 170), (238, 170), (52, 195, 255), 9)
    elif name == "exit":
        _label(a, "EXIT", (23, 173), 2.8, weight=6)
    elif name == "logo":
        _label(a, "U - 04", (12, 158), 1.82, weight=4)
    elif name == "danger":
        cv2.polylines(a, [np.array([[128, 17], [238, 229], [18, 229]])], True, ink, 10)
        _label(a, "!", (98, 198), 4.5, ink, 14)
    elif name == "fan":
        for radius in range(122, 13, -8):
            cv2.circle(a, (128, 128), radius, ink, 4)
        for theta in np.arange(0.0, np.pi, np.pi / 6):
            dx, dy = int(118 * np.cos(theta)), int(118 * np.sin(theta))
            cv2.line(a, (128 - dx, 128 - dy), (128 + dx, 128 + dy), ink, 6)
    return a


def atlas(tiles=PALETTE):
    rng = np.random.default_rng(51)
    result = np.zeros((8 * TILE, 8 * TILE, 3), np.uint8)
    for i, (name, color) in enumerate(tiles.items()):
        row, column = divmod(i, 8)
        generate = _tile if name in PALETTE else botanical_tile
        result[row * TILE : (row + 1) * TILE, column * TILE : (column + 1) * TILE] = generate(name, color, rng)
    return result


def floor(bounds, boxes):
    """Metric concrete slab, joints, roller tracks, markings and broad contact shadows."""
    xmin, ymin, xmax, ymax = bounds
    pp = min(135, int(6400 / max(xmax - xmin, ymax - ymin)))
    w, h = round(pp * (xmax - xmin)), round(pp * (ymax - ymin))
    rng = np.random.default_rng(24)

    def xy(x, y):
        return (round((x - xmin) * pp), round((ymax - y) * pp))

    a = rng.normal(170, 4, (h, w)).astype(np.float32)
    for period, gain in ((3, 3), (24, 2), (240, 4)):
        noise = rng.normal(0, gain, (1 + h // period, 1 + w // period)).astype(np.float32)
        a += cv2.resize(noise, (w, h), interpolation=cv2.INTER_CUBIC)
    for x in np.arange(xmin, xmax, 3.6):
        cv2.line(a, xy(x, ymin), xy(x, ymax), 112, 2)
        cv2.line(a, xy(x + 0.013, ymin), xy(x + 0.013, ymax), 202)
    for y in np.arange(ymin, ymax, 3.33):
        cv2.line(a, xy(xmin, y), xy(xmax, y), 124, 2)
    mask = np.zeros((h, w), np.uint8)
    paint = np.zeros_like(mask)
    for box in boxes:
        x, y, _z = box["center"]
        width, depth, _height = box["size"]
        if box["kind"] == "ceiling":
            continue
        cv2.rectangle(mask, xy(x - width / 2, y - depth / 2), xy(x + width / 2, y + depth / 2), 255, -1)
        if box["kind"] == "rack":
            edge = y - np.sign(y) * (depth / 2 + 0.22)
            for offset in (0, 0.075):
                cv2.line(
                    paint,
                    xy(x - width / 2, edge + offset),
                    xy(x + width / 2, edge + offset),
                    229,
                    round(pp * 0.04),
                )
            for station in np.arange(x - width / 2, x + width / 2 + 0.01, width / box["bays"]):
                cv2.line(paint, xy(station, edge + 0.14), xy(station, edge - 0.14), 229, round(pp * 0.04))
    # Blur at reduced resolution, then preserve crisp scuffs in the unfiltered surface.
    reduced = cv2.resize(mask, (w // 8, h // 8), interpolation=cv2.INTER_AREA)
    for sigma, amount in ((0.10, 0.11), (0.38, 0.16), (0.90, 0.09)):
        shadows = cv2.GaussianBlur(reduced, (0, 0), sigma * pp / 8)
        a -= cv2.resize(shadows, (w, h)) * amount
    for sign in (-1, 1):
        for _ in range(25):
            x = rng.uniform(xmin, xmax)
            y = sign * rng.uniform(0.45, 1.2)
            cv2.line(
                a,
                xy(x, y),
                xy(x + rng.uniform(0.2, 3), y + rng.uniform(-0.03, 0.03)),
                142,
                int(rng.integers(1, 4)),
            )
    a *= 1 + 0.04 * np.sin((np.arange(w) / pp) * np.pi * 2 / 3)
    img = cv2.merge([a * 1.033, a, a * 0.94])
    mask = (paint / 255.0)[..., None]
    return np.clip(img * (1 - mask) + mask * (28, 181, 240), 0, 255).astype("uint8")


def crop_palette():
    """Keep the same atlas packing for the growth room's own materials."""
    extra = {
        "carton0": ("whitefruit", "ded4a7"),
        "carton1": ("oldleaf", "837138"),
        "carton2": ("supply", "363937"),
        "carton3": ("patina", "d2d0c2"),
    }
    tiles = dict(extra.get(k, (k, v)) for i, (k, v) in enumerate(PALETTE.items()) if i < 48)
    tiles.update(
        {
            "foliar0": "486929",
            "foliar1": "284c22",
            "foliar2": "74a239",
            "foliar3": "375c2b",
            "ripe": "c81e19",
            "blush": "df5432",
            "greenfruit": "b9bf64",
            "petal": "f8f5df",
            "stalk": "85a245",
            "earth": "382f27",
            "icefan": "66b6a8",
            "grow": "f9e6ed",
            "tray": "dfdfd2",
            "duct": "afb3b0",
            "bud": "db9e23",
            "inlet": "343637",
        }
    )
    return tiles


def _achenes(base, shade, x, y, name, rng):
    """Bake a depressed seed pocket, raised achene and wax rim into each latitude band."""
    shade -= 0.18 * (y - 0.45) ** 2 + 0.19 * np.exp(-((y / 0.14) ** 2))
    shade += 0.034 * np.sin(17 * x + 9 * y)
    if name == "blush":
        pale = np.clip(1.23 - 2.1 * y + 0.084 * np.cos(x * 23), 0, 1)
        base = base * (1 - pale[..., None]) + pale[..., None] * (147, 194, 214)
    image = base * shade[..., None]
    for j in range(11):
        count = round(7 + 13 * np.sin(np.pi * (j + 1) / 12))
        for i in range(count):
            xx = round((i + 0.27 + 0.43 * (j % 2) + rng.uniform(-0.16, 0.16)) * TILE / count)
            yy = round((j + 0.61) * TILE / 11 + rng.uniform(-4, 4))
            patch = image[max(yy - 10, 0) : yy + 11, max(xx - 6, 0) : xx + 7]
            v, u = np.mgrid[: patch.shape[0], : patch.shape[1]]
            v = v + max(yy - 10, 0) - yy
            u = u + max(xx - 6, 0) - xx + rng.uniform(-0.13, 0.13) * v
            r2 = (u / 3.5) ** 2 + (v / 5.9) ** 2
            ring = np.exp(-1.3 * (r2 - 1.7) ** 2)
            patch *= (1 - 0.25 * np.exp(-r2) + 0.10 * ring * v / 6)[..., None]
            kernel = np.exp(-(((u / 1.85) ** 2 + (v / 4.1) ** 2) ** 2))[..., None]
            seed = np.array((83, 151, 231) if name == "ripe" else (80, 151, 169))
            patch[:] = patch * (1 - kernel) + seed * kernel * rng.uniform(0.8, 1.13)
            patch += (np.exp(-1.1 * (u - 0.7) ** 2 - (v + 1.8) ** 2) * 94)[..., None]
    return np.clip(image, 0, 255).astype(np.uint8)


def botanical_tile(name, color, rng):
    """Veins follow the midrib. Surface wear and grow diodes stay inside atlas gutters."""
    base = np.frombuffer(bytes.fromhex(color), np.uint8)[::-1]
    y, x = np.mgrid[:TILE, :TILE] / (TILE - 1)
    shade = rng.normal(1.0, 0.025, (TILE, TILE))
    if name.startswith("foliar") or name == "oldleaf":
        distance = np.abs(2 * x - 1)
        shade += 0.11 * y - 0.21 * distance + 0.04 * np.cos(13 * y)
        shade += 0.47 * np.exp(-((distance / 0.023) ** 2))
        along = 7.2 * (y + 0.35 * distance + 0.028 * np.sin(distance * np.pi))
        branch = np.abs(along - np.round(along))
        shade += 0.32 * np.exp(-((branch / 0.043) ** 2)) - 0.11 * np.cos(2 * np.pi * along)
        secondary = 3.5 * np.sin(3 * along) + distance * 40 + along * 5
        shade += 0.06 * np.sin(2 * secondary) + 0.05 * np.sin(7 * distance + y * 40)
        grain = cv2.resize(rng.normal(0, 1, (17, 17)), (TILE, TILE), interpolation=cv2.INTER_CUBIC)
        shade += grain * 0.086 + 0.08 * np.sin(42 * distance - along * 5)
        if name == "oldleaf":
            # Chlorotic edges and spots break up uniform green runs.
            pale = np.clip(distance**2 + grain * 0.36, 0, 1)
            base = (1 - pale[..., None]) * (39, 93, 71) + pale[..., None] * (59, 139, 172)
            shade -= np.clip((grain - 1) * 0.8, 0, 0.58)
    if name in ("ripe", "blush", "greenfruit", "whitefruit"):
        return _achenes(base, shade, x, y, name, rng)
    if name == "grow":
        row = np.minimum(abs(y - 0.27), abs(y - 0.73))
        gap = np.abs(np.mod(x * 36, 1) - 0.5)
        shade -= 0.23 + 0.4 * (np.abs(y - 0.5) * 2) ** 8
        shade += np.exp(-((gap / 0.25) ** 4 + (row / 0.12) ** 4)) * 0.4
    if name == "earth":
        shade += rng.normal(0, 0.22, shade.shape) + cv2.resize(rng.normal(0, 0.38, (92, 92)), (TILE, TILE))
        for _ in range(170):
            center = tuple(int(k) for k in rng.integers(0, TILE, 2))
            cv2.ellipse(shade, center, (3, 1), rng.uniform(0, 180), 0, 360, rng.uniform(1.1, 2.9), -1)
    if name in ("tray", "duct", "patina"):
        shade -= 0.10 * np.exp(-(((y - 0.055) / 0.045) ** 2)) + 0.075 * y**4
        shade += rng.normal(0, 0.013, (TILE, 1))
        if name in ("tray", "patina"):
            stains = cv2.resize(rng.random((8, 54)), (TILE, TILE), interpolation=cv2.INTER_CUBIC)
            damage = cv2.resize(rng.random((45, 135)), (TILE, TILE))
            rust = np.clip((stains + damage * 0.54 - 0.9) * 1.8, 0, 1) * (y**3 + 0.18)
            if name == "tray":
                rust *= 0.43
            base = base - rust[..., None] * (116, 97, 68)
    return np.clip(base * shade[..., None], 0, 255).astype(np.uint8)


def epoxy(bounds, options):
    """Blue-grey synthetic epoxy with seams, linear light spill and fallen plant debris."""
    xmin, ymin, xmax, ymax = bounds
    pp = min(180, int(6400 / max(xmax - xmin, ymax - ymin)))
    w, h = round((xmax - xmin) * pp), round((ymax - ymin) * pp)
    y, x = np.ogrid[:h, :w]
    y = ymax - y / pp
    x = xmin + x / pp
    rng = np.random.default_rng(options["seed"])
    if lanes := options.get("lanes"):
        # Fade the rails and planting shadows at the physical ends. A connector
        # must not show a ghost rail across the free floor used by the camera.
        centers = np.array([lane["center_y_m"] for lane in lanes])
        distances = abs(y - centers)
        lane_id = distances.argmin(axis=1)
        y = distances[np.arange(h), lane_id, None]
        edge = np.array([lane["width_m"] / 2 for lane in lanes])[lane_id, None]
        left, right = lanes[0]["start_x_m"], lanes[0]["end_x_m"]
        run = np.clip(1 + 5 * np.minimum(x - left, right - x), 0, 1)
    else:
        y = np.abs(y)
        edge = options["aisle_width_m"] / 2
        left = options["start_x_m"]
        right = left + options["length_m"]
        run = 1
    slab = rng.normal(0, 2.7, (h, w)) + np.sin(x * 3.14) * 4
    slab += 12 * np.exp(-(((y - edge * 0.64) / 0.18) ** 2)) * run
    slab -= 72 * np.exp(-(((y - edge - 0.22) / 0.28) ** 2)) * run
    if options.get("rails", True):
        slab -= 34 * np.exp(-(((y - 0.19) / 0.038) ** 2)) * run
    slab -= 20 * (np.mod(x, 2.8) < 0.009)
    # Low-frequency water stains and contact marks from stationary rack feet.
    for period, gain in ((5, 1.8), (23, 2.4), (117, 3.2)):
        field = rng.normal(0, gain, (1 + h // period, 1 + w // period))
        slab += cv2.resize(field, (w, h), interpolation=cv2.INTER_CUBIC)
    spacing = (right - left) / options["bays"]
    dx = np.mod(x - left + spacing / 2, spacing) - spacing / 2
    slab -= 37 * np.exp(-((dx / 0.1) ** 2 + ((y - edge - 0.015) / 0.13) ** 2)) * run
    slab -= 16 * np.clip(field.mean() + cv2.resize(field, (w, h)) - 2, 0, 1) * np.minimum(y * 2.4, 1)
    level = (159, 147, 138) if options["site"] == "fuyang" else (122, 107, 98)
    result = np.empty((h, w, 3), np.uint8)
    for channel, value in enumerate(level):
        result[:, :, channel] = np.clip(slab + value, 0, 255)
    for _ in range(760 * len(lanes) if lanes else 760):
        if lanes:
            lane = lanes[rng.integers(len(lanes))]
            ix = int((rng.uniform(left, right) - xmin) * pp)
            cy, half = (ymax - lane["center_y_m"]) * pp, lane["width_m"] / 2
        else:
            ix = int(rng.uniform(0, w))
            cy, half = h / 2, edge
        iy = int(cy + rng.choice((-1, 1)) * pp * rng.uniform(0.21, half))
        cv2.circle(result, (ix, iy), int(rng.integers(1, 3)), (70, 110, 126), -1)
    return result
