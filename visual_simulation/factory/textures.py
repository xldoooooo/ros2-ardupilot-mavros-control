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
    tiles = {k: v for i, (k, v) in enumerate(PALETTE.items()) if i < 48}
    tiles.update(
        {
            "foliar0": "599428",
            "foliar1": "428126",
            "foliar2": "83b439",
            "foliar3": "367323",
            "ripe": "ed2815",
            "blush": "ee6831",
            "greenfruit": "caca61",
            "petal": "fffdf4",
            "stalk": "78a029",
            "earth": "423129",
            "icefan": "56c3b6",
            "grow": "ffe3ea",
            "tray": "f2f3eb",
            "duct": "cbd1cf",
            "bud": "f8c42b",
            "inlet": "565e63",
        }
    )
    return tiles


def botanical_tile(name, color, rng):
    """Veins follow the folded 3-D leaf. Dimpled achenes follow the fruit's latitude UVs."""
    base = np.frombuffer(bytes.fromhex(color), np.uint8)[::-1]
    y, x = np.mgrid[:TILE, :TILE] / (TILE - 1)
    shade = rng.normal(1.0, 0.024, (TILE, TILE))
    if name.startswith("foliar"):
        distance = np.abs(2 * x - 1)
        shade += 0.18 * y - 0.11 * distance + 0.05 * np.cos(13 * y)
        shade += 0.32 * np.exp(-((distance / 0.024) ** 2))
        along = 5.7 * (y + 0.46 * distance + 0.08 * distance**2)
        branch = np.abs(along - np.round(along))
        shade += 0.27 * np.exp(-((branch / 0.039) ** 2)) - 0.08 * np.cos(2 * np.pi * along)
        secondary = 3.5 * np.sin(3 * along) + distance * 40 + along * 5
        shade += 0.06 * np.sin(2 * secondary) + 0.05 * np.sin(7 * distance + y * 40)
    if name in ("ripe", "blush", "greenfruit"):
        shade -= 0.25 * (y - 0.45) ** 2
        base = np.broadcast_to(base, (TILE, TILE, 3))
        if name == "blush":
            pale = (y < 0.6) * np.clip(1.25 - 2.1 * y, 0, 1)
            base = base * (1 - pale[..., None]) + pale[..., None] * (114, 207, 215)
        a = np.clip(base * shade[..., None], 0, 255).astype(np.uint8)
        for j in range(10):
            count = round(11 + 9 * np.sin(np.pi * j / 10))
            for i in range(count):
                xx = round((i + 0.25 + 0.5 * (j % 2)) * TILE / count)
                yy = round((j + 0.5) * TILE / 10 + rng.uniform(-3, 3))
                cv2.ellipse(
                    a, (xx, yy), (4, 7), 0, 0, 360, (15, 42, 148) if name == "ripe" else (34, 99, 135), -1
                )
                cv2.ellipse(a, (xx, yy), (2, 4), 12, 0, 360, (67, 180, 226), -1)
                cv2.circle(a, (xx + 1, yy + 5), 1, (183, 218, 243), -1)
        return a
    if name == "grow":
        shade -= 0.24 * (np.abs(x - 0.5) * 2) ** 6
        shade += np.sin(y * 44) * 0.1
    if name == "earth":
        shade += rng.normal(0, 0.22, shade.shape)
    if name == "tray":
        shade -= 0.12 * np.exp(-(((y - 0.055) / 0.02) ** 2)) + 0.15 * y**4
    return np.clip(base * shade[..., None], 0, 255).astype(np.uint8)


def epoxy(bounds, options):
    """Blue-grey synthetic epoxy with seams, linear light spill and fallen plant debris."""
    xmin, ymin, xmax, ymax = bounds
    pp = min(180, int(6400 / max(xmax - xmin, ymax - ymin)))
    w, h = round((xmax - xmin) * pp), round((ymax - ymin) * pp)
    y, x = np.ogrid[:h, :w]
    y = np.abs(ymax - y / pp)
    x = xmin + x / pp
    rng = np.random.default_rng(options["seed"])
    edge = options["aisle_width_m"] / 2
    slab = rng.normal(0, 2.7, (h, w)) + np.sin(x * 3.14) * 4
    slab += 12 * np.exp(-(((y - edge * 0.64) / 0.18) ** 2))
    slab -= 72 * np.exp(-(((y - edge - 0.22) / 0.28) ** 2))
    slab -= 34 * np.exp(-(((y - 0.19) / 0.038) ** 2))
    slab -= 20 * (np.mod(x, 2.8) < 0.009)
    result = np.clip(slab[..., None] + (162, 144, 132), 0, 255).astype(np.uint8)
    for _ in range(760):
        ix = int(rng.uniform(0, w))
        iy = int(h / 2 + rng.choice((-1, 1)) * pp * rng.uniform(0.21, edge))
        cv2.circle(result, (ix, iy), int(rng.integers(1, 3)), (70, 110, 126), -1)
    return result
