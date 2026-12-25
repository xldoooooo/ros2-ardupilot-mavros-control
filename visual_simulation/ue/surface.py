"""Draw close-up materials in the existing GLB UV0 slots without altering the rig.

The colour atlas is sRGB. The auxiliary RGB atlas is linear, with height
(0.5 flat), roughness and leaf transmission or fruit scattering respectively.
"""

from pathlib import Path

import cv2
import numpy as np

from ..factory.textures import crop_palette

TILE = 512  # 8 × 8 tiles make a 4096² atlas.
PAD = 0.025  # Original per-tile gutter in factory.blender.Mesh.quad.
UV = ((np.arange(TILE, dtype=np.float32) + 0.5) / TILE - PAD) / (1 - 2 * PAD)
FRUIT = ("ripe", "blush", "greenfruit", "whitefruit")


def _noise(rng, columns, rows=None):
    """Interpolate independent scales of mottling, wrapping across the fruit seam."""
    grid = rng.standard_normal((rows or columns, columns), dtype=np.float32)
    u, v = np.meshgrid(UV * columns, UV * len(grid))
    return cv2.remap(grid, u, v, cv2.INTER_CUBIC, borderMode=cv2.BORDER_WRAP)


def _mix(a, b, weight):
    t = np.clip(weight, 0, 1)[..., None]
    return (1 - t) * np.float32(a) + t * np.float32(b)


def _leaf(name, base, x, y, rng):
    """Curve the veins from the petiole (V=1) to the existing serrated margins."""
    broad, fleck, grain = (_noise(rng, size) for size in (8, 37, 240))
    mid = x - 0.5 + 0.002 * np.sin(11 * y) + 0.001 * broad
    span = np.abs(mid) * 2
    rib = np.exp(-(mid / (0.0017 + 0.005 * y)) ** 2)

    # Bend one branch family on each half of the blade. Varied branch spacing
    # and tip offsets keep the two sides from appearing mirrored.
    arc = span + 0.09 * np.sin(np.pi * span)
    phase = y + (0.23 * arc + 0.005 * broad) * np.sin(np.pi * y)
    phase += 0.014 * np.sign(mid) + 0.002 * fleck
    ribs = np.linspace(-0.1, 1.1, 13) + rng.uniform(-0.022, 0.022, 13)
    branch = np.interp(phase, ribs, np.arange(len(ribs))).astype("f4")
    dist = np.abs(branch - np.round(branch))
    veins = np.exp(-(dist / (0.019 + 0.028 * (1 - span))) ** 2)
    fold = np.exp(-(dist / 0.17) ** 2)

    # Fine forked veins join the neighbouring ribs through a network of cells.
    cross = span * 8.1 - dist * 1.06 + broad * 0.16 + fleck * 0.072
    twigs = np.exp(-((cross - np.round(cross)) / 0.068) ** 2) * (1 - dist * 1.45)
    nodes = np.ones((TILE, TILE), "u1")
    nodes[tuple(rng.integers(0, TILE, (2, 1300)))] = 0
    _, cells = cv2.distanceTransformWithLabels(nodes, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    net = ((cells != np.roll(cells, 1, 0)) | (cells != np.roll(cells, 1, 1))).astype("f4")
    net = cv2.GaussianBlur(net, (3, 3), 0.68)
    vascular = np.maximum(rib, 0.72 * veins) + 0.37 * twigs + 0.24 * net

    margin = span**8
    teeth = np.clip((span - 0.95 + 0.066 * dist + 0.008 * fleck) * 24, 0, 1)
    yellow = teeth * (0.14 + 0.10 * fleck) + 0.055 * broad + 0.04 * fleck
    if name == "oldleaf":
        base = (65, 89, 33)
        yellow += 0.22 + 0.64 * span**2 + 0.27 * broad
    colour = _mix(base, (187, 151, 52), yellow)
    colour *= (0.93 + 0.13 * y + 0.05 * broad + 0.03 * grain - 0.15 * fold)[..., None]
    colour = _mix(colour, (188, 204, 105), (0.45 + 0.17 * y) * vascular)
    height = 0.55 - 0.17 * fold + 0.13 * vascular + 0.044 * fleck + 0.011 * grain
    rough = 0.47 + 0.035 * broad + 0.045 * vascular + 0.019 * grain
    light = 0.38 + 0.30 * vascular + 0.10 * margin + 0.045 * fleck
    return colour, height, rough, light


def _pockets(x, y, rng):
    """Stamp a tapering achene in each recessed socket, wrapping around the seam."""
    hollow, raised, kernel, gold = (np.zeros_like(x) for _ in range(4))
    # Positions follow the shoulder and tip profile of factory.plants._berry.
    # The unwrapped surface needs wider UVs for seeds on the narrow tip.
    bands = (
        (0.034, 11), (0.085, 17), (0.158, 21), (0.248, 23), (0.337, 23), (0.427, 22),
        (0.510, 20), (0.598, 19), (0.682, 17), (0.763, 15), (0.844, 13), (0.917, 10), (0.966, 7),
    )
    for row, (latitude, count) in enumerate(bands):
        for i in range(count):
            cx = (i + 0.3 + (row % 2) * 0.46 + rng.uniform(-0.2, 0.2)) / count
            cy = latitude + rng.uniform(-0.012, 0.012)
            width = rng.uniform(0.245, 0.325) / count
            length = rng.uniform(0.025, 0.033) * min(1, count / 15)
            tilt, tint = rng.uniform(-0.4, 0.4), rng.uniform(0.3, 1.0)
            for centre in (cx, cx - 1, cx + 1):
                if centre < -0.14 or centre > 1.14:
                    continue
                left, top = (np.array([centre, cy]) * (1 - 2 * PAD) + PAD) * TILE
                box = np.s_[max(0, int(top) - 40):int(top) + 41, max(0, int(left) - 60):int(left) + 61]
                v = (y[box] - cy) / length
                u = (x[box] - centre) / width + tilt * v
                radius = u**2 + v**2
                pit = np.exp(-0.91 * radius**1.32)
                # Slightly offset the pointed seed below the centre of its pocket.
                r = (u * (2.36 + 0.47 * v))**2 + ((v - 0.11) * 1.84)**2
                seed = np.clip(2.4 - 1.85 * r, 0, 1)
                hollow[box] = np.maximum(hollow[box], pit)
                raised[box] = np.maximum(raised[box], np.sqrt(np.maximum(0, 1.07 - r)))
                kernel[box] = np.maximum(kernel[box], seed)
                gold[box] = np.maximum(gold[box], tint * seed)
    return hollow, raised, kernel, gold


def _berry(name, base, x, y, rng):
    """Vary ripeness over the cuticle, leaving gloss and highlights to the renderer."""
    bloom, grain = _noise(rng, 19, 9), _noise(rng, 290, 142)
    pit, dome, seed, gold = _pockets(x, y, rng)
    shoulder = np.exp(-((y - 0.1) / 0.19)**2)
    if name == "ripe":
        colour = _mix((192, 9, 23), (235, 44, 19), 0.16 + 0.57 * shoulder + 0.17 * bloom)
    elif name == "blush":
        colour = _mix((220, 48, 27), (240, 218, 164), 1.16 - 1.7 * y + 0.13 * bloom)
    else:
        colour = _mix(base, (131, 158, 47), 0.52 * shoulder + 0.13 * bloom)
    # Keep the pocket albedo close to the skin. Normals supply most of the dimpling.
    colour *= (1 + 0.034 * bloom + 0.025 * grain - 0.16 * pit - 0.17 * y**5)[..., None]
    ochre = (164, 105, 29) if name in ("ripe", "blush") else (117, 107, 50)
    achene = _mix(ochre, (252, 209, 94), 0.66 * gold + 0.18 * dome - 0.12 * bloom)
    colour = _mix(colour, achene * (0.67 + 0.33 * dome)[..., None], seed)
    height = 0.55 + 0.018 * bloom + 0.006 * grain - 0.48 * pit + 0.43 * dome
    rough = 0.24 + 0.018 * bloom + 0.015 * grain + 0.11 * pit + 0.09 * seed
    if name in ("greenfruit", "whitefruit"):
        rough += 0.08
    light = 0.34 + 0.027 * bloom + 0.064 * shoulder - 0.25 * seed
    return colour, height, rough, light


def _carbon(x, y, rng):
    """Two-over, two-under twill with fine fibres beneath a resin finish."""
    u = (x + y) * 22 + 0.025 * _noise(rng, 8)
    v = (x - y) * 22 + 0.025 * _noise(rng, 8)
    warp = (np.floor(u) + np.floor(v)) % 4 < 2
    across = np.where(warp, u, v)
    tow = np.sin(np.pi * (across % 1)) ** 0.55
    fibres = 0.5 * np.sin(10 * np.pi * across) + 0.4 * _noise(rng, 374)
    level = 22 + (13 + 12 * warp + 5 * fibres) * tow
    colour = level[..., None] * np.float32([0.87, 0.97, 1.09])
    return colour, 0.45 + 0.09 * tow + 0.009 * fibres, 0.39 - 0.105 * tow + 0.035 * warp, 0


def refine(atlas_jpg: bytes, output: Path, *, aircraft: bool = False):
    """Write an sRGB base and linear relief map without modifying the input atlas."""
    source = cv2.imdecode(np.frombuffer(atlas_jpg, "u1"), cv2.IMREAD_COLOR) if atlas_jpg else None
    if source is None or source.shape[0] != source.shape[1] or source.shape[0] % 8:
        raise ValueError("需要 GLB 中的 8×8 正方形图集")
    fine = cv2.resize(source, (TILE * 8, TILE * 8), interpolation=cv2.INTER_CUBIC)
    relief = np.empty_like(fine)
    x, y = np.meshgrid(UV, UV)
    metal = {"steel": 0.34, "metal": 0.28, "duct": 0.33, "wire": 0.36, "ink": 0.39}
    roughness = {"camera": 0.14, "rubber": 0.71, "safety": 0.33, "pipe": 0.32, "earth": 0.89,
                 "offwhite": 0.43, "tray": 0.42, "grow": 0.28, "lamp": 0.25}
    for index, (name, colour) in enumerate(crop_palette().items()):
        row, col = divmod(index, 8)
        box = np.s_[row * TILE:(row + 1) * TILE, col * TILE:(col + 1) * TILE]
        rng = np.random.default_rng(802 + index)
        rgb = np.frombuffer(bytes.fromhex(colour), "u1")
        light, height, rough = 0, 0.5, roughness.get(name, 0.58)
        patch = None
        if aircraft and name == "carbon":
            patch, height, rough, light = _carbon(x, y, rng)
        elif name in metal:
            brush = _noise(rng, 6, 440) + 0.3 * _noise(rng, 39)
            patch = fine[box][..., ::-1] * (1 + brush * 0.035)[..., None]
            height, rough = 0.5 + 0.011 * brush, metal[name] + 0.037 * brush
        elif not aircraft:
            if name.startswith("foliar") or name == "oldleaf":
                patch, height, rough, light = _leaf(name, rgb, x, y, rng)
            elif name in FRUIT:
                patch, height, rough, light = _berry(name, rgb, x, y, rng)
            elif name == "petal":
                # Each half petal starts at (0, 1) near the anther ring.
                patch = _mix(rgb, (238, 176, 43), np.exp(-4 * (x + 1 - y)))
                light = 0.53
            elif name in ("stalk", "bud"):
                streak = _noise(rng, 2, 72)
                patch = _mix(rgb, (56, 90, 31) if name == "stalk" else (239, 128, 16),
                             (2 * y - 1)**2 * 0.73 + 0.05 * streak)
                light = 0.21
        if patch is not None:
            fine[box] = np.clip(patch[..., ::-1], 0, 255)
        # OpenCV writes BGR. On disk R is height and B carries transmission.
        for channel, value in enumerate((light, rough, height)):
            relief[box][..., channel] = np.rint(np.clip(value, 0, 1) * 255)
    output.mkdir(parents=True, exist_ok=True)
    role = "aircraft" if aircraft else "hall"
    for kind, image in (("fine", fine), ("relief", relief)):
        path = output / f"{role}-{kind}.png"
        if not cv2.imwrite(str(path), image, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
            raise OSError(f"无法写入材质图集 {path}")
