"""Seeded leafy crops for native research geometry.
Rosettes and seedling canopies reuse the leaf modal coefficients and atlas.
These are synthetic horticultural shapes, not measured plant parameters.
"""

import random
from math import cos, pi, sin

import numpy as np

# Slots in textures.crop_palette: the existing four synthetic leaf tiles and the stalk.
LEAVES = (48, 49, 50, 51)
STALK = 56


def _blade(root, angle, reach, height, width, species, rng):
    """Sample a curved midrib with cupped edges and a species-specific outline."""
    along = np.array([cos(angle), sin(angle), 0.])
    across = np.array([-along[1], along[0], 0.])
    up = np.array([0., 0., 1.])
    u = np.linspace(0, 1, 13)
    mid = root + np.outer(reach * u, along) + np.outer(height * u + .3 * reach * np.sin(u * pi), up)
    if species == "tomato":
        profile = np.sin(pi * u) ** .8 * (.77 + .23 * np.cos(10 * pi * u))
    elif species == "lettuce":
        profile = np.sin(pi * u ** 1.55) ** .36 * (.94 + .06 * np.cos(12 * pi * u))
    else:
        profile = np.sin(pi * u) ** .84
    half = width * (.025 + profile)
    turn = rng.uniform(-.4, .4) * u
    curve = np.outer(half * (.22 + .11 * np.cos(8 * pi * u)), up)
    edges = np.outer(half, across) + np.outer(half * turn, up)
    points = np.stack((mid + curve - edges, mid, mid + curve + edges), axis=1)
    normals = np.cross(np.gradient(points, axis=0), np.gradient(points, axis=1))
    area = np.linalg.norm(np.diff(mid, axis=0), axis=1) @ (half[1:] + half[:-1])
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)
    return points, normals, float(area)


def nursery(box, seed):
    """Give each plant separate stems and leaf tips with fixed roots and smooth weights."""
    species = box["species"]
    if species not in ("tomato", "basil", "lettuce"):
        raise ValueError(f"不支持的原生作物 {species}")
    rng = random.Random(f"{seed}/{species}/{box['normal_y']}/{box['variant']}")
    n = box["plants"]
    organs, vertices, indices = [], [], []
    # One pair of triangles per quad in each half-blade. UVs end within the atlas gutter.
    start = np.arange(36).reshape(12, 3)[:, :2].ravel()
    faces = (start[:, None] + [0, 3, 4, 0, 4, 1]).reshape(-1, 3)
    grid = np.column_stack((np.tile([0, .5, 1], 13), np.repeat(np.linspace(1, 0, 13), 3)))

    def patch(points, normals, tile, stem=False):
        v = np.zeros((39, 14), "<f4")
        v[:, :3], v[:, 3:6] = points.reshape(-1, 3), normals.reshape(-1, 3)
        v[:, 6:8] = (np.array([tile % 8, tile // 8]) + .025 + grid * .95) / 8
        v[:, 8], v[:, 13] = len(organs), 3
        if not stem:
            v[:, 9] = (1 - grid[:, 1]) ** 1.5
        indices.append(faces + 39 * len(vertices))
        vertices.append(v)

    for i in range(n):
        base = np.array([(i + .5) * .22, rng.uniform(-.018, .018), 0])
        stalk = 0 if species == "lettuce" else .16
        if stalk:
            # Two perpendicular strips cover the fixed, thin central stem.
            centers = base + np.outer(np.linspace(0, stalk, 13), [0, 0, 1])
            for side in ([1, 0, 0], [0, 1, 0]):
                strip = centers[:, None, :] + np.outer([-.002, 0, .002], side)
                patch(strip, np.broadcast_to(np.cross([0, 0, 1], side), strip.shape), STALK, stem=True)
        angle = rng.random() * 2 * pi
        for j in range(12):
            t = j / 11
            heading = angle + (j * 2.4 if not stalk else j * pi + (j // 2) * pi / 2)
            root = base + [0, 0, stalk * ((j // 2 + 1) / 6)]
            reach = (.175 if not stalk else .13) * (1 - .55 * t) * rng.uniform(.86, 1.18)
            height = (.073 + .14 * t if not stalk else .02 + .045 * t) * rng.uniform(.85, 1.1)
            width = (.075 if not stalk else .043) * (1 - .36 * t)
            xyz, normals, area = _blade(root, heading, reach, height, width, species, rng)
            patch(xyz, normals, rng.choice(LEAVES))
            organs.append(("small" if stalk else "leaf", root, xyz[-1, 1], normals[6, 1], area))
    return np.vstack(vertices), np.vstack(indices).astype("<u4"), organs
