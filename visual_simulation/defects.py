"""Repeatable physical surface defects shared by camera, map, EGL and UE.

Coordinates are relative to the marked surface, before any camera transform.
The parser can be used on a machine without OpenCV or a graphics context.
"""

import math
from itertools import pairwise

import numpy as np

# Normalized rectangle on the encoded square or directed tape.
FULL = (0., 0., 1., 1.)
KINDS = ("dust", "wear", "occlusion")
# Keep the ribbon in independently uploadable textures, including 40 m runs.
TEXELS_PER_M = 1600
TILE_PX = 8192
# The reference route carries a 108 mm light cut and a 1.08 m heavy cut.
PRESET_SPAN_M = 3.6


def validate_defects(obj):
    """Validate the optional appearance layer of a physical line or Tag."""
    items = obj.get("defects", [])
    key = f"{obj.get('id', '地面标记')}.defects"
    if not isinstance(items, list):
        raise TypeError(f"{key} 需要列表，干净时使用 []")

    def unit(value):
        return type(value) in (float, int) and 0 <= value <= 1

    for index, item in enumerate(items):
        name = f"{key}[{index}]"
        if not isinstance(item, dict) or item.get("kind") not in KINDS:
            raise ValueError(f"{name}.kind 需要 dust、occlusion 或 wear")
        unknown = item.keys() - {"kind", "rect", "strength", "seed"}
        if unknown:
            raise ValueError(f"{name} 含未知字段 {sorted(unknown)}")
        rect = item.get("rect", FULL)
        if (not isinstance(rect, (list, tuple)) or len(rect) != 4 or not all(map(unit, rect))
                or rect[0] >= rect[2] or rect[1] >= rect[3]):
            raise ValueError(f"{name}.rect 需要 [u0, v0, u1, v1]，各轴在 0～1 内递增")
        if not unit(item.get("strength", 1)):
            raise ValueError(f"{name}.strength 应在 0～1 之间")
        seed = item.get("seed", 0)
        if type(seed) is not int or seed < 0:
            raise ValueError(f"{name}.seed 需要非负整数")


def tape_length(line, scene=None):
    """Resolve a directed segment, including its bends, in the editor's current scene."""
    from .scene import line_paths

    if "segment" in line and not scene:
        return abs(line["end"] - line["start"])
    path = line_paths(dict(scene or {}, lines=[line]))[0]
    return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())


def preset(target, heavy, seed=42, kinds=KINDS, *, length_m=None):
    """Localized damage leaves clear tape for acquisition and recovery on the same leg."""
    if target == "line":
        opaque = [.4, 0., .7, 1.] if heavy else [.5, 0., .53, .7]
        extent = [.35, 0., .75, 1.]
        # Preserve the physical size and position relative to the test exposure
        # on 30–40 m aisles. Authored UVs are never rescaled on load.
        if length_m and length_m > PRESET_SPAN_M:
            for rect in (opaque, extent):
                for i in (0, 2):
                    rect[i] = round(.55 + (rect[i] - .55) * PRESET_SPAN_M / length_m, 9)
    else:
        opaque = [.43, 0., .98, 1.] if heavy else [.29, .31, .36, .38]
        extent = [0., 0., 1., 1.]
    parameters = {"dust": (.85 if heavy else .22, extent),
                  "wear": (.63 if heavy else .15, extent), "occlusion": (1., opaque)}
    return [{"kind": k, "strength": parameters[k][0], "rect": parameters[k][1],
             "seed": seed + KINDS.index(k)} for k in kinds]


def active(obj):
    return any(item.get("strength", 1) > 0 for item in obj.get("defects", []))


def _regions(obj, start, stop):
    """Clip in arclength, then convert to tile-local UV coordinates."""
    reverse = start > stop
    if reverse:
        start, stop = stop, start
    for item in obj["defects"]:
        a, b, c, d = item.get("rect", FULL)
        left, right = max(start, a), min(stop, c)
        if left < right and item.get("strength", 1):
            x, end = (left - start) / (stop - start), (right - start) / (stop - start)
            yield item, (1 - end, 1 - d, 1 - x, 1 - b) if reverse else (x, b, end, d)


def _surface(texture, regions, substrate, tile):
    """Bake material changes once. Also return remaining print weight and opaque cuts."""
    import cv2

    height, width = texture.shape[:2]
    remaining = np.ones((height, width), np.float32)
    opaque = []
    for item, rect in regions:
        x, y, end_x, end_y = np.ceil(np.array(rect) * (width, height, width, height) - .5).astype(int)
        if x >= end_x or y >= end_y:
            continue
        roi = texture[y:end_y, x:end_x]
        h, w = roi.shape[:2]
        strength = item.get("strength", 1.)
        kind = item["kind"]
        if kind == "occlusion":
            alpha = np.full((h, w), strength, dtype=np.float32)
            layer = (207, 214, 219)  # Opaque cover stock, BGR.
            if strength == 1:
                # Report the edges of the actual covered texels, including rounding.
                opaque.append((x / width, y / height, end_x / width, end_y / height))
        else:
            rng = np.random.default_rng([item.get("seed", 0), tile])
            # Low-frequency deposits interspersed with small chips on the coating.
            spacing = 17 if kind == "dust" else 6
            coarse = rng.random((h // spacing + 2, w // spacing + 2), dtype=np.float32)
            noise = .8 * cv2.resize(coarse, (w, h)) + .2 * rng.random((h, w), dtype=np.float32)
            if kind == "dust":
                alpha = strength * (.65 + .35 * noise)
                layer = (148, 165, 176)
            else:
                alpha = (noise < strength).astype(np.float32)
                layer = substrate[y:end_y, x:end_x] if substrate is not None else 255
        remaining[y:end_y, x:end_x] *= 1 - alpha
        roi[:] = np.rint(roi * (1 - alpha[..., None]) + np.multiply(layer, alpha[..., None]))
    return float(remaining.mean()), opaque


def damaged_print(tag, image, fraction):
    """Apply normalized UV effects to the black-border square only, preserving margins."""
    size = np.array(image.shape[:2])
    y, x = np.rint(.5 * (1 - fraction) * size).astype(int)
    # A file-backed texture can be shared by other tags and by later runs.
    texture = image.copy()
    region = texture[y:size[0] - y, x:size[1] - x]
    if not region.size:
        raise ValueError("Tag 纹理留白过大，缺少可编辑的编码面")
    weight, cuts = _surface(region, _regions(tag, 0., 1.), None, 0)
    return texture, weight, cuts


def rectangle(corners, rect):
    """Map UV into a possibly mitered ribbon by interpolating its two edges."""
    tl, tr, br, bl = corners
    u0, v0, u1, v1 = rect
    u = np.array([u0, u1, u1, u0])[:, None]
    v = np.array([v0, v0, v1, v1])[:, None]
    return (1 - v) * (tl + u * (tr - tl)) + v * (bl + u * (br - bl))


def _spans(path, width):
    """Keep full-width ends at reversals. Exact retraces share one physical ribbon."""
    from .scene import offset_path

    direction = np.diff(path, axis=0)
    length = np.linalg.norm(direction, axis=1)
    direction /= length[:, None]
    turns = np.r_[False, np.sum(direction[1:] * direction[:-1], axis=1) < -.5, False]
    u = np.r_[0., np.cumsum(length)] / length.sum()
    left, right = offset_path(path, width / 2), offset_path(path, -width / 2)
    members = {}
    for i, (a, b) in enumerate(pairwise(path)):
        key = (tuple(a), tuple(b))
        if key[::-1] in members:
            members[key[::-1]][1].append((u[i+1], u[i]))
        else:
            members.setdefault(key, (i, []))[1].append((u[i], u[i+1]))
    for i, intervals in members.values():
        corners = np.array([left[i], left[i+1], right[i+1], right[i]])
        normal = direction[i, ::-1] * [-width / 2, width / 2]
        if turns[i]:
            corners[0], corners[3] = path[i] + normal, path[i] - normal
        if turns[i+1]:
            corners[1], corners[2] = path[i+1] + normal, path[i+1] - normal
        yield corners, length[i], intervals


def tape_patches(line, path, width, substrate):
    """Build textured quads, with defect intervals continuous through polyline joins."""
    rows = min(TILE_PX, max(2, math.ceil(width * TEXELS_PER_M)))
    color = line.get("color", [12, 12, 12])
    tile = 0
    for corners, span, intervals in _spans(path, width):
        count = math.ceil(span * TEXELS_PER_M / TILE_PX)
        cols = max(2, math.ceil(span * TEXELS_PER_M / count))
        for j in range(count):
            points = rectangle(corners, (j / count, 0, (j + 1) / count, 1))
            regions, fraction = [], 0.
            for a, b in intervals:
                start, stop = a + (b - a) * np.array([j, j+1]) / count
                fraction += abs(stop - start)
                for item, rect in _regions(line, start, stop):
                    if len(intervals) == 1 or not any(item is other and rect == r for other, r in regions):
                        regions.append((item, rect))
            base = None
            if any(item["kind"] == "wear" for item, _ in regions):
                base = substrate(points, cols, rows)
            texture = np.full((rows, cols, 3), color, "u1")
            weight, cuts = _surface(texture, regions, base, tile)
            yield texture, points, weight * fraction, [rectangle(points, cut) for cut in cuts]
            tile += 1
