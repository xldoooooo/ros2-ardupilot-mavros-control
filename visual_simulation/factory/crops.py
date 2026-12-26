"""Expand a synthetic hydroponic aisle into deterministic, metre-scale proxies."""

import random
from math import ceil


def beds(options):
    """Describe individual tray beams, posts, fans, rails and segmented plant envelopes."""
    aisle, depth, pitch = (float(options[key]) for key in ("aisle_width_m", "rack_depth_m", "pitch_m"))
    left, length = (float(options[key]) for key in ("start_x_m", "length_m"))
    levels, bays = options["levels"], options["bays"]
    if not isinstance(options["seed"], int) or not all(isinstance(i, int) for i in (levels, bays)):
        raise ValueError("栽培架的种子、层数、跨数须为整数")
    low, high = options["encroachment_m"]
    if not (
        aisle > 0
        and depth >= 0.45
        and pitch >= 0.46
        and levels > 0
        and bays > 0
        and length / bays > 0.6
        and 0 <= low <= high < aisle / 2
    ):
        raise ValueError("草莓通道、货架和侵入参数不匹配")
    width = length / bays
    # Bound per-mesh skinning data even for long custom spans. The supporting
    # posts, tray lengths and number of structural bays remain independent.
    segments = bays * ceil(width / 2.4)
    patch = length / segments
    edge = aisle / 2
    lip = float(options["first_lip_m"])
    top = lip + pitch * levels - 0.035
    rng = random.Random(options["seed"])

    def box(name, kind, center, size, **kwargs):
        return {
            "id": name,
            "kind": kind,
            "generated": "crop",
            "center": [round(v, 7) for v in center],
            "size": [round(v, 7) for v in size],
            **kwargs,
        }

    for sign, side in ((1, "north"), (-1, "south")):
        y = sign * (edge + depth / 2)
        mid = left + length / 2
        yield box(f"rail-{side}", "rail", (mid, sign * 0.19, 0.0175), (length, 0.045, 0.035))
        yield box(f"fans-{side}", "blower", (left - 0.14, y, top / 2), (0.28, depth, top), levels=levels)
        for i in range(bays + 1):
            yield box(
                f"post-{side}-{i}",
                "post",
                (left + width * i, sign * (edge + 0.022), top / 2),
                (0.044, 0.044, top),
            )
        for row in range(levels):
            z = lip + row * pitch
            yield box(f"bed-{side}-{row}", "trough", (mid, y, z - 0.076), (length, depth, 0.152), bays=bays)
            for i in range(segments):
                # Each linked Blender mesh reaches its outer leaf or fruit at this sample's limit.
                variant = rng.randrange(5)
                intrusion = low + (high - low) * variant / 4
                span = 0.38 + intrusion
                cy = sign * (edge - intrusion + span / 2)
                yield box(
                    f"crop-{side}-{row}-{i}",
                    "foliage",
                    (left + patch * (i + 0.5), cy, z + 0.093),
                    (patch, span, 0.388),
                    variant=variant,
                )
        yield box(f"lights-{side}", "light", (mid, y, top - 0.019), (length, depth, 0.038), bays=bays)
    for end in (left, left + length):
        yield box(f"cap-{end:g}", "return", (end, 0, 0.0175), (0.045, 0.38, 0.035))


def layout_beds(layout):
    """Build a shared row once, then plant just the faces bordering a surveyed aisle."""
    from ..layout import aisle_specs, rack_crop

    def box(name, kind, center, size, **fields):
        return dict(id=name, kind=kind, generated="layout",
                    center=[round(v, 8) for v in center], size=[round(v, 8) for v in size], **fields)

    lanes = aisle_specs(layout)
    faces = {(lane["north_rack"], -1): lane["id"] for lane in lanes}
    faces.update({(lane["south_rack"], 1): lane["id"] for lane in lanes})
    for r in layout["racks"]:
        crop = rack_crop(layout, r)
        key, y, left = r["id"], r["y"], r["x"]
        span, depth, bays = r["bay_length_m"], r["depth_m"], r["bays"]
        length = bays * span
        mid = left + length / 2
        lip, pitch, levels = r["first_lip_m"], r["pitch_m"], r["levels"]
        top = lip + pitch * levels - 0.035
        yield box(f"fans-{key}", "blower", (left - 0.14, y, top / 2), (0.28, depth, top),
                  rack_id=key, levels=levels)
        for side in (-1, 1):
            for i in range(bays + 1):
                yield box(f"post-{key}-{side:+d}-{i}", "post",
                          (left + i * span, y + side * (depth / 2 - 0.022), top / 2),
                          (0.044, 0.044, top), rack_id=key, normal_y=side)
        for level in range(1, levels + 1):
            z = lip + (level - 1) * pitch
            yield box(f"bed-{key}-{level}", "trough", (mid, y, z - 0.076), (length, depth, 0.152),
                      rack_id=key, bays=bays, level=level)
            for side in (-1, 1):
                lane = faces.get((key, side))
                if lane is None:
                    continue
                # Every patch keeps its own organ range. A final partial patch
                # carries the true remainder, never padding with extra plants.
                count = max(1, round(length * crop["plants_per_m"]))
                height = crop["height_m"]
                hanging = 0.101 if crop["species"] == "strawberry" else 0.010
                low, high = crop["encroachment_m"]
                rng = random.Random(f"{layout['seed']}:{key}:{level}:{side}")
                for first in range(0, count, 8):
                    plants = min(8, count - first)
                    variant = rng.randrange(5)
                    reach = low + (high - low) * variant / 4
                    width = min(0.38, depth / 2) + reach
                    cy = y + side * ((depth - width) / 2 + reach)
                    yield box(f"crop-{key}-{lane}-{level}-{first}", "foliage",
                              (left + length * (first + plants / 2) / count, cy, z + (height - hanging) / 2),
                              (length * plants / count, width, height + hanging),
                              rack_id=key, aisle_id=lane, level=level, normal_y=side, variant=variant,
                              plants=plants, reach_m=reach, species=crop["species"])
        if layout["lights"]:
            yield box(f"lights-{key}", "light", (mid, y, top - 0.019), (length, depth, 0.038),
                      rack_id=key, bays=bays, level=levels)
    for lane in lanes:
        key, y = lane["id"], lane["center_y_m"]
        left, right = lane["start_x_m"], lane["end_x_m"]
        if layout["rails"]:
            for side in (-1, 1):
                yield box(f"rail-{key}-{side:+d}", "rail", ((left + right) / 2, y + side * 0.19, 0.0175),
                          (right - left, 0.045, 0.035), aisle_id=key)
        for end, x, side in (("west", left, -1), ("east", right, 1)):
            if layout["rails"]:
                yield box(f"cap-{key}-{end}", "return", (x, y, 0.0175), (0.045, 0.38, 0.035), aisle_id=key)
            if not lane[end + "_open"]:
                height = layout["hall"]["height_m"]
                yield box(f"closed-{key}-{end}", "wall", (x + side * 1.5, y, height / 2),
                          (0.08, lane["width_m"], height), aisle_id=key)
