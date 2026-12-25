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
