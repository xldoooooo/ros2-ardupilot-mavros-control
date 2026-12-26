"""Standalone ENU overview with clickable defects, turns and a shared elevation cursor."""

from bisect import bisect_left
from html import escape
from math import ceil, floor

from ..report import _sparse

# The same projected coordinates are used in the standalone SVG and the HTML cursor.
WIDTH = 1000
LEFT = 53
RIGHT = WIDTH - 27


def _continuous(trace, gaps):
    """Do not draw a solid line across an interval rejected by the trajectory scorer."""
    start = 0
    for gap in gaps:
        end = bisect_left(trace, gap["end_t"], lo=start, key=lambda p: p[0])
        if end > start:
            yield trace[start:end]
            start = end
    if start < len(trace):
        yield trace[start:]


def plot(scene, trace, coverage, clearance):
    """Draw only recorded positions. Keep plan extents, gaps and clearance distinct."""
    world = scene.get("world", {})
    plan = scene.get("inspection_plan") or {}
    layout = world.get("layout") or {}
    crop = world.get("crop") or {}
    aisles = plan.get("aisles") or coverage.get("aisles") or []
    racks = list(layout.get("racks", []))
    if not aisles and crop.get("length_m"):
        # The original single-aisle scene is centred on y=0 and shares the ENU origin.
        depth, width = crop["rack_depth_m"], crop["aisle_width_m"]
        racks = [
            {
                "x": crop["start_x_m"],
                "y": sign * (width + depth) / 2,
                "depth_m": depth,
                "length_m": crop["length_m"],
            }
            for sign in (-1, 1)
        ]
    xs = [0, *(r[1] for r in trace)]
    ys = [0, *(r[2] for r in trace)]
    for rack in racks:
        length = rack.get("length_m") or rack["bays"] * rack["bay_length_m"]
        xs.extend([rack["x"], rack["x"] + length])
        ys.extend([rack["y"] + sign * rack["depth_m"] / 2 for sign in (-1, 1)])
    for lane in aisles:
        xs.extend([lane["start_x_m"], lane["end_x_m"]])
        ys.append(lane["center_y_m"])
    x0, x1 = floor(min(xs)) - 1, ceil(max(xs)) + 1
    y0, y1 = min(ys), max(ys)
    scale = min((RIGHT - LEFT) / (x1 - x0), 314 / max(1, y1 - y0))
    height = max(87, (y1 - y0) * scale)
    top = 15
    axis = top + height + 15
    x_offset = (LEFT + RIGHT - scale * (x0 + x1)) / 2
    y_offset = top + (height + scale * (y0 + y1)) / 2

    def x(n):
        return round(x_offset + n * scale, 2)

    def y(n):
        return round(y_offset - n * scale, 2)

    svg = [
        (
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {axis + 118:.1f}" '
            'font-family="Noto Sans CJK SC, sans-serif" font-size="13" fill="#496270" role="img" '
            'aria-label="东向右、北向上。仿真真值轨迹与下方的高度曲线">'
        ),
        '<rect width="100%" height="100%" fill="#f7faf9"/>',
        (
            '<defs><pattern id="rack" width="7" height="7" patternUnits="userSpaceOnUse">'
            '<rect width="7" height="7" fill="#dee8e5"/><path d="M0 7 L7 0" stroke="#c8d8d4"/></pattern></defs>'
        ),
    ]
    for label in range(x0, x1 + 1):
        if label % (5 if x1 - x0 > 20 else 2) == 0:
            svg.append(
                f'<path d="M{x(label)} {top} V{axis}" stroke="#d4e3df" stroke-dasharray="3 3"/>'
                f'<text x="{x(label)}" y="{axis + 16:.1f}" text-anchor="middle">{label}</text>'
            )
    svg.append(f'<text x="980" y="{axis + 16:.1f}" text-anchor="end">东 / m</text><text x="14" y="19">北 ↑</text>')
    for rack in racks:
        length = rack.get("length_m") or rack["bays"] * rack["bay_length_m"]
        svg.append(
            f'<rect x="{x(rack["x"])}" y="{y(rack["y"] + rack["depth_m"] / 2)}" '
            f'width="{length * scale:.2f}" height="{rack["depth_m"] * scale:.2f}" fill="url(#rack)" '
            f'stroke="#becfca" rx="2"><title>{escape(str(rack.get("id", "栽培架")))}</title></rect>'
        )
    for lane in aisles:
        ident = escape(str(lane["aisle_id"]))
        h = y(lane["center_y_m"])
        svg.append(
            f'<text x="42" y="{h + 4}" text-anchor="end" font-weight="600">{ident}</text>'
            f'<path d="M{x(lane["start_x_m"])} {h} H{x(lane["end_x_m"])}" '
            'stroke="#91acb3" stroke-width="1.6" stroke-dasharray="5 4"/>'
        )
    if pad := plan.get("pad"):
        svg.append(
            f'<circle cx="{x(pad["x"])}" cy="{y(pad["y"])}" '
            f'r="{scale * pad["radius_m"]:.2f}" fill="#d9ece5" stroke="#61998e" stroke-dasharray="4 3"/>'
            f'<text x="{x(pad["x"])}" y="{y(pad["y"]) + 19}" text-anchor="middle">起降</text>'
        )
    if trace:
        segments = list(_continuous(trace, coverage.get("trajectory_gaps", [])))
        for segment in segments:
            pts = " ".join(f"{x(xi)},{y(yi)}" for _, xi, yi, _ in segment)
            svg.append(
                f'<polyline points="{pts}" fill="none" stroke="#007d72" stroke-width="2.7" '
                'stroke-linecap="round" stroke-linejoin="round"/>'
            )
        for segment in segments[1:]:
            t, tx, ty, _ = segment[0]
            svg.append(
                f'<g data-time="{float(t)}" transform="translate({x(tx)} {y(ty)})">'
                '<path d="M-5 -5L5 5 M5 -5L-5 5" stroke="#c23b35" stroke-width="3"/>'
                "<title>真值轨迹中断</title></g>"
            )
        points = plan.get("checkpoints") or [w for w in scene.get("waypoints", []) if w.get("inspection")]
        for xx, yy in sorted({(p["x"], p["y"]) for p in points}):
            svg.append(f'<circle cx="{x(xx)}" cy="{y(yy)}" r="4" fill="white" stroke="#007d72" stroke-width="2"/>')
        for lane in coverage.get("aisles", []):
            for start, end in lane.get("gaps", []):
                svg.append(
                    f'<path d="M{x(start)} {y(lane["center_y_m"])} H{x(end)}" '
                    'stroke="#c23b35" stroke-width="5" stroke-linecap="round"/>'
                )
        for i, crossing in enumerate(coverage.get("transitions", []), 1):
            t = crossing.get("start_t")
            if t is None:
                continue
            _, tx, ty, _ = min(trace, key=lambda r: abs(r[0] - t))
            color = "#3264aa" if crossing.get("complete") else "#c23b35"
            if crossing.get("end_t") is not None:
                for segment in segments:
                    pts = " ".join(f"{x(px)},{y(py)}" for s, px, py, _ in segment if t <= s <= crossing["end_t"])
                    if pts:
                        svg.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="3.8"/>')
            svg.append(
                f'<g data-time="{float(t)}" transform="translate({x(tx)} {y(ty)})">'
                f'<circle r="9" fill="{color}"/><text fill="white" y="4" '
                f'text-anchor="middle" font-size="11">{i}</text></g>'
            )
        if clearance.get("t") is not None:
            t = clearance["t"]
            _, tx, ty, _ = min(trace, key=lambda r: abs(r[0] - t))
            svg.append(
                f'<g data-time="{float(t)}" transform="translate({x(tx)} {y(ty)})">'
                '<path d="M0 0V-9" stroke="#d7601e" stroke-width="2"/>'
                '<path d="M0 -22 L9 -8 H-9 Z" fill="#d7601e" stroke="white" stroke-width="1.5"/>'
                f"<title>最小净空 {1000 * clearance['clearance_m']:.3f} mm</title></g>"
            )
        seconds = trace[-1][0] - trace[0][0]
        bottom = axis + 88
        z_max = max(1, ceil(max(r[3] for r in trace)))
        for segment in segments:
            start = LEFT + (segment[0][0] - trace[0][0]) * (RIGHT - LEFT) / (seconds or 1)
            altitude = " ".join(
                f"{LEFT + (t - trace[0][0]) * (RIGHT - LEFT) / (seconds or 1):.2f},{bottom - 51 * z / z_max:.1f}"
                for t, _, _, z in _sparse(segment, 2000)
            )
            svg.append(
                f'<path d="M{start:.2f} {bottom} L{altitude} V{bottom} Z" fill="#cee9e3"/>'
                f'<polyline points="{altitude}" stroke="#007d72" stroke-width="2" fill="none"/>'
            )
        svg.append(
            f'<text x="41" y="{bottom - 46}" text-anchor="end">{z_max} m</text>'
            f'<text x="41" y="{bottom}" text-anchor="end">0</text>'
        )
        for i in range(6):
            xx = LEFT + (RIGHT - LEFT) * i / 5
            svg.append(
                f'<text x="{xx}" y="{bottom + 19}" text-anchor="middle">'
                f"{trace[0][0] + i * seconds / 5:.1f} s</text>"
            )
        svg.append(
            f'<rect data-height="1" x="{LEFT}" y="{bottom - 56}" width="{RIGHT - LEFT}" '
            'height="60" fill="transparent"/>'
        )
    else:
        svg.append(f'<text x="500" y="{axis + 64}" text-anchor="middle">无真值轨迹</text>')
    svg.append("</svg>")
    return "".join(svg), {"scale": scale, "x": x_offset, "y": y_offset, "left": LEFT, "right": RIGHT, "axis": axis}
