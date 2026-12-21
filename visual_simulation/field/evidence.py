"""Render a reproducible contact sheet of the overlapping tile observations."""

import cv2 as cv
import numpy as np


def _label(canvas, text, x, y, size=0.55, color=(248, 246, 242)):
    cv.putText(canvas, text, (x, y), cv.FONT_HERSHEY_SIMPLEX, size, color, 1, cv.LINE_AA)


def gap_sheet(views, results, images):
    """Show the terminal tape tip, four tile joints and the final tag together."""
    sheet = np.full((1240, 1944, 3), (42, 33, 24), np.uint8)
    _label(sheet, "FIELD   /   End of tape to Tag 2", 36, 43, 0.94)
    _label(
        sheet,
        "Read each panel left to right. +X points up. Line1 rotated 180 deg. Source frames start at 0.",
        36,
        77,
        0.6,
    )
    _label(
        sheet,
        "J1 to J4 = 3 tile pitches. 0.60 m is an estimate. Red circle = tape tip, cyan = Tag 2.",
        36,
        105,
        0.6,
    )
    for k, (view, result, frames) in enumerate(zip(views, results, images)):
        left, top = 36 + (k % 2) * 956, 160 + (k // 2) * 551
        title = (
            f"{view['label']}    |    local pitch {result['last_tile_pitch_m']:.3f} m"
            f"    |    gap with common pitch {result['gap_common_pitch_m']:.3f} m"
        )
        _label(sheet, title, left, top, 0.66)
        for j, (index, lower, upper) in enumerate(view["floor"]):
            source = frames[index]
            h, w = source.shape[:2]
            x = left + j * 228
            y = top + 47
            crop = w // 2 - h // 4
            frame = cv.resize(source[:, crop : crop + h // 2], (216, 432), interpolation=cv.INTER_AREA)
            _label(sheet, f"#{index}", x, y - 12)
            for label, v in zip((1 + min(j, 2), 2 + min(j, 2)), (lower, upper)):
                row = round(v * 432 / h)
                cv.line(frame, (0, row), (58, row), (0, 230, 255), 2)
                cv.line(frame, (166, row), (215, row), (0, 230, 255), 2)
                baseline = row - 6 if row > 23 else row + 21
                cv.rectangle(frame, (0, baseline - 16), (29, baseline + 3), (48, 38, 27), -1)
                _label(frame, f"J{label}", 4, baseline, 0.49, (0, 230, 255))
            if j == 0:
                u, v = view["terminal"]
                centre = (round((u - crop) * 432 / h), round(v * 432 / h))
                cv.circle(frame, centre, 11, (40, 40, 251), 2, cv.LINE_AA)
            if j == 3:
                corners = np.array(result["tags"][2]["official_corners_px"])
                pts = np.rint((corners - (crop, 0)) * (432 / h)).astype(np.int32)
                cv.polylines(frame, [pts], True, (255, 232, 60), 2, cv.LINE_AA)
            sheet[y : y + 432, x : x + 216] = frame
        prefix = result["terminal_to_joint1_tiles"]
        suffix = result["joint4_to_tag2_m"]
        _label(
            sheet,
            f"Tip to J1 = {prefix:.3f} tiles      J4 to centre = {suffix:.3f} m      Tag edge = 0.150 m",
            left,
            top + 508,
            0.58,
        )
    return sheet


def registration_sheet(original, clean, coverage, checks):
    """Compare linked layers and the eleven transverse landing-mat checks."""
    from .mosaic import BOUNDS

    xmin, _, xmax, _ = BOUNDS
    sheet = np.full((1210, 1944, 3), (42, 33, 24), np.uint8)
    _label(sheet, "FIELD   /   Registration and movable layers", 44, 48, 0.96)
    _label(
        sheet,
        "+X right   +Y up   |   ground metres   |   photographic reconstruction   |   pixel spacing 1 mm",
        44,
        83,
        0.60,
    )
    left, width = 76, 1800
    scale = width / (xmax - xmin)
    for i, (name, image) in enumerate(
        [
            ("01    Rectified source panels", original),
            ("02    Reconstructed background with tape and prints removed", clean),
            (
                "03    White = photo    |    gray = overlap    |    dark gray = restored    |    black = extended",
                coverage,
            ),
        ]
    ):
        y = 142 + i * 326
        _label(sheet, name, left, y - 16, 0.64)
        sample = cv.resize(image, (width, 264), interpolation=cv.INTER_AREA)
        if sample.ndim == 2:
            sample = cv.cvtColor(sample, cv.COLOR_GRAY2BGR)
        sheet[y : y + 264, left : left + width] = sample
        for value in (1, 0, -1):
            _label(sheet, str(value), 38, y + 136 - round(scale * value), 0.44)
        for value in range(15):
            x = left + round(scale * (value - xmin))
            cv.line(sheet, (x, y + 264), (x, y + 270), (196, 185, 162))
            _label(sheet, str(value), x - 6, y + 287, 0.47)
    residual = np.array([c["delta_y_m"] for c in checks]) * 1000
    _label(sheet, "Cross-pass lateral residuals at mat midpoints (mm)", left, 1116, 0.63)
    for i, value in enumerate(residual):
        x = left + 104 * i
        _label(sheet, f"{i + 1:02d}", x, 1152, 0.5, (206, 182, 148))
        _label(sheet, f"{value:+.1f}", x, 1184, 0.6)
    _label(sheet, f"RMS {np.mean(residual**2) ** 0.5:.2f} mm", 1300, 1150, 0.74)
    _label(sheet, "Internal consistency only. Shared mat anchors.", 1300, 1185, 0.57)
    return sheet
