"""Rectify local floor patches, retain photographic distractors and mask movable parts.

The manual tie points in atlas.yaml describe these particular recordings only.
This module is used during asset preparation, never by the control or Tag chain.
"""

from __future__ import annotations

from pathlib import Path

import cv2 as cv
import numpy as np
import yaml

from .survey import CENTRES, TAG_SIZE, TILE_PITCH, markers

PPM = 1000  # Texture sampling in pixels/metre, independent of the survey uncertainty.
BOUNDS = (-0.9, -1.1, 14.1, 1.1)
OBSERVED = (-0.5, -0.95, 13.76, 0.95)  # Guaranteed photographed region across all panels.
# Measured offsets from tag centres to the interlock midlines and the final mat edge.
JOINTS = np.interp(np.arange(12), [0, 5, 11], [-0.133, 4.904, 10.928])
FEATHER = 12  # Blend adjacent strips over ±12 mm, avoiding hard exposure steps.
RESTORED, OVERLAP, MEASURED = 80, 160, 255  # Values in the coverage mask, zero = extension.


def atlas():
    return yaml.safe_load(Path(__file__).with_name("atlas.yaml").read_text(encoding="utf-8"))


def _print_corners(x):
    return np.float32([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * (TAG_SIZE / 2) + np.float32([x, 0])


def print_texture(image, tag):
    """Return a 225 mm square centred on the tag, with a two-cell margin per side."""
    side = 225
    target = (side - 1) / 2 - _print_corners(0)[:, ::-1] * PPM
    matrix = cv.getPerspectiveTransform(markers(image)[tag], target)
    return cv.warpPerspective(image, matrix, (side, side))


def _mat_transform(i, pixels):
    start, end = JOINTS[i : i + 2]
    xy = [[end, 0.155], [end, -0.845], [start, -0.845], [start, 0.155]]
    return cv.getPerspectiveTransform(np.float32(pixels), np.float32(xy))


def compare_legs(spec):
    """Compare independent annotations at each mat midpoint after registration."""
    estimates = []
    pairs = zip(spec["mat_corners"].items(), spec["paired_checks"], strict=True)
    for i, ((frame, corners), (other, a, b, other_corners)) in enumerate(pairs):
        left = cv.perspectiveTransform(np.float32([[a]]), _mat_transform(i, corners))
        right = cv.perspectiveTransform(np.float32([[b]]), _mat_transform(i, other_corners))
        observations = sorted([(frame, left[0, 0]), (other, right[0, 0])])
        outbound, inbound = observations[0][1], observations[1][1]
        estimates.append(
            {
                "mat": i + 1,
                "frames": [index for index, _ in observations],
                "out_xy_m": outbound.tolist(),
                "return_xy_m": inbound.tolist(),
                "delta_y_m": float(outbound[1] - inbound[1]),
            }
        )
    return estimates


def _panels(flight, spec):
    """Yield bounds and pixel-to-world maps, ordered from the first to last tag."""
    patches = []
    for i, (frame, pixels) in enumerate(spec["mat_corners"].items()):
        start, end = JOINTS[i : i + 2]
        patches.append([frame, start, end, _mat_transform(i, pixels)])
    # The nearest tile joint lies 116 mm before the final tag centre.
    first = CENTRES[2] - 0.116 - 3 * TILE_PITCH
    for i, (frame, pixels) in enumerate(spec["tile_corners"].items()):
        start = first + i * TILE_PITCH
        end = start + TILE_PITCH
        xy = [[end, 0.696], [end, -0.504], [start, -0.504], [start, 0.696]]
        # Include the actual tip of the tape in the same panel as the nearest tile joint.
        cut = 10.80 if i == 0 else start
        patches[-1][2] = cut
        patches.append([frame, cut, end, cv.getPerspectiveTransform(np.float32(pixels), np.float32(xy))])
    for tag, frame, start, end in spec["tag_panels"]:
        corners = markers(flight.read(frame))[tag]
        # Local affine fit avoids extrapolating a small printed square's
        # noisy projective terms to the whole image width.
        linear = np.linalg.lstsq(np.c_[corners, np.ones(4)], _print_corners(CENTRES[tag]), rcond=None)[0]
        for patch in patches:
            if patch[1] <= start < patch[2]:
                patch[2] = start
            elif patch[1] < end <= patch[2]:
                patch[1] = end
        patches.append([frame, start, end, np.vstack((linear.T, [0, 0, 1]))])
    yield from sorted(patches, key=lambda p: p[1])


def _x(x):
    return round((x - BOUNDS[0]) * PPM)


def _y(y):
    return round((BOUNDS[3] - y) * PPM)


def _blend_light(strip, x):
    """Match exposure across a cut within a mat without smoothing its texture."""
    column = _x(x)
    delta = strip[:, column + 16 : column + 48].mean(axis=1) - strip[:, column - 48 : column - 16].mean(
        axis=1
    )
    # Interpolate the low-frequency light difference over 15 cm on each side.
    profile = cv.blur(delta[:, None], (1, 95))
    span = round(0.15 * PPM)
    weights = np.r_[np.linspace(0, 0.5, span), np.linspace(-0.5, 0, span)]
    a, b = span - FEATHER, span + FEATHER
    weights[a:b] = np.linspace(weights[a], weights[b - 1], b - a)
    edge = strip[:, column - span : column + span]
    edge[:] = np.clip(edge + profile * weights[None, :, None], 0, 255)


def mosaic(flight, spec):
    """Stitch the observed strip and record the exact frame and transform of each part."""
    canvas = np.zeros((_y(BOUNDS[1]), _x(BOUNDS[2]), 3), np.uint8)
    coverage = np.zeros(canvas.shape[:2], np.uint8)
    start, _, end, _ = OBSERVED
    transform = np.array([[PPM, 0, _x(0) - 0.5], [0, -PPM, _y(0) - 0.5], [0, 0, 1]])
    manifest = []
    for frame, a, b, matrix in _panels(flight, spec):
        left = max(_x(start), _x(a) - FEATHER)
        right = min(_x(end), _x(b) + FEATHER)
        warp = np.array([[1, 0, -left], [0, 1, 0], [0, 0, 1]]) @ transform @ matrix
        source = flight.read(frame)
        size = (right - left, len(canvas))
        patch = cv.warpPerspective(source, warp, size, borderMode=cv.BORDER_REFLECT)
        valid = cv.warpPerspective(
            np.full(source.shape[:2], MEASURED, np.uint8), warp, size, flags=cv.INTER_NEAREST
        )
        if left != _x(start):
            w = FEATHER * 2
            mix = np.linspace(0, 1, w)[None, :, None]
            patch[:, :w] = canvas[:, left : left + w] * (1 - mix) + patch[:, :w] * mix
            valid[:, :w] = np.where((valid[:, :w] & coverage[:, left : left + w]) > 0, OVERLAP, 0)
        canvas[:, left:right] = patch
        coverage[:, left:right] = valid
        manifest.append(dict(flight.metadata(frame), x_m=[a, b], pixel_to_world=matrix.tolist()))

    # Extend with other bare terrazzo at the same joint phase. Avoid copying
    # the labels, the hazard stripe, or any part of the tape into the margins.
    canvas[:, : _x(start)] = canvas[:, _x(11.72) : _x(12.12)]
    canvas[:, _x(end) :] = canvas[:, _x(11.96) : _x(12.30)]
    for x in (0.37, 4.65, 5.46, 10.80, 12.86):
        _blend_light(canvas, x)
    return canvas, coverage, manifest


def clean_background(original, coverage):
    """Replace annotated prints and tape with samples from adjacent clean floor."""
    clean = original.copy()
    # Restore bare terrazzo in the recesses, including the joint under each label.
    for tag, centre in enumerate(CENTRES):
        rows = slice(_y(0.127), _y(-0.127))
        src = 11.60 if tag == 1 else 12.62
        tile = original[rows, _x(src - 0.142) : _x(src + 0.127)]
        columns = slice(_x(centre - 0.142), _x(centre + 0.127))
        target = clean[rows, columns]
        tone = np.median(target[:, -8:]) - np.median(tile[:, -8:])
        h, w = tile.shape[:2]
        v, u = np.mgrid[:h, :w]
        mix = np.clip(np.minimum.reduce([u, v, w - 1 - u, h - 1 - v]) / 7, 0, 1)[:, :, None]
        target[:] = target * (1 - mix) + np.clip(tile + tone, 0, 255) * mix
        coverage[rows, columns] = RESTORED

    # One tooth pitch over, matching the mat texture and its transverse seams.
    rows = slice(_y(0.043), _y(-0.034))
    distances = np.arange(rows.stop - rows.start)
    weights = np.clip(np.minimum(distances, distances[::-1]) / 14, 0, 1)[:, None, None]
    for a, b in ((0.145, 4.900), (5.185, 10.945)):
        columns = slice(_x(a), _x(b))
        target = clean[rows, columns]
        patch = original[_y(-0.037) : _y(-0.114), columns]
        target[:] = target * (1 - weights) + patch * weights
        coverage[rows, columns] = RESTORED
    return clean
