"""Find dark tape in a mono8 frame without hidden state, ROS or map access.

Coordinates and widths are always in original (distorted) pixel units.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

import cv2
import numpy as np

Point = tuple[float, float]
Segment = tuple[float, float, float, float]
# A projection can be foreshortened or locally bent. Wider angle disagreements
# cannot reliably be assigned to this leg.
_MIN_ALIGNMENT = math.cos(math.radians(25))
_MIN_ASPECT = 3.5  # A tag cell or a small seam notch is not a stripe.
_MAX_CANDIDATES = 8  # Bound full-resolution refinement even in busy scenes.
# Without a calibrated width, unresolved floor joints cannot be disambiguated
# by colour. Only applies to uncalibrated playback, never projected thin tape.
_MIN_UNCALIBRATED_FRACTION = .0065
# At 15 Hz three independent long, clear observations are needed for association.
_TRACK_GATE = .55
_TRACK_LIFETIME_NS = 350_000_000  # Never bridge the estimator's reconfirmation window.
_LONG = 9.  # Minimum length in tape widths for recovery and association.
_WIDTH_VARIATION = .20  # Relative tolerance for uniform tape profiles.


@dataclass(frozen=True)
class Detection:
    """Time and disjoint visible spans, with no extrapolation through occlusions."""

    stamp_ns: int
    valid: bool
    quality: float
    reason: str
    segments: tuple[Segment, ...] = ()
    width_px: float = 0.0
    used_roi: bool = False
    fallback: bool = False
    preprocess_ms: float = 0.0
    detect_ms: float = 0.0
    # Undistort the measured centres before fitting physical geometry. Endpoints
    # of the display chord do not lie on the tape in a wide-angle camera.
    support: tuple[Point, ...] = ()
    assisted: bool = False  # Could not have been selected without fresh history.


@dataclass(frozen=True)
class Track:
    """Short-lived association evidence, independent of the persistent physical line."""

    stamp_ns: int = 0
    strength: float = 0.
    width_px: float = 0.  # Used only when a calibrated projection is unavailable.

    def at(self, stamp_ns):
        """Decay in capture time, including image outages and skipped frames."""
        age = stamp_ns - self.stamp_ns
        if not 0 <= age < _TRACK_LIFETIME_NS:
            return 0.
        return max(0., self.strength - age / (2 * _TRACK_LIFETIME_NS))

    def observe(self, result: Detection):
        """Only independent observations can renew evidence or increase its weight."""
        if not result.valid or result.assisted or result.quality < .75:
            return self
        if self.strength and result.stamp_ns <= self.stamp_ns:
            return self
        if not any(math.dist(s[:2], s[2:]) >= _LONG * result.width_px for s in result.segments):
            return self
        strength = min(1., self.at(result.stamp_ns) + .35 * result.quality)
        return Track(result.stamp_ns, strength, result.width_px)


@dataclass(eq=False)
class _Stripe:
    center: Point
    axis: Point
    length: float
    width: float
    quality: float = 0.0
    support: tuple[Point, ...] = ()
    spans: tuple[Segment, ...] = ()

    def segment(self, shape) -> Segment:
        """Clip along the fitted axis. Independent coordinate clamps bias heading."""
        x, y = self.center
        dx, dy = self.axis
        h, w = shape
        lo, hi = -.5 * self.length, .5 * self.length
        for p, v, bound in ((x, dx, w), (y, dy, h)):
            if abs(v) > 1e-8:
                a, b = -p / v, (bound - 1 - p) / v
                lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
        return x + lo * dx, y + lo * dy, x + hi * dx, y + hi * dy


def _roi(shape, axis, point, width):
    """Cover the predicted stripe across the sensor, including drift and pose error."""
    h, w = shape
    dx, dy = axis
    x, y = point
    pad = max(.12 * min(w, h), 6 * (width or 0))
    if abs(dx) < abs(dy):
        a, b = x - y * dx / dy, x + (h - y) * dx / dy
        return max(0, int(min(a, b) - pad)), 0, min(w, int(max(a, b) + pad)), h
    a, b = y - x * dy / dx, y + (w - x) * dy / dx
    return 0, max(0, int(min(a, b) - pad)), w, min(h, int(max(a, b) + pad))


def _mask(small, axis):
    """Suppress texture and one-pixel notches while retaining oblique tape."""
    # Relative cutoff keeps the texture of shadowed mats out of the foreground.
    level = min(96, max(46, .6 * cv2.mean(small)[0]))
    mask = cv2.threshold(small, level, 255, cv2.THRESH_BINARY_INV)[1]
    # Open only along the major axis to keep narrow and oblique lines.
    kernel = np.ones((3, 1) if abs(axis[1]) >= abs(axis[0]) else (1, 3), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def _separate(mask, axis, width, scale, short_side):
    """Remove over-wide transverse runs without shrinking either edge of thin tape."""
    # Keep the full cross section at oblique angles. Without a calibration use
    # a conservative image fraction, never the dimensions of a narrow ROI.
    # Open across 2.25 projected widths, beyond even the loose contour gate.
    radius = max(2., scale * (1.125 * width if width else .02 * short_side))
    rx, ry = round(radius * axis[1]), round(-radius * axis[0])
    cols, rows = 2 * abs(rx) + 1, 2 * abs(ry) + 1
    if rows > mask.shape[0] or cols > mask.shape[1]:
        return None
    kernel = np.zeros((rows, cols), np.uint8)
    cv2.line(kernel, (abs(rx) - rx, abs(ry) - ry), (abs(rx) + rx, abs(ry) + ry), 1)
    wide = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, borderType=cv2.BORDER_CONSTANT,
                            borderValue=0)
    return cv2.subtract(mask, wide) if cv2.countNonZero(wide) else None


def _candidates(mask, origin, shape, axis, width):
    """Check every connected fragment, including separated ones, with the same gates."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    sx, sy = shape[1] / mask.shape[1], shape[0] / mask.shape[0]
    out = []
    for contour in contours:
        _, _, w, h = cv2.boundingRect(contour)
        if min(w, h) < 2 or max(w, h) < 7:
            continue
        (x, y), (a, b), angle = cv2.minAreaRect(contour)
        length, breadth = max(a, b), min(a, b)
        if breadth < .75 or length < 2 * breadth:
            continue
        area = cv2.contourArea(contour)
        if area < .28 * breadth * length:
            continue
        # Mean cross-section tolerates a gently curved stripe inside its rectangle.
        thick = (area / length + 1) * math.sqrt(sx * sy)
        length = (length + 1) * math.sqrt(sx * sy)
        if length < _MIN_ASPECT * thick or (width and not .40 * width < thick < 1.85 * width):
            continue
        angle = math.radians(angle + (90 if b > a else 0))
        dx, dy = math.cos(angle), math.sin(angle)
        match = dx * axis[0] + dy * axis[1]
        if abs(match) >= _MIN_ALIGNMENT:
            center = (origin[0] + (x + .5) * sx - .5, origin[1] + (y + .5) * sy - .5)
            out.append(_Stripe(center, (dx, dy) if match > 0 else (-dx, -dy), length, thick))
    return sorted(out, key=lambda candidate: -candidate.length)[:_MAX_CANDIDATES]


# Bilateral profiles sample the original image rather than upscaling a binary mask.
_NORMAL = np.r_[np.linspace(-1.25, 1.25, 31), -2, 2, -3, 3, -4, 4].astype(np.float32)[None, :]
_ALONG = np.linspace(-.46, .46, 24, dtype=np.float32)[:, None]


def _refine(gray, stripe, axis, width):
    """Resolve sub-sampling bias and reject one-sided edges and irregular texture."""
    x, y = stripe.center
    dx, dy = stripe.axis
    tangent = _ALONG * stripe.length
    normal = _NORMAL * stripe.width
    samples = cv2.remap(gray, x + dx * tangent - dy * normal, y + dy * tangent + dx * normal,
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float32)
    dark = samples[:, 13:18].mean(axis=1)
    light = np.minimum(samples[:, :5].mean(axis=1), samples[:, 26:31].mean(axis=1))
    contrast = light - dark
    level = ((light + dark) * .5)[:, None]
    inside = samples[:, :31] < level
    start = np.argmax(inside, axis=1)
    end = inside.shape[1] - 1 - np.argmax(inside[:, ::-1], axis=1)
    # Crossing interpolation removes the several-pixel quantisation of a wide
    # tape profile. Discard sections lacking an exterior sample on both sides.
    bounded = (start > 1) & (end < 29)
    rows = np.arange(len(samples))
    left_in = samples[rows, start]
    right_in = samples[rows, end]
    left = start - (level[:, 0] - left_in) / np.maximum(1, samples[rows, start - 1] - left_in)
    right = end + (level[:, 0] - right_in) / np.maximum(1, samples[rows, end + 1] - right_in)
    thickness = (right - left) * stripe.width / 12
    expected = width or stripe.width
    ok = (bounded & (contrast > np.maximum(28, .32 * light))
          & (thickness > .56 * expected) & (thickness < 1.55 * expected))
    count = np.count_nonzero(ok)
    if count < .7 * len(samples):
        return False
    # Shadows of a paper edge can have two gradients and the right width.
    # Require a black core on most profiles, allowing local glare on the rest.
    if np.count_nonzero(ok & (2 * dark < light)) < len(samples) / 2:
        return False
    # The slope may have either sign. Orient every accepted segment along the leg.
    offset = ((left + right - 30) * (stripe.width / 24))[ok]
    along = tangent[:, 0][ok]
    points = np.column_stack((x + dx * along - dy * offset, y + dy * along + dx * offset))
    ux, uy, cx, cy = map(float, cv2.fitLine(points, cv2.DIST_L2, 0, .01, .01).ravel())
    if ux * dx + uy * dy < 0:
        ux, uy = -ux, -uy
    thick = float(thickness[ok].mean())
    if thickness[ok].std() > _WIDTH_VARIATION * thick or stripe.length < _MIN_ASPECT * thick:
        return False
    if width is None and thick < _MIN_UNCALIBRATED_FRACTION * min(gray.shape):
        return False
    alignment = ux * axis[0] + uy * axis[1]
    if alignment < _MIN_ALIGNMENT:
        return False
    if stripe.length < _LONG * thick:
        # A broken black tag border has dark cells on the inside. With very
        # little longitudinal support, require isolated and aligned tape.
        if np.max((samples[:, 31:] < level).mean(axis=0)) > .25:
            return False
        # A short uncalibrated arc of a shoe or cable can pass the black-core test.
        if width is None and alignment < math.cos(math.radians(10)):
            return False
    # Keep end points within the observed span even if some support rows failed.
    shift = (x - cx) * ux + (y - cy) * uy
    stripe.center = cx + shift * ux, cy + shift * uy
    stripe.axis = ux, uy
    stripe.width = thick
    stripe.support = tuple(map(tuple, points.tolist()))
    stripe.quality = float((count / len(samples)) * (.55 + .25 * min(1, contrast[ok].mean() / 90)
                                                   + .20 * min(1, stripe.length / (18 * thick))))
    return stripe.quality >= .45


def _collinear(main, other):
    """Never turn a Tag edge or a second, parallel stripe into a continuous line."""
    ax, ay = main.axis
    bx, by = other.axis
    cross = (other.center[0] - main.center[0]) * ay - (other.center[1] - main.center[1]) * ax
    return (ax * bx + ay * by > .98 and abs(cross) < main.width
            and .65 < other.width / main.width < 1.5)


def _extract(gray, small, origin, shape, axis, width, scale):
    """Try intact contours first. Split wide junctions only if no stripe passes."""
    mask = _mask(small, axis)
    candidates = _candidates(mask, origin, shape, axis, width)
    stripes = [s for s in candidates if _refine(gray, s, axis, width)]
    if stripes or (width and _LONG * width >= math.hypot(*shape)) or not cv2.countNonZero(mask):
        return stripes, bool(candidates)
    separate = _separate(mask, axis, width, scale, min(gray.shape))
    if separate is None:
        return [], bool(candidates)
    # A cut through a tag must not manufacture isolated short border segments.
    extra = _candidates(separate, origin, shape, axis, width)
    stripes = [s for s in extra if s.length >= _LONG * s.width
               and _refine(gray, s, axis, width) and s.length >= _LONG * s.width]
    return stripes, bool(candidates or extra)


def _near(stripe, prediction, axis, width, radius):
    """Compare the measured stripe to the projected line at the same station."""
    dx, dy = axis
    x, y = stripe.center
    cross = (x - prediction[0]) * dy - (y - prediction[1]) * dx
    return (abs(cross) < radius * width and .65 < stripe.width / width < 1.5
            and stripe.axis[0] * dx + stripe.axis[1] * dy > .98)


def _matches_prior(stripe, prediction, axis, width):
    """History must not promote a wider ruler over an independently visible tape."""
    # Allow one pixel of sampling error on thin stripes. Keep the broader gate
    # for detecting rivals and ordinary acquisition, including off-axis views.
    return (abs(stripe.width - width) <= max(1., _WIDTH_VARIATION * width)
            and _near(stripe, prediction, axis, width, 1.5))


def _choose(stripes, axis, prediction, width):
    """Prefer a unique compatible group. A nearby rival keeps the result ambiguous."""
    def score(s):
        return s.length * s.quality

    best = max(stripes, key=score)
    group = [s for s in stripes if _collinear(best, s)]
    ambiguous = any(s.length > .55 * best.length and s not in group for s in stripes)
    close = [] if prediction is None else [
        s for s in stripes if _matches_prior(s, prediction, axis, width)]
    if close and (ambiguous or best not in close):
        main = max(close, key=score)
        group = [main] + [s for s in stripes if s is not main and _collinear(main, s)]
        if (main.quality < .7 or main.length < _LONG * main.width or
                any(_near(s, prediction, axis, width, 2.5) for s in stripes if s not in group)):
            return None
        return main, group[:_MAX_CANDIDATES], True
    if ambiguous:
        return None
    return best, group[:_MAX_CANDIDATES], bool(best.spans)


def _guided(gray, point, axis, width):
    """Seek actual dark runs normal to a recent projected line, even without a contour."""
    dx, dy = axis
    reach = 2 * math.hypot(*gray.shape)
    x, y, u, v = _Stripe(point, axis, reach, width).segment(gray.shape)
    length = math.hypot(u - x, v - y)
    if length < _LONG * width:
        return None
    # Four samples per width across, up to three per width along. A transverse
    # obstruction reaching the sampling boundary must not become a clipped stripe.
    count = min(192, math.ceil(3 * length / width) + 1)
    station = np.linspace(0, length, count, dtype=np.float32)
    across = np.arange(-12, 13, dtype=np.float32) * (.25 * width)
    t = station[:, None]
    sample = cv2.remap(gray, x + dx * t - dy * across, y + dy * t + dx * across,
                       cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    level = min(96, max(46, .6 * cv2.mean(sample)[0]))
    row, edge = np.nonzero(np.diff(np.pad((sample <= level).astype(np.int8), ((0, 0), (1, 1)))))
    row, start, stop = row[::2], edge[::2], edge[1::2]
    mid = (start + stop - 1) * .5 - 12
    use = ((start > 0) & (stop < sample.shape[1]) & (abs(mid) <= 6)
           & (stop - start >= 3) & (stop - start <= 6))
    row, mid = row[use], mid[use]
    # Discard sections with competing runs instead of fitting their midpoint.
    unique = np.bincount(row)[row] == 1
    row = row[unique]
    if len(row) < 12:
        return None
    offset = mid[unique] * (.25 * width)
    points = np.column_stack((x + dx * station[row] - dy * offset,
                              y + dy * station[row] + dx * offset))
    ax, ay, cx, cy = map(float, cv2.fitLine(points, cv2.DIST_HUBER, .25 * width, .01, .01).ravel())
    if ax * dx + ay * dy < 0:
        ax, ay = -ax, -ay
    delta = points - (cx, cy)
    good = np.abs(delta @ (-ay, ax)) < .4 * width
    row, along = row[good], (delta @ (ax, ay))[good]
    if len(row) < 12 or len(row) < .7 * (row[-1] - row[0] + 1):
        return None
    length = float(along[-1] - along[0])
    center = (along[0] + along[-1]) * .5
    stripe = _Stripe((cx + ax * center, cy + ay * center), (ax, ay), length, width)
    if (length < _LONG * width or not _refine(gray, stripe, axis, width)
            or not _matches_prior(stripe, point, axis, width)):
        return None
    # Keep only visible spans on the refined axis. Geometry uses real bilateral
    # centres, never these display chords or the predicted positions.
    ax, ay = stripe.axis
    cx, cy = stripe.center
    along = (points[good] - stripe.center) @ stripe.axis
    spans = []
    for run in np.split(along, np.flatnonzero(np.diff(row) > 1) + 1):
        if len(run) >= 2:
            spans.append((cx + ax * run[0], cy + ay * run[0],
                          cx + ax * run[-1], cy + ay * run[-1]))
    if not 0 < len(spans) <= _MAX_CANDIDATES:
        return None
    stripe.spans = tuple(spans)
    return stripe


class Detector:
    """Use the image-space projection for gating, with same-frame wide reacquisition."""

    def __init__(self, scale: float = .25, use_roi: bool = True):
        if not 0 < scale <= 1:
            raise ValueError("scale must be in (0, 1]")
        self.scale = scale
        self.use_roi = use_roi

    def detect(self, gray: np.ndarray | None, stamp_ns: int, *,
               direction: Point = (0., -1.), width_px: float | None = None,
               prediction: Point | None = None, track: Track = Track()) -> Detection:
        """Use recent evidence to find or associate stripes, never as a measurement."""
        if gray is None or not gray.size:
            return Detection(stamp_ns, False, 0., "image_missing")
        if gray.ndim != 2 or gray.dtype != np.uint8:
            return Detection(stamp_ns, False, 0., "bad_image")
        norm = math.hypot(*direction)
        if (not math.isfinite(norm) or norm <= 0 or
                width_px is not None and (not math.isfinite(width_px) or width_px <= 0) or
                prediction is not None and not all(map(math.isfinite, prediction))):
            return Detection(stamp_ns, False, 0., "bad_prediction")
        axis = (direction[0] / norm, direction[1] / norm)
        h, w = gray.shape
        full = (0, 0, w, h)
        areas = [full]
        if self.use_roi and prediction is not None:
            box = _roi(gray.shape, axis, prediction, width_px)
            if box != full and min(box[2] - box[0], box[3] - box[1]) >= 16:
                areas.insert(0, box)
        # Reserve at least three samples across a projected thin stripe.
        scale = max(self.scale, min(1., 3. / width_px)) if width_px else self.scale
        prior_width = width_px or track.width_px
        trusted = (prediction is not None and track.at(stamp_ns) >= _TRACK_GATE
                   and 0 < prior_width < min(gray.shape) and 0 <= prediction[0] < w
                   and 0 <= prediction[1] < h)
        pre_ms = detect_ms = 0.
        for i, (left, top, right, bottom) in enumerate(areas):
            then = time.perf_counter_ns()
            crop = gray[top:bottom, left:right]
            size = max(1, round(crop.shape[1] * scale)), max(1, round(crop.shape[0] * scale))
            small = crop if scale == 1 else cv2.resize(crop, size, interpolation=cv2.INTER_LINEAR)
            ready = time.perf_counter_ns()
            stripes, attempted = _extract(gray, small, (left, top), crop.shape, axis, width_px, scale)
            reason = "unreliable" if attempted else "no_line"
            # A valid parallel stripe can hide the loss of the projected stripe.
            # Inspect the latter even when the ordinary detector found a rival.
            if (trusted and not i and
                    not any(_matches_prior(s, prediction, axis, prior_width) for s in stripes)):
                guided = _guided(gray, prediction, axis, prior_width)
                if guided:
                    stripes.append(guided)
            selection = None
            if stripes:
                selection = _choose(stripes, axis, prediction if trusted else None, prior_width)
                reason = "ambiguous"
                if selection and trusted and not i and len(areas) > 1:
                    # A lone, off-track ROI hit must not preempt wide reacquisition.
                    if not _near(selection[0], prediction, axis, prior_width, 2.5):
                        selection = None
            pre_ms += (ready - then) / 1e6
            detect_ms += (time.perf_counter_ns() - ready) / 1e6
            if selection:
                main, group, assisted = selection
                segments = tuple(span for s in group for span in (s.spans or (s.segment(gray.shape),)))
                return Detection(stamp_ns, True, main.quality, "observed", segments, main.width,
                                 len(areas) > 1, bool(i), pre_ms, detect_ms,
                                 tuple(p for s in group for p in s.support), assisted)
        return Detection(stamp_ns, False, 0., reason, used_roi=len(areas) > 1,
                         fallback=bool(i), preprocess_ms=pre_ms, detect_ms=detect_ms)


def overlay(gray: np.ndarray, detection: Detection) -> np.ndarray:
    """Draw only explicitly requested diagnostics on a copy at the input resolution."""
    canvas = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR) if gray.ndim == 2 else gray.copy()
    for x1, y1, x2, y2 in detection.segments:
        cv2.line(canvas, (round(x1), round(y1)), (round(x2), round(y2)), (0, 220, 255), 2, cv2.LINE_AA)
    label = f"{detection.stamp_ns} ns  {detection.reason}  q={detection.quality:.2f}"
    cv2.putText(canvas, label, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, .65, (40, 180, 60), 2, cv2.LINE_AA)
    return canvas
