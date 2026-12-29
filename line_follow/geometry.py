"""Timestamped ground projection and local line estimation in uncorrected Odin.

Input states use the line worker's local socket schema. The estimator neither
opens a camera nor knows about ROS, the simulator, or the Tag window.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import NamedTuple

import cv2
import numpy as np

from .config import LineSettings
from .detector import Detection, Track

# Centreline residual budget in metres. Wider tape must not relax association or fit checks.
_CENTER_TOL = 0.015
# Match correction_native's down-camera clock policy. Never use arrivals merely
# because a same-epoch header is stale.
_EPOCH_NS = 5_000_000_000
_HEADER_NS = 20_000_000
_ARRIVAL_NS = 30_000_000
_FRAME_NS = 120_000_000  # New-frame lifetime, shared with line_reference.hpp.
_CONFIRM_NS = 350_000_000  # Require fresh agreement after several missed updates.
_MIN_SPAN = 0.45  # Same direction observability threshold as the reference consumer.
_MAX_SLOPE = math.tan(math.radians(25))
_WEAK_SIGMA = 0.09  # Radians, for short fragments without reliable heading.
_SIGMA_FLOOR = 0.006  # Retain uncertainty even on a long, perfectly straight fit.
_BIN_M = 0.075  # One vote per short stretch, independent of time spent hovering.
_MAX_BINS = 64
_LEARN_DISTANCE = 1.2  # Actual FCU progress, not the length visible in a single image.
_DISTANCE_ROUNDOFF_M = 1.e-12  # Inclusive distances after summing 100 Hz steps; see TaskFrame.
_LEARN_SLOPE = 0.12  # Metres per metre. Includes a 5 degree heading error (0.0875).
_LEARN_SPEED = 0.13  # m/s, no faster than the reference servo.
_MAX_VOTES = 40  # Enough for twice the learning distance at 7.5 cm spacing.
_MAX_PENDING = 8  # Keep recent proposals for delayed controller echoes.
_MAX_POINTS = 8 * 24  # Detector's bounded candidate count and samples per stripe.
_ZERO = np.zeros(3)


def _left(d: np.ndarray) -> np.ndarray:
    return np.array((-d[1], d[0]))


def _rotation(q: np.ndarray) -> np.ndarray:
    """Convert a normalized FCU-to-raw quaternion (ROS xyzw) to a rotation."""
    x, y, z, w = q
    return np.array((
        (1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)),
        (2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)),
        (2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)),
    ))


@dataclass(frozen=True)
class _Route:
    """Immutable segment expressed in raw horizontal coordinates."""

    start: np.ndarray
    axes: np.ndarray
    floor: float

    @classmethod
    def from_state(cls, state: dict) -> _Route:
        """Invert exactly one extnav mapping, preserving the local Z convention."""
        start = np.asarray(state["start"], dtype=float)
        delta = np.asarray(state["goal"], dtype=float) - start
        origin = np.asarray(state["origin"], dtype=float)
        floor = state["ground_z"] - origin[2]
        if state["corrected"]:
            yaw = state["yaw"]
            c, s = math.cos(yaw), math.sin(yaw)
            inverse = np.array(((c, s), (-s, c)))
            start = inverse @ (start - state["translation"])
            delta = inverse @ delta
        else:
            start = start - origin[:2]
        length = np.linalg.norm(delta)
        if length <= 0.02 or not np.isfinite((*start, length, floor)).all():
            raise ValueError("航段或地面基准无效")
        axis = delta / length
        return cls(start, np.array((axis, _left(axis))), float(floor))

    def slope(self, geometry: dict) -> float:
        """Resolve a line's direction ambiguity using this segment, including return legs."""
        if geometry["span"] < _MIN_SPAN or geometry["direction_quality"] < 0.5:
            return 0.0
        x, y = self.axes @ geometry["direction"]
        return float(y / x) if abs(x) > 1e-6 else math.inf

    def same_basis(self, other: _Route | None) -> bool:
        """Length alone cannot change the station and lateral coordinates of a vote."""
        # Normalizing collinear segments of different lengths can round the unit axis.
        return (other is not None and np.array_equal(self.start, other.start) and self.floor == other.floor and
                np.allclose(self.axes, other.axes, rtol=0., atol=8 * np.finfo(float).eps))


@dataclass(frozen=True)
class _Frame:
    """Camera pose frozen at exposure, with the image's original calibration."""

    stamp_ns: int
    observed_at: np.ndarray
    camera: np.ndarray
    rotation: np.ndarray
    height: float
    k: np.ndarray
    d: np.ndarray
    tape_width_m: float

    def intersect(self, pixels: np.ndarray) -> np.ndarray:
        """Intersect undistorted optical rays with the current raw ground plane."""
        rays = cv2.undistortPointsIter(
            pixels, self.k, self.d, None, None,
            (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 15, 1e-10),
        ).reshape(-1, 2)
        rays = rays @ self.rotation[:, :2].T + self.rotation[:, 2]
        if not np.isfinite(rays).all() or np.any(rays[:, 2] >= -0.1):
            raise ValueError("下视光线与地面无可靠交点")
        return self.camera[:2] - self.height * rays[:, :2] / rays[:, 2:]

    def project(self, point: np.ndarray, axis: np.ndarray) -> tuple:
        """Project a short tape cross section, including perspective foreshortening."""
        along = axis * (self.tape_width_m / 2)
        across = _left(along)
        ground = np.array((point, point - along, point + along, point - across, point + across))
        optical = (ground - self.camera[:2]) @ self.rotation[:2] - self.height * self.rotation[2]
        if np.any(optical[:, 2] <= 0):
            raise ValueError("预测线在相机后方")
        pixels = cv2.projectPoints(optical, _ZERO, _ZERO, self.k, self.d)[0][:, 0]
        tangent = pixels[2] - pixels[1]
        norm = np.linalg.norm(tangent)
        if norm <= 1e-6 or not np.isfinite(pixels).all():
            raise ValueError("预测线投影无效")
        tangent /= norm
        width = abs(float((pixels[4] - pixels[3]) @ _left(tangent)))
        return tuple(pixels[0]), tuple(tangent), width


@dataclass(frozen=True)
class _Measurement:
    """One or more physical tape fragments in the continuous raw frame."""

    stamp_ns: int
    points: np.ndarray
    center: np.ndarray
    axis: np.ndarray
    span: float
    quality: float

    def matches(self, old: _Measurement) -> bool:
        """Require consecutive compatible observations on entry and reacquisition."""
        shift = self.center - old.center
        return (
            0 < self.stamp_ns - old.stamp_ns <= _CONFIRM_NS
            and abs(_left(old.axis) @ shift) <= 2 * _CENTER_TOL + 0.1 * abs(old.axis @ shift)
            and abs(self.axis @ old.axis) >= math.cos(math.radians(12))
        )


def _fit(points: np.ndarray) -> tuple[np.ndarray, float, float]:
    """Fit lateral position against station and downweight isolated crooked patches."""
    center = points.mean(axis=0)
    x, y = (points - center).T
    slope = (x @ y) / max(1e-10, x @ x)
    error = np.abs(y - slope * x)
    if error.max() > _CENTER_TOL:
        weights = _CENTER_TOL / np.maximum(_CENTER_TOL, error)
        center = (weights @ points) / weights.sum()
        x, y = (points - center).T
        slope = ((weights * x) @ y) / max(1e-10, (weights * x) @ x)
    spread = math.sqrt(float(np.mean((y - slope * x) ** 2)))
    return center, float(slope), spread


def _vote(route: _Route, frame: _Frame, current: _Measurement, votes: tuple) -> tuple:
    """Compare measured tape positions at the aircraft station, never servo outputs."""
    station, _ = route.axes @ (frame.observed_at - route.start)
    x, y = route.axes @ (current.center - route.start)
    dx, dy = route.axes @ current.axis
    lateral = y + (station - x) * dy / dx
    # Keep acquisition and last confirmation separate. Slow flight may take
    # longer than a confirmation window to traverse one spatial bin.
    vote = (station, lateral, frame.stamp_ns, frame.stamp_ns)
    if votes:
        s, offset, stamp, seen = votes[-1]
        advance = station - s
        # One bin forward earns a vote. Exactly one bin back still keeps the old evidence.
        if (frame.stamp_ns - seen > _CONFIRM_NS or advance < -_BIN_M - _DISTANCE_ROUNDOFF_M or
                abs(lateral - offset) > 2 * _CENTER_TOL + _LEARN_SLOPE * abs(advance)):
            return (vote,)
        if advance + _DISTANCE_ROUNDOFF_M < _BIN_M:
            return (*votes[:-1], (s, offset, stamp, frame.stamp_ns))
    return (*votes[-(_MAX_VOTES - 1):], vote)


def _straight(route: _Route, votes: tuple, distance: float) -> dict | None:
    """Promote only sustained, slow, straight motion confirmed at distinct stations."""
    if len(votes) < 5 or votes[-1][0] - votes[0][0] + _DISTANCE_ROUNDOFF_M < distance:
        return None
    data = np.asarray(votes)
    center, slope, scatter = _fit(data[:, :2])
    elapsed = (votes[-1][2] - votes[0][2]) * 1e-9
    change = slope * (votes[-1][0] - votes[0][0])
    if (scatter > _CENTER_TOL / 2 or abs(slope) > _LEARN_SLOPE or
            abs(change) > elapsed * _LEARN_SPEED):
        return None
    station = votes[-1][0]
    lateral = center[1] + slope * (station - center[0])
    point = route.start + np.array((station, lateral)) @ route.axes
    direction = (route.axes[0] + slope * route.axes[1]) / math.hypot(1, slope)
    return {"point": point.tolist(), "direction": direction.tolist()}


class _Proposal(NamedTuple):
    """The raw fit and all evidence that must be adopted with it."""

    geometry: dict
    bins: dict[int, np.ndarray]
    track: Track
    votes: tuple
    replace: bool


class Estimator:
    """Project at capture time and return only new verified raw geometry proposals."""

    def __init__(self, K, D, T_fcu_camera, *, require_ack: bool = False,
                 tape_width_m: float = LineSettings.tape_width_mm / 1000):
        if not math.isfinite(tape_width_m) or tape_width_m <= 0:
            raise ValueError("胶带宽度必须为有限正数")
        self.tape_width_m = tape_width_m
        self.k = np.array(K, dtype=float).reshape(3, 3)
        self.d = np.array(D, dtype=float).reshape(-1)
        self.mount = np.array(T_fcu_camera, dtype=float).reshape(4, 4)
        r = self.mount[:3, :3]
        if (
            not all(np.isfinite(a).all() for a in (self.k, self.d, self.mount))
            or min(self.k[0, 0], self.k[1, 1]) <= 0
            or not np.allclose(self.k[2], (0, 0, 1))
            or self.d.size not in (4, 5, 8, 12, 14)
            or not np.allclose(self.mount[3], (0, 0, 0, 1))
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-6)
            or abs(np.linalg.det(r) - 1) > 1e-6
        ):
            raise ValueError("下视相机内参、畸变或 T_fcu_camera 无效")
        self.require_ack = require_ack
        self._epoch = None
        self._route: _Route | None = None
        self._endpoints = None
        self._poses: deque = deque(maxlen=64)
        self._frame: _Frame | None = None
        self._pending: dict[int, _Proposal] = {}
        self._now = self._first = self._last = 0
        self._raw_ns = self._arrival_ns = 0
        self._header_clock = False
        self.time_source = ""
        self.sync_delta_ms: float | None = None
        self._restore(None)

    @property
    def unresolved(self) -> bool:
        """Only an independently confirmed challenge supplies a capture location."""
        return self.unresolved_at is not None

    def _restore(self, seed: dict | None) -> None:
        """Reset estimator state, retaining only evidence echoed by the controller."""
        self.unresolved_at: list[float] | None = None
        self._prior = self._history = seed
        self._track = Track()
        self._bins: dict[int, np.ndarray] = {}
        self._candidate: _Measurement | None = None
        self._votes = self._alternate = ()
        self._confirm = True
        self._pending.clear()
        if seed:
            point = np.asarray(seed["point"], dtype=float)
            self._bins[math.floor(point @ self._bin_axis / _BIN_M)] = point

    def _stage(self, stamp_ns: int, proposal: _Proposal) -> None:
        """Register before the worker attempts to send. Only offline replay commits immediately."""
        if not self.require_ack:
            self._commit(proposal)
            return
        self._pending[stamp_ns] = proposal
        if len(self._pending) > _MAX_PENDING:
            del self._pending[next(iter(self._pending))]

    def _acknowledge(self, seed: dict | None) -> None:
        """Adopt the exact proposal echoed by C++ and keep any newer proposals in flight."""
        stamp = seed["stamp_ns"] if seed else 0
        if stamp in self._pending:
            self._commit(self._pending[stamp])
            self._pending = {k: v for k, v in self._pending.items() if k > stamp}
        elif stamp != (self._history["stamp_ns"] if self._history else 0):
            self._restore(seed)

    def _commit(self, proposal: _Proposal) -> None:
        """Commit short and sustained evidence together, including confirmed line switches."""
        self._history = proposal.geometry
        self._bins = proposal.bins
        self._track = proposal.track
        self._votes = proposal.votes
        if proposal.replace:
            self._prior = None
            self._alternate = ()

    def push(self, state: dict) -> None:
        """Append raw odometry and fence state changes, including in-flight detections."""
        now = int(state["now_ns"])
        arrival = int(state.get("raw_arrival_ns", 0))
        # A host rewind starts a new image timeline, even on a repeated raw packet.
        rewind = now < self._now or 0 < arrival < self._arrival_ns
        self._now = now
        if arrival > 0:
            self._arrival_ns = arrival
        epoch = (state["task"], state["segment"], state["generation"], state["session"],
                 state["revision"], state["known"], state["corrected"])
        seed = state.get("seed")
        if seed and seed["stamp_ns"] > now:
            seed = None
        endpoints = (*state["start"], *state["goal"])
        reset = rewind or epoch != self._epoch
        if reset or endpoints != self._endpoints:
            # A map retarget can change station coordinates without changing revision.
            route = _Route.from_state(state) if state["known"] and state["session"] else None
            reset = reset or (route is not None and not route.same_basis(self._route))
            self._endpoints = endpoints
            self._route = route
        if reset:
            if rewind or epoch != self._epoch:
                self._poses.clear()
                self._last = 0
                if not rewind:
                    self._raw_ns = 0
                if self._epoch is None or epoch[0] != self._epoch[0]:
                    self._header_clock = False
            elif not self.require_ack:
                seed = self._history
            # Drop old station votes and pending snapshots together. A delayed echo
            # can still supply raw geometry, never votes expressed in the old basis.
            self._epoch = epoch
            self._first = self._now
            self._frame = None
            if self._route is not None:
                self._bin_axis = self._route.axes[0]
            self._restore(seed if self._route else None)
        elif self.require_ack and self._route:
            # A new echo can arrive on a repeated raw sample.
            self._acknowledge(seed)
        if self._route is None:
            return
        stamp = int(state["raw_ns"])
        # A control tick can forward the same raw sample many times. It must
        # never refresh a pose by giving it the current tick's timestamp.
        if stamp <= self._raw_ns or arrival <= 0:
            return
        raw = np.asarray(state["raw"], dtype=float)
        q = np.asarray(state["xyzw"], dtype=float)
        if np.isfinite(raw).all() and abs(q @ q - 1) < 0.003:
            # A good pair can correct an initial outlier. Neither a later jump nor
            # an empty history after a rewind can turn a shared clock into a boot clock.
            self._header_clock |= abs(stamp - arrival) <= _EPOCH_NS
            self._raw_ns = stamp
            self._poses.append((stamp, arrival, raw, q))

    def _pose(self, stamp: int) -> tuple[np.ndarray, np.ndarray]:
        """Use compatible sensor stamps, or actual historical receipt times for boot clocks."""
        # Unlike generic odometry queries, images always use the host acquisition clock.
        header = self._header_clock
        self.time_source = "header" if header else "arrival_history"
        index, limit = (0, _HEADER_NS) if header else (1, _ARRIVAL_NS)

        def compatible(sample):
            """Early delivery contradicts a shared clock. A genuine transport delay does not."""
            if header:
                return stamp - sample[1] <= _ARRIVAL_NS
            return abs(sample[0] - sample[1]) > _EPOCH_NS

        before = after = None
        for sample in reversed(self._poses):
            if sample[index] <= stamp:
                before = sample
                break
            after = sample
        nearest = min((s for s in (before, after) if s), key=lambda s: abs(s[index] - stamp), default=None)
        if not nearest or abs(nearest[index] - stamp) > limit or not compatible(nearest):
            raise ValueError("采集时刻缺少同步 raw 位姿")
        self.sync_delta_ms = abs(nearest[index] - stamp) * 1e-6
        raw, q = nearest[2:]
        if (before and after and after[index] - before[index] <= 2 * limit and
                compatible(before) and compatible(after)):
            fraction = (stamp - before[index]) / (after[index] - before[index])
            raw = before[2] + fraction * (after[2] - before[2])
            # Normalized short-arc interpolation avoids antipodal cancellation.
            q1 = -after[3] if before[3] @ after[3] < 0 else after[3]
            q = before[3] + fraction * (q1 - before[3])
        return raw, _rotation(q / np.linalg.norm(q))

    def _prediction(self, frame: _Frame, shape: tuple[int, int]) -> dict:
        """Use a trusted line for ROI only when its projection is on the sensor."""
        route = self._route
        focus = frame.camera[:2] - frame.height * frame.rotation[:2, 2] / frame.rotation[2, 2]
        axis = route.axes[0]
        if self._history:
            g = self._history
            slope = route.slope(g)
            travel = np.linalg.norm(frame.observed_at - g["observed_at"])
            sigma = max(_SIGMA_FLOOR, g["sigma_rad"]) if g["direction_quality"] >= 0.5 else _WEAK_SIGMA
            if abs(slope) > _MAX_SLOPE or travel * sigma >= 0.16:
                self._restore(None)
            elif not self._alternate:
                axis = (axis + slope * route.axes[1]) / math.hypot(1, slope)
                normal = _left(axis)
                point = focus + normal * (normal @ (g["point"] - focus))
                try:
                    uv, direction, width = frame.project(point, axis)
                    if 0 <= uv[0] < shape[1] and 0 <= uv[1] < shape[0]:
                        # High-order distortion outside the calibrated FOV can fold
                        # a remote point back onto the sensor. Verify the inverse ray.
                        ray = frame.intersect(np.array([uv]))[0]
                        if np.linalg.norm(ray - point) < _CENTER_TOL / 2:
                            # A persistent physical line can still define the ROI long
                            # after a precise visual association has become unsafe.
                            track = self._track if travel * sigma < min(self.tape_width_m, _CENTER_TOL) else Track()
                            return {"direction": direction, "width_px": width, "prediction": uv,
                                    "track": track}
                except ValueError:
                    pass  # Off-camera history must not block full-frame reacquisition.
        _, direction, width = frame.project(focus, axis)
        return {"direction": direction, "width_px": width, "prediction": None}

    def predict(self, stamp_ns: int, shape: tuple[int, int]) -> dict:
        """Freeze the camera pose and return original-pixel Detector.detect keywords."""
        self.time_source = ""
        self.sync_delta_ms = None
        route = self._route
        if route is None:
            raise ValueError("等待连续 raw 与有效 extnav 基准")
        if stamp_ns < self._first or stamp_ns <= self._last or self._now - stamp_ns > _FRAME_NS:
            raise ValueError("图像过期、乱序或跨航段")
        raw, rotation = self._pose(stamp_ns)
        camera = raw + rotation @ self.mount[:3, 3]
        optical = rotation @ self.mount[:3, :3]
        height = camera[2] - route.floor
        if height <= _CENTER_TOL or optical[2, 2] >= -0.1:
            raise ValueError("下视相机高度或姿态无效")
        frame = _Frame(stamp_ns, raw[:2], camera, optical, height, self.k, self.d, self.tape_width_m)
        hints = self._prediction(frame, shape)
        self._frame = frame
        self._last = stamp_ns
        return hints

    def _measure(self, frame: _Frame, detection: Detection) -> _Measurement:
        """Check direction, collinearity, and local apparent width before association."""
        route = self._route
        # A straight ground stripe curves in the distorted image. Intersect the
        # measured centers before fitting. Older observations supply endpoints only.
        samples = getattr(detection, "support", ()) or detection.segments
        pixels = np.asarray(samples, dtype=float).reshape(-1, 2)
        if not 2 <= len(pixels) <= _MAX_POINTS or not np.isfinite(pixels).all():
            raise ValueError("巡线端点无效")
        raw = frame.intersect(pixels)
        points = (raw - route.start) @ route.axes.T
        center, slope, scatter = _fit(points)
        span = float(np.ptp(points[:, 0]))
        if abs(slope) > _MAX_SLOPE or span < self.tape_width_m:
            raise ValueError("观测方向不符或线段过短")
        anchor = self._history.get("anchor") if self._history else None
        if scatter > _CENTER_TOL or (not anchor and abs(center[1]) > 0.45):
            raise ValueError("观测不共线或偏离航段")
        axis = (route.axes[0] + slope * route.axes[1]) / math.hypot(1, slope)
        point = route.start + center @ route.axes
        _, _, width = frame.project(point, axis)
        if not 0.55 * width - 1 <= detection.width_px <= 1.6 * width + 1:
            raise ValueError("观测宽度不符")
        return _Measurement(frame.stamp_ns, raw, point, axis, span, float(detection.quality))

    def _conflict(self, current: _Measurement) -> bool:
        """A sequence of small local innovations must not walk away from a proven line."""
        g = self._history
        if not g:
            return False
        anchor = g.get("anchor")
        if anchor:
            delta = current.center - anchor["point"]
            direction = np.asarray(anchor["direction"])
            error = abs(_left(direction) @ delta)
            if error > 0.45:
                raise ValueError("观测偏离已确认直线")
            if error > 2.5 * _CENTER_TOL + 2 * _SIGMA_FLOOR * abs(direction @ delta):
                return True
        ds, dy = self._route.axes @ (current.center - g["point"])
        sigma = g["sigma_rad"] if g["direction_quality"] >= 0.5 else _WEAK_SIGMA
        return abs(dy - self._route.slope(g) * ds) > 2.5 * _CENTER_TOL + 2 * abs(ds) * sigma

    def _estimate(self, frame: _Frame, current: _Measurement, replace: bool) -> tuple[dict, dict]:
        """Pool distinct physical stations and keep weak direction out of the reference."""
        route = self._route
        bins = {} if replace else self._bins.copy()
        heading_known = not replace and self._history and self._history["direction_quality"] >= 0.5
        for measurement in (self._candidate, current):
            if measurement is None:
                continue
            # Build support across successive partial views. Once heading is
            # established, a short local bend only contributes one position.
            support = measurement.points
            if heading_known and measurement.span < _MIN_SPAN:
                support = (measurement.center,)
            for point in support:
                key = math.floor(point @ self._bin_axis / _BIN_M)
                old = bins.pop(key, None)
                bins[key] = point if old is None else (old + point) / 2
        while len(bins) > _MAX_BINS:
            del bins[next(iter(bins))]
        data = (np.asarray(list(bins.values())) - route.start) @ route.axes.T
        center, slope, scatter = _fit(data)
        span = max(float(np.ptp(data[:, 0])), current.span)
        # Tape bending and mounting uncertainty cannot be averaged away at one station.
        sigma = max(_SIGMA_FLOOR, math.sqrt(2) * max(_CENTER_TOL / 2, scatter) / max(_CENTER_TOL, span))
        if span < _MIN_SPAN and heading_known:
            slope = route.slope(self._history)
            span = self._history["span"]
            sigma = self._history["sigma_rad"]
        elif not replace and self._prior and self._prior["direction_quality"] >= 0.5:
            # A new epoch supplies no old support endpoints. Blend the independently
            # observed heading, never invent a second position at the end of its span.
            prior_sigma = max(_SIGMA_FLOOR, self._prior["sigma_rad"])
            weight = sigma**2 / (sigma**2 + prior_sigma**2)
            slope += weight * (route.slope(self._prior) - slope)
            span = max(span, self._prior["span"])
            sigma = min(sigma, prior_sigma)
        quality = max(0., 1 - sigma / _WEAK_SIGMA) if span >= _MIN_SPAN else 0.
        station, lateral = route.axes @ (current.center - route.start)
        if quality >= 0.5:
            if abs(slope) > _MAX_SLOPE:
                raise ValueError("历史方向不符")
            model = center[1] + slope * (station - center[0])
            lateral += np.clip(model - lateral, -_CENTER_TOL / 2, _CENTER_TOL / 2)
        else:
            slope, sigma = 0., _WEAK_SIGMA
        tangent = (route.axes[0] + slope * route.axes[1]) / math.hypot(1, slope)
        point = route.start + np.array((station, lateral)) @ route.axes
        # Two consistent detections are required before accepting even a short fragment.
        previous = current.quality if replace else (
            self._candidate.quality if self._candidate else self._history["position_quality"])
        geometry = {
            "point": point.tolist(), "direction": tangent.tolist(),
            "observed_at": frame.observed_at.tolist(), "stamp_ns": int(frame.stamp_ns),
            "position_quality": 1 - (1 - current.quality) * (1 - 0.5 * previous),
            "direction_quality": quality, "span": span, "sigma_rad": sigma,
        }
        # Preserve the original wire representation for default-width replay archives.
        if self.tape_width_m != LineSettings.tape_width_mm / 1000:
            geometry["tape_width_m"] = self.tape_width_m
        return geometry, bins

    def update(self, detection: Detection) -> tuple[dict | None, str]:
        """Consume one predicted frame. Never reissue an old estimate for a missing line."""
        self.unresolved_at = None
        frame = self._frame
        if frame is None or frame.stamp_ns != detection.stamp_ns:
            return None, "无对应采集帧或基准已变更"
        self._frame = None
        try:
            if self._now - frame.stamp_ns > _FRAME_NS:
                raise ValueError("处理结果已过期")
            if not detection.valid:
                raise ValueError(detection.reason)
            if not 0.45 <= detection.quality <= 1 or not detection.width_px > 0:
                raise ValueError("观测质量无效")
            current = self._measure(frame, detection)
            independent = (not detection.assisted and current.quality >= .75 and
                           current.span >= _MIN_SPAN)
            replace = self._conflict(current)
            anchor = self._history.get("anchor") if self._history else None
            if replace:
                # Drop ROI bias during the challenge. A short competitor must not
                # replace an established line, even if the latter is occluded.
                self._candidate = None
                self._confirm = True
                self._alternate = _vote(self._route, frame, current, self._alternate) if independent else ()
                distance = 2 * _LEARN_DISTANCE if anchor else _MIN_SPAN
                if not _straight(self._route, self._alternate, distance):
                    return None, "观测偏离可信延长线"
                if anchor:
                    s, offset = self._alternate[-1][:2]
                    x, y = self._route.axes @ (self._history["point"] - self._route.start)
                    prior = abs(y + self._route.slope(self._history) * (s - x))
                    # After a switch we cold-start inside the ordinary acquisition gate.
                    margin = 2 * max(self.tape_width_m, _CENTER_TOL)
                    if abs(offset) + margin >= prior or abs(offset) > .45:
                        # Pair the FCU location with the exposure, not the later control tick.
                        self.unresolved_at = frame.observed_at.tolist()
                        return None, "保留已确认直线"
                anchor = None
            elif self._confirm or not self._history or frame.stamp_ns - self._history["stamp_ns"] > _CONFIRM_NS:
                self._alternate = ()
                if self._candidate is None or not current.matches(self._candidate):
                    self._candidate = current
                    return None, "等待连续观测确认"
            else:
                self._candidate = None
            geometry, bins = self._estimate(frame, current, replace)
            # Challenge frames qualify a switch but never count as adopted evidence.
            votes = () if replace else self._votes
            if independent:
                votes = _vote(self._route, frame, current, votes)
                if votes[-1][2] == frame.stamp_ns:
                    anchor = _straight(self._route, votes, _LEARN_DISTANCE) or anchor
            if anchor:
                geometry["anchor"] = anchor
        except ValueError as error:
            self._candidate = None
            self._alternate = ()
            self._confirm = True
            return None, str(error)
        self._candidate = None
        self._confirm = False
        track = (Track() if replace else self._track).observe(detection)
        self._stage(frame.stamp_ns, _Proposal(geometry, bins, track, votes, replace))
        return geometry, "重新确认直线" if replace else "观测有效"
