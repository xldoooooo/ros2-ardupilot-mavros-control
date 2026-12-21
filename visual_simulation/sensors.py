"""Sensor-only perturbations and independent exposure/delivery schedules."""

from math import hypot, radians

import numpy as np

from .coordinates import fcu_velocity, rotate_xy, wrap
from .extensions import periodic_bias


class Odin:
    """Generate driver-contract odom←FCU poses and body-frame twists."""

    def __init__(self, experiment, seed):
        self.params = experiment["odin"]
        self.offset = experiment["offset"]
        self.rng = np.random.default_rng(seed)
        self.previous = None
        self.distance = self.turn = 0.0
        for key in ("bias", "drift_s", "drift_m", "turn_rad", "noise"):
            setattr(self, key, np.asarray(self.params[key], dtype=float))

    def sample(self, seconds, pose, velocity, gyro=(0.0, 0.0, 0.0)):
        """Return an observation and separate injection metadata, never mutate truth."""
        if self.previous is not None:
            self.distance += hypot(pose[0] - self.previous[0], pose[1] - self.previous[1])
            self.turn += abs(wrap(pose[5] - self.previous[5]))
        self.previous = tuple(pose)
        if any(a <= seconds < b for a, b in self.params["outages"]):
            return None
        bias = self.bias + seconds * self.drift_s + self.distance * self.drift_m + self.turn * self.turn_rad
        for when, x, y, angle in self.params["jumps"]:
            if when <= seconds:
                bias += [x, y, angle]
        if self.params["wave"]:
            bias += periodic_bias(self.params["wave"], seconds)
        dx, dy, degrees = (bias + self.rng.normal(scale=self.noise)).tolist()
        angle = radians(degrees)
        px, py = rotate_xy(pose, angle)
        bx, by, bz = self.offset
        raw = [px + dx - bx, py + dy - by, pose[2] - bz, pose[3], pose[4], wrap(pose[5] + angle)]
        # Model a drifting pose solution with independently measured body velocity.
        # Position jumps therefore do not create fictitious velocity impulses.
        observation = {"pose": raw, "velocity": fcu_velocity(pose, velocity), "gyro": list(gyro)}
        injection = {
            "bias": [dx, dy, angle],
            "error": [px + dx - pose[0], py + dy - pose[1], angle],
            "distance_m": self.distance,
            "accumulated_turn_rad": self.turn,
        }
        return observation, injection


class Exposures:
    """Select exposures by source time, with a deterministic independent RNG."""

    def __init__(self, options, seed):
        self.options = options
        self.rng = np.random.default_rng([seed, 1])
        self.frame = self.dropped = 0
        self.next = None
        self.fps = options["fps"]
        self.changes = iter(options["fps_changes"])
        self.change = next(self.changes, None)

    def due(self, seconds):
        """Select at most one current frame, count skipped ticks without backfilling."""
        if self.next is None:
            # No exposures exist before the receiver has fitted the source clock.
            self.next = seconds
        while self.change is not None and self.change[0] <= seconds:
            self.next, self.fps = self.change
            if not self.frame:
                self.next = seconds
            self.change = next(self.changes, None)
        if seconds + 1e-9 < self.next:
            return None
        missed = int((seconds + 1e-9 - self.next) * self.fps)
        self.next += (missed + 1) / self.fps
        self.frame += missed + 1
        self.dropped += missed
        jitter = self.options["jitter_s"]
        delay = max(0.0, self.options["delay_s"] + float(self.rng.uniform(-jitter, jitter)))
        lost = bool(self.rng.random() < self.options["drop"])
        self.dropped += int(lost)
        return {
            "frame": self.frame,
            "fps": self.fps,
            "lost": lost,
            "delay_s": delay,
            "missed": missed,
            "dropped": self.dropped,
        }
