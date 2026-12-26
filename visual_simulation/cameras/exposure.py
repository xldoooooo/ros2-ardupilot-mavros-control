"""Absolute exposure times and deterministic sensor readout.

One clock serves all active consumers. No view, image or transport backpressure
is used as a physical time source.
"""

import hashlib
import uuid
from fractions import Fraction
from functools import lru_cache

import cv2
import numpy as np

from ..camera import LENS_STRIDE, _effects, _inverse_lens

# Exposure times are nanoseconds relative to the current simulation origin.
NS = 1_000_000_000


class ExposureClock:
    """Generate 0-based per-camera sequences from rational periods and a common origin."""

    def __init__(self, cameras, *, group_origins=None):
        groups = group_origins or {}
        self.periods = {}
        for name, camera in cameras.items():
            start = groups.get(camera.get("sync_group", "mission"), 0) + camera.get("phase_ns", 0)
            fps = Fraction(str(camera["fps"]))
            if type(start) is not int or start < 0 or not 0 < fps <= NS:
                raise ValueError(f"{name} 需要非负整数时基和不少于 1 ns 的周期")
            period = NS / fps
            self.periods[name] = (start, period.numerator, period.denominator)
        self.seek()

    def seek(self, now_ns=0):
        """Change sessions. Start at the first absolute slot on or after the new cursor."""
        if type(now_ns) is not int or now_ns < 0:
            raise ValueError("曝光时钟须为非负整数纳秒")
        self.session_id = str(uuid.uuid4())
        self.previous_ns = now_ns - 1
        self.next_seq = {key: self._count(key, now_ns - 1) for key in self.periods}
        self.unsubscribed = dict.fromkeys(self.periods, 0)
        return self.session_id

    def time_ns(self, name, seq):
        """Round one absolute rational time to the nearest ns, ties to even."""
        phase, numerator, denominator = self.periods[name]
        whole, rest = divmod(seq * numerator, denominator)
        if rest * 2 > denominator or (rest * 2 == denominator and whole % 2):
            whole += 1
        return phase + whole

    def _count(self, name, now_ns):
        phase, numerator, denominator = self.periods[name]
        k = max(0, (now_ns - phase) * denominator // numerator + 1)
        # A not-yet-reached fractional time can round down onto the current ns.
        return k + int(self.time_ns(name, k) <= now_ns)

    def due(self, now_ns, active=None):
        """Return scheduled slots through now, advancing inactive clocks without backfill."""
        if type(now_ns) is not int or now_ns < 0 or now_ns < self.previous_ns:
            raise ValueError("曝光时钟倒退或非法，跳转请先 seek 并启用新会话")
        active = self.periods.keys() if active is None else set(active)
        if active - self.periods.keys():
            raise ValueError(f"未知订阅相机 {active - self.periods.keys()}")
        events = []
        for name, start in self.next_seq.items():
            end = self._count(name, now_ns)
            if name in active:
                for seq in range(start, end):
                    events.append({"camera_id": name, "seq": seq, "exposure_ns": self.time_ns(name, seq)})
            else:
                self.unsubscribed[name] += end - start
            self.next_seq[name] = end
        self.previous_ns = now_ns
        return sorted(events, key=lambda event: (event["exposure_ns"], event["camera_id"]))


def _seed(camera, exposure_ns, stage):
    # Camera selection and arrival order cannot perturb another exposure's RNG.
    key = f"{camera['camera_id']}:{camera['seed']}:{exposure_ns}:{stage}".encode()
    return int.from_bytes(hashlib.sha256(key).digest()[:8], "little")


def delivery(camera, exposure_ns):
    """Return the requested delay in ns and simulated loss, before any real queue loss."""
    effects = camera["effects"]
    if effects["drop"] == effects["jitter_s"] == 0:
        return round(effects["delay_s"] * NS), False
    rng = np.random.default_rng(_seed(camera, exposure_ns, "transport"))
    delay = effects["delay_s"] + rng.uniform(-1, 1) * effects["jitter_s"]
    return max(0, round(delay * NS)), bool(rng.random() < effects["drop"])


@lru_cache(maxsize=4)
def _scan_grid(width, height, intrinsics, distortion):
    """Cache a sparse ray grid including a border for pixel-centred linear interpolation."""
    step = LENS_STRIDE
    x = (np.arange(-1, (width + step - 1) // step + 1) + .5) * step - .5
    y = (np.arange(-1, (height + step - 1) // step + 1) + .5) * step - .5
    grid = np.stack(np.meshgrid(x, y), axis=-1)
    k, d = np.asarray(intrinsics, float).reshape(3, 3), np.asarray(distortion, float)
    if d.any():
        grid = _inverse_lens(grid, k, d).reshape(grid.shape)
    rays = (grid - k[:2, 2]) / k.diagonal()[:2]
    return rays.astype(np.float32), (y + .5) / height - .5


def optical_rate(previous, current, dt):
    """Mean angular velocity in optical axes, including any movement of the joint."""
    delta = previous.T @ current
    # Rodrigues rounds small rotations to zero. The skew part tends to the rotation vector.
    if delta.trace() > 3 - 1e-8:
        skew = delta - delta.T
        return np.array([skew[2, 1], skew[0, 2], skew[1, 0]]) / (2 * dt)
    return cv2.Rodrigues(delta)[0].ravel() / dt


def _rolling(image, camera, angular_velocity):
    """Reproject row rays for constant optical angular rate about the lens centre."""
    rate = np.asarray(angular_velocity, dtype=float)
    if rate.shape != (3,) or not np.isfinite(rate).all():
        raise ValueError("滚动快门需要光学系三轴角速度 rad/s")
    if not rate.any():
        return image
    h, w = image.shape[:2]
    k, d = (np.asarray(camera[key], dtype=np.float64) for key in ("K", "D"))
    span = camera["effects"]["rolling_shutter_s"]
    # Use the existing lens interpolation stride. A dense projectPoints call would
    # also allocate a Jacobian of hundreds of MB per full-resolution camera.
    rays, phase = _scan_grid(w, h, tuple(k.ravel()), tuple(d))
    rotations = np.asarray([cv2.Rodrigues(dt * rate)[0] for dt in phase * span], np.float32)
    xyz = rays @ rotations[:, :, :2].transpose(0, 2, 1) + rotations[:, None, :, 2]
    x, y = (xyz[:, :, :2] / xyz[:, :, 2:]).transpose(2, 0, 1)
    if d.any():
        k1, k2, p1, p2, k3 = d
        r2 = x*x + y*y
        radial = 1 + r2 * (k1 + r2 * (k2 + k3 * r2))
        x, y = (x * radial + 2 * p1*x*y + p2 * (r2 + 2*x*x),
                y * radial + 2 * p2*x*y + p1 * (r2 + 2*y*y))
    uv = np.stack((x * k[0, 0] + k[0, 2], y * k[1, 1] + k[1, 2]), axis=-1)
    step = LENS_STRIDE
    mapping = cv2.resize(uv, None, fx=step, fy=step, interpolation=cv2.INTER_LINEAR)
    return cv2.remap(image, mapping[step:step+h, step:step+w], None, cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT)


def readout(image, camera, exposure_ns, angular_velocity=None):
    """Simulate rolling scan and read noise on uncompressed pixels exactly once."""
    effects = camera["effects"]
    if effects["rolling_shutter_s"]:
        image = _rolling(image, camera, angular_velocity)
    if effects["noise_std"]:
        image = _effects(image, {"noise_std": effects["noise_std"]}, _seed(camera, exposure_ns, "readout"))
    return image
