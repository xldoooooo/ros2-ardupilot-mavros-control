"""Motor phase and fixed-step, delayed rotor wakes for the greenhouse.
Only the visual simulator imports this module. No wall clock, hardware API
or control path is used. Build the optional CPU kernel with --build.
"""

import argparse
import ctypes
import hashlib
import math
import subprocess
from dataclasses import dataclass, fields
from functools import cache
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from ..camera import camera_transform
from ..coordinates import wrap
from .propeller import HEIGHT_M, MOTORS, TIP

HZ = 120  # Physics only. Never derive this step from the display or camera rate.
WAKE = 65  # 0.533 s history covers the entire near field at nominal convection.
SPAN = 32  # Contiguous organ rows in each wake support test.
G = 9.80665  # m/s²
DIRECTION = np.array([s for _, _, s in MOTORS])
IDENTITY = np.eye(4)
FLOW = Path(__file__).with_name("flow.cpp")
SWEEP = FLOW.with_name("sweep.cpp")  # Native static path audit shares the same optional build.
BUILD = ".venv/bin/python -m visual_simulation.factory.dynamics --build"
# Reference modal mass [kg], frequency [Hz], damping ratio, drag coefficient.
# Fruit frequency is replaced per pedicel using the gravity pendulum below.
MODES = {
    "leaf": (0.0018, 3.15, 0.15, 1.08),
    "small": (0.0009, 4.9, 0.19, 0.97),
    "flower": (0.00035, 5.5, 0.20, 0.91),
    "fruit": (0.012, 0, 0.12, 0.56),
}


@dataclass(frozen=True)
class Physics:
    """Optional world.dynamics values in SI units except rpm. See physics.md."""

    mass_kg: float = 3.0  # ArduPilot SIM_Frame.h default model.
    hover_rpm: float = 6000.0  # Static-thrust scale for the synthetic 260.7 mm prop.
    motor_tau_s: float = 0.038  # Similar F450 bench, not identified on this airframe.
    rho: float = 1.225
    thrust_scale: float = 1.0
    stiffness: float = 1.0
    damping: float = 1.0
    ambient_m_s: tuple = (0.0, 0.0, 0.0)
    fan_m_s: float = 0.0  # Fans at the entrance, positive X.
    turbulence: float = 0.16  # Dimensionless RMS scale, zero without flow.
    reset_gap_s: float = 2.0  # Never interpolate across cuts in a recording.

    def __post_init__(self):
        for k in fields(self):
            v = getattr(self, k.name)
            if k.name == "ambient_m_s":
                if np.shape(v) != (3,) or not np.isfinite(v).all():
                    raise ValueError("ambient_m_s 需要有限的 ENU 三分量")
            elif not math.isfinite(v) or v < 0 or (v == 0 and k.name not in ("fan_m_s", "turbulence", "thrust_scale")):
                raise ValueError(f"无效动力学参数 {k.name}")
        # The fastest torsion mode has omega*dt < 1.5 at this limit.
        if self.stiffness > 10:
            raise ValueError("120 Hz 植株积分支持的 stiffness 最大为 10")


def _binary():
    """An incompatible table layout must never reach an older native function."""
    version = hashlib.sha256(FLOW.read_bytes() + SWEEP.read_bytes()).hexdigest()[:16]
    return FLOW.parents[1] / "local" / "flow" / f"wake-{version}.so"


def build():
    """Compile a CPU-only shared library outside the production ROS tree."""
    path = _binary()
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as tmp:
        output = Path(tmp) / path.name
        subprocess.run(
            ["g++", "-std=c++17", "-Wall", "-Wextra", "-O3", "-fPIC", "-shared", FLOW, SWEEP, "-o", output],
            check=True,
        )
        output.replace(path)
    print(path)


@cache
def _step():
    try:
        fn = ctypes.CDLL(str(_binary())).plant_step_v2
    except (OSError, AttributeError) as exc:
        raise RuntimeError(f"缺少当前版本的植株动力学库，请运行 {BUILD}") from exc
    buffer = np.ctypeslib.ndpointer(np.float32, flags=("C_CONTIGUOUS", "ALIGNED"))
    fn.argtypes = [ctypes.c_size_t, buffer, buffer, buffer, buffer, ctypes.c_int, ctypes.c_int, ctypes.c_float,
                   buffer, ctypes.c_size_t]
    fn.restype = None
    return fn


@cache
def _pack():
    """The two entry points operate on the same versioned native tables."""
    try:
        fn = ctypes.CDLL(str(_binary())).plant_pack_v2
    except (OSError, AttributeError) as exc:
        raise RuntimeError(f"缺少当前版本的植株动力学库，请运行 {BUILD}") from exc
    buffer = np.ctypeslib.ndpointer(np.float32, flags=("C_CONTIGUOUS", "ALIGNED"))
    ids = np.ctypeslib.ndpointer(np.int32, flags=("C_CONTIGUOUS", "ALIGNED", "WRITEABLE"))
    fn.argtypes = [ctypes.c_size_t, buffer, buffer, ctypes.c_size_t, buffer, ids, buffer, ctypes.c_bool]
    fn.restype = ctypes.c_size_t
    return fn


def _fans(tips, crop, speed):
    """Nearest outlet, with axial spread and centre speed decaying downstream."""
    if not speed:
        return np.zeros(len(tips))
    x, y, z = tips.T
    dx = x - (crop["start_x_m"] - 0.23)
    dy = np.abs(y) - 0.5 * (crop["aisle_width_m"] + crop["rack_depth_m"])
    z0, pitch = crop["first_lip_m"] + 0.185, crop["pitch_m"]
    dz = z - z0 - pitch * np.clip(np.rint((z - z0) / pitch), 0, crop["levels"] - 1)
    width = 0.17 + np.maximum(0, dx) * 0.11
    return np.where(dx > 0, speed * 0.17 / width * np.exp(-0.5 * (dy**2 + dz**2) / width**2), 0)


def _organs(organs, crop, p, layout, parts):
    """Prepare the immutable Organ table once. No nearest-plant search per frame."""
    if not len(organs):
        return np.empty((0, 19), np.float32)
    kind, root, tip, normal, area = zip(*organs)
    root, tip, normal, area = map(np.asarray, (root, tip, normal, area))
    arm = tip - root
    length = np.linalg.norm(arm, axis=1)
    n = np.linalg.norm(normal, axis=1)
    if (length < 0.001).any() or (n < 1e-6).any() or (area <= 0).any():
        raise ValueError("植株需要非零叶柄、法向与受风面积")
    mass, freq, damping, cd = np.array([MODES[k] for k in kind]).T
    fruit = np.asarray(kind) == "fruit"
    omega2 = np.where(fruit, G / length + 12.0 * p.stiffness, (2 * np.pi * freq) ** 2 * p.stiffness)
    coeff = 0.5 * p.rho * cd * area
    limit = np.minimum(0.42 * length, 0.073)  # Finite travel, m. Root weight is zero.
    fan = _fans(tip, crop, p.fan_m_s)
    face = np.zeros((len(organs), 2))
    if layout:
        racks = {r["id"]: r for r in layout["racks"]}
        def assign(sl, rack, sign):
            face[sl] = (rack["y"] + sign * rack["depth_m"] / 2, sign)
            if p.fan_m_s:
                local = tip[sl] - [0, rack["y"], 0]
                fan[sl] = _fans(local, dict(rack, start_x_m=rack["x"], aisle_width_m=0, rack_depth_m=0),
                                p.fan_m_s)
        for part, box in parts:
            if part.count:
                assign(slice(part.begin, part.begin + part.count), racks[box["rack_id"]], box["normal_y"])
        # Standalone wind probes may have no GLB binding. Associate their roots
        # with the nearest planted rack face instead of defaulting to aisle 1.
        if not face[:, 1].any():
            faces = [(r, s) for r in racks.values() for s in (-1, 1)]
            nearest = np.argmin([np.abs(root[:, 1] - (r["y"] + s * r["depth_m"] / 2)) for r, s in faces], axis=0)
            for idx, (rack, sign) in enumerate(faces):
                assign(nearest == idx, rack, sign)
        if not np.all(np.abs(face[:, 1]) == 1):
            raise ValueError("多廊植株与架面绑定不完整")
    data = np.column_stack((
        tip, normal / n[:, None], arm / length[:, None], coeff, 1 / mass, omega2,
        2 * damping * p.damping * np.sqrt(omega2), limit, length, fruit, fan, face,
    )).astype(np.float32)
    if data.shape != (len(organs), 19) or not np.isfinite(data).all():
        raise ValueError("无效植株器官参数")
    return data


def _input(values, size):
    value = np.asarray(values, dtype=float)
    if value.shape != (size,) or not np.isfinite(value).all():
        raise ValueError(f"需要 {size} 个有限分量")
    return value


class Dynamics:
    """Drive one set of visible organs from timestamped six-DoF samples, independent of rendering."""

    def __init__(self, world, organs, parts=()):
        self.params = p = Physics(**world.get("dynamics", {}))
        body, crop = world.get("body", {}), world.get("crop", {})
        self.radius = math.hypot(TIP[0] * body.get("rotor_radius_m", 0.14), TIP[2])
        h = body.get("hub_xy_m", 0.16)
        self.hubs = np.array([(x * h, y * h, HEIGHT_M) for x, y, _ in MOTORS])
        self._v_hover = math.sqrt(p.mass_kg * G / (8 * p.rho * math.pi * self.radius**2))
        self._world = np.float32([
            *p.ambient_m_s, self.radius, crop.get("aisle_width_m", 1.0) / 2, world.get("ground_z", 0),
            p.turbulence, float(int(crop.get("seed", 0)) % 65521), 1 / HZ,
            self._v_hover * 1.38, *DIRECTION,
        ])
        boxes = {b["id"]: b for b in world.get("boxes", [])}
        self._organs = _organs(organs, crop, p, world.get("layout"),
                               ((part, boxes[part.name]) for part in parts))
        starts = np.arange(0, len(organs), SPAN, dtype=int)
        self._blocks = np.zeros((len(starts), 4), "f4")
        if len(organs):
            _step()  # Probe optional dependency before allocating the renderer.
            self._blocks[:, 0] = np.minimum.reduceat(self._organs[:, 0], starts)
            self._blocks[:, 1] = np.maximum.reduceat(self._organs[:, 0], starts)
            self._blocks[:, 2] = bool(any(p.ambient_m_s) or p.fan_m_s)
        self._state = np.zeros((len(organs), 14), "f4")
        self._history = np.zeros((WAKE, 22), "f4")
        self.reset()

    @property
    def displacement(self):
        return self._state[:, :3]

    @property
    def wind(self):
        return self._state[:, 6:9]

    @property
    def force(self):
        return self._state[:, 9:12]

    @property
    def twist(self):
        return self._state[:, 12]

    @property
    def thrust(self):
        """Current per-disk thrust estimate in newtons."""
        p = self.params
        return p.thrust_scale * p.mass_kg * G / 4 * (self.rpm / p.hover_rpm) ** 2

    def pack(self, pixels, ids, peak, *, sparse=False):
        """Write dense RGBA or packed index + RGBA into reusable, aligned storage."""
        n = len(self._state)
        if (pixels.ndim != 2 or pixels.shape[0] < n or pixels.shape[1] != (5 if sparse else 4)
                or not pixels.flags.writeable
                or ids.shape != (n,) or peak.shape != (1,) or not peak.flags.writeable):
            raise ValueError("植株输出缓冲区尺寸不符")
        if not sparse:
            pixels.fill(0)
        if not n:
            peak.fill(0)
            return 0
        return _pack()(n, self._state, self._blocks, SPAN, pixels, ids, peak, sparse)

    def reset(self):
        """Discard history at a recording boundary. To seek within a segment, restore then replay."""
        self._state.fill(0)
        self._history.fill(0)
        self._blocks[:, 3] = 0
        self.t, self._epoch, self._tick = None, 0.0, 0
        self.phase = np.zeros(4)
        self.rpm = np.zeros(4)
        self.source = "missing"
        self._target = np.zeros(4)
        self._pose = np.zeros(6)

    def checkpoint(self):
        """Snapshot the delay line and only those organs still carrying energy."""
        active = np.flatnonzero(self._state.any(axis=1))
        return (
            self.t, self._epoch, self._tick, self.source, self.phase.copy(), self.rpm.copy(),
            self._target.copy(), self._pose.copy(), self._history.copy(), active, self._state[active],
        )

    def restore(self, snapshot):
        """Restore a checkpoint from this same world and rig."""
        self.t, self._epoch, self._tick, self.source, phase, rpm, target, pose, history, active, state = snapshot
        self.phase, self.rpm = phase.copy(), rpm.copy()
        self._target, self._pose = target.copy(), pose.copy()
        self._history[:] = history
        self._state.fill(0)
        self._state[active] = state
        self._blocks[:, 3] = 0
        self._blocks[active // SPAN, 3] = 1

    def _speed(self, z, rpm, outputs, armed):
        """Prefer measured rpm. Map PWM through the SITL thrust curve at reference voltage."""
        if rpm is not None:
            speeds = _input(rpm, 4)
            if np.any(speeds < 0):
                raise ValueError("转速为非负 RPM，旋向由桨位指定")
            return speeds.copy(), "rpm"
        if outputs is not None:
            pwm = _input(outputs, 4)
            # SIM_Frame.h/SIM_Motor.cpp spin range 0.15–0.95, exponent 0.65.
            u = np.clip((pwm - 1150) / 800, 0, 1)
            thrust = (0.35 * u + 0.65 * u * u) / 0.39
            idle = 900 * np.clip((pwm - 1000) / 150, 0, 1)
            target = np.sqrt(self.params.hover_rpm**2 * thrust + idle**2 * np.maximum(0, 1 - thrust))
            return target, "pwm"
        airborne = z > self._world[5] + 0.20
        if armed is None and not airborne:
            return np.zeros(4), "missing"
        target = self.params.hover_rpm if airborne else 900
        return np.full(4, target if armed is None or armed else 0), "estimate"

    def _physics(self, pose, velocity, rpm):
        """Store each rotor origin and axis in world space, then integrate the plants once."""
        rotation, center = camera_transform(pose, IDENTITY)
        head = self._tick % WAKE
        sample = self._history[head]
        sample[:3] = -rotation[:, 2]
        sample[3:6] = velocity
        rotors = sample[6:].reshape(4, 4)
        rotors[:, :3] = self.hubs @ rotation.T + center
        rotors[:, 3] = rpm * (self._v_hover * math.sqrt(self.params.thrust_scale) / self.params.hover_rpm)
        if self._tick:
            _step()(len(self._state), self._organs, self._state, self._world, self._history,
                    WAKE, head, self._tick / HZ, self._blocks, SPAN)

    def advance(self, t, pose, rpm=None, outputs=None, armed=None):
        """Interpolate each source segment, never advancing on a paused timestamp.
        Direct rpm is linearly interpolated. Estimated targets pass through an exact
        first-order response. Motor phase uses the corresponding analytic integral.
        """
        t = float(t)
        if not math.isfinite(t):
            raise ValueError("动力学时间须为有限秒数")
        if t == self.t:
            return self
        pose = _input(pose, 6)
        target, source = self._speed(pose[2], rpm, outputs, armed)
        if self.t is not None and (t < self.t or t - self.t > self.params.reset_gap_s):
            self.reset()
        if self.t is None:
            self._epoch = t
            self.rpm = target.copy()
            if len(self._state):
                self._physics(pose, 0.0, self.rpm)
        else:
            dt = t - self.t
            tau = self.params.motor_tau_s if source != "rpm" else 0
            slope = (target - self._target) / dt

            def speed_at(elapsed):
                if not tau:
                    return self.rpm + (target - self.rpm) * (elapsed / dt)
                decay = -math.expm1(-elapsed / tau)
                return self.rpm + slope * elapsed + (self._target - self.rpm - slope * tau) * decay

            if len(self._state):
                tick = math.floor((t - self._epoch) * HZ + 1e-8)
                delta = pose - self._pose
                delta[3:] = wrap(delta[3:])
                while self._tick < tick:
                    self._tick += 1
                    elapsed = self._tick / HZ - (self.t - self._epoch)
                    self._physics(self._pose + delta * (elapsed / dt), delta[:3] / dt, speed_at(elapsed))
            final = speed_at(dt) if tau else target.copy()
            first = self._target if tau else self.rpm
            integral = 0.5 * (first + target) * dt - tau * (final - self.rpm)
            # Integrate an unpowered exponential to its analytic 0.001 rpm
            # crossing, independent of which input sample observes it.
            if tau:
                stopped = (target == 0) & (self._target == 0) & (final < 0.001)
                integral[stopped] = tau * np.maximum(0, self.rpm[stopped] - 0.001)
                final[stopped] = 0.0
            self.phase = np.fmod(self.phase + DIRECTION * (math.tau / 60) * integral, math.tau)
            self.rpm = np.maximum(0, final)
        self.t, self.source = t, source
        self._target, self._pose = target, pose.copy()
        return self


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, action="store_true", help="构建独立的 CPU 植株求解器")
    parser.parse_args()
    build()
