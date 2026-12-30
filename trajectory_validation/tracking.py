"""L2 离线闭环。按控制周期采样解析参考，用同一时刻的参考和预测计算误差。"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .profile import require_values

# 限制桌面端一次预测的内存，超出时保留规划和 L1。
_MAX_TICKS = 500_000
# 终点额外观察时间用于判断停稳及统计到点后峰值，不计入航程和误差曲线。
_FINAL_SECONDS = 3.0


@dataclass(frozen=True)
class PointResult:
    error: float
    distance: float
    speed: float
    settled: float | None


@dataclass(frozen=True)
class Prediction:
    times: np.ndarray
    reference: np.ndarray
    positions: np.ndarray
    errors: np.ndarray
    points: tuple[PointResult, ...]
    peak_index: int
    rms: float
    cross_track: float
    vertical: float
    tilt: float
    angular_rate: float
    throttle: tuple[float, float]
    limited_ticks: int
    delay_ms: float
    terminal_peak: float

    @property
    def peak(self):
        return self.errors[self.peak_index]

    @property
    def peak_time(self):
        return self.times[self.peak_index]

    def position(self, t):
        return _interpolate(self.times, self.positions, t)

    def display_indices(self):
        """绘制时抽稀，保留每个时间桶的最大误差以及首末样本。"""
        width = math.ceil(len(self.times) / 3000)
        if width == 1:
            return np.arange(len(self.times))
        blocks = len(self.times) // width
        rows = self.errors[: blocks * width].reshape(blocks, width)
        return np.unique(
            np.r_[0, np.arange(blocks) * width + rows.argmax(axis=1), self.peak_index, len(self.times) - 1]
        )


def _interpolate(times, values, t):
    right = min(max(1, times.searchsorted(t)), len(times) - 1)
    left = right - 1
    return values[left] + (values[right] - values[left]) * ((t - times[left]) / (times[right] - times[left]))


def _reference(preview, times):
    """分段批量求值。等待期间钳在段尾，下一段从等待结束后开始。"""
    reference = np.empty((len(times), 10))
    edges = [times.searchsorted(s.begin) for s in preview.intervals] + [len(times)]
    for s, left, right in zip(preview.intervals, edges, edges[1:]):
        ticks = times[left:right]
        reference[left:right, :9] = s.path.sample_many(ticks - s.begin)
        knots = [s.begin, *preview.times[s.first + 1 : s.last + 1]]
        angles = [m.point.yaw for m in preview.marks[s.first : s.last + 1]]
        reference[left:right, 9] = np.interp(ticks, knots, np.unwrap(angles))
    return reference


def _settle_time(times, states, start, end, target, profile):
    """在可用等待窗口内连续满足距离和速度判据。插入精确边界，避免丢掉不足一拍的时间。"""
    hold = profile["waypoint_hold_seconds"]
    if end - start + 1e-9 < hold:
        return None
    inner = slice(times.searchsorted(start, side="right"), times.searchsorted(end))
    t = np.r_[start, times[inner], end]
    samples = np.vstack((_interpolate(times, states, start), states[inner], _interpolate(times, states, end)))
    valid = (np.linalg.norm(samples[:, :3] - target, axis=1) <= profile["waypoint_tolerance"]) & (
        np.linalg.norm(samples[:, 3:6], axis=1) <= profile["waypoint_arrival_speed_tolerance"]
    )
    since = None
    for tick, ok in zip(t, valid):
        if not ok:
            since = None
            continue
        if since is None:
            since = tick
        if tick - since + 1e-9 >= hold:
            return tick - start
    return None


def _points(preview, profile, times, states):
    ends = {s.first: s.begin for s in preview.intervals}
    ends[len(preview.marks) - 1] = times[-1]
    for i, (mark, t) in enumerate(zip(preview.marks, preview.times)):
        state = _interpolate(times, states, t)
        settled = None
        if i and mark.stop:
            settled = _settle_time(times, states, t, ends[i], mark.point[:3], profile)
        yield PointResult(
            math.dist(state[:3], preview.sample(t).pose[:3]),
            math.dist(state[:3], mark.point[:3]),
            math.hypot(*state[3:6]),
            settled,
        )


def predict(preview, profile: dict, delay_ms: float = 60.0, disturbance: bool = True) -> Prediction:
    """使用轨迹增益、加速度前馈和直线模式输出限幅。延迟取最接近的整拍。"""
    from ._tracking import replay

    require_values(
        profile,
        (
            "control_frequency",
            "max_disturbance",
            "trajectory_wn_xy",
            "trajectory_wn_z",
            "trajectory_zeta_xy",
            "trajectory_zeta_z",
            "waypoint_tolerance",
            "waypoint_arrival_speed_tolerance",
        ),
        ("max_jerk_xy", "max_jerk_z", "trajectory_dob_L_xy", "trajectory_dob_L_z", "waypoint_hold_seconds"),
    )
    hz = profile["control_frequency"]
    # 控制器内部把 dt 限在 1 至 50 ms，积分与控制时钟必须一致。
    if not 20 <= hz <= 1000:
        raise ValueError("控制周期超出 PD+DOB 的 1–50 ms 范围")
    modes = profile.get("jerk_limit_modes")
    if not isinstance(modes, dict) or not isinstance(modes.get("straight"), bool):
        raise TypeError("缺少有效的直线模式输出 Jerk 开关")
    count = math.ceil((preview.duration + max(_FINAL_SECONDS, profile["waypoint_hold_seconds"])) * hz) + 1
    if count > _MAX_TICKS:
        raise ValueError(f"预测超过 {_MAX_TICKS:,} 拍，请缩短航线。仍可查看规划和 L1。")
    if not 0 <= delay_ms <= 1000:
        raise ValueError("额外延迟应为 0 至 1000 ms")
    ticks = round(delay_ms * hz / 1000)
    times = np.arange(count) / hz
    reference = _reference(preview, times)
    states = replay(reference, profile, ticks, disturbance, modes["straight"])
    points = tuple(_points(preview, profile, times, states))

    # 取轨迹内所有完整控制拍和精确终点。最后一小段按两拍之间的位置插值。
    end = times.searchsorted(preview.duration)
    positions = np.vstack((states[:end, :3], _interpolate(times, states[:, :3], preview.duration)))
    times = np.r_[times[:end], preview.duration]
    planned = reference[: end + 1, :3].copy()
    delta = positions - planned
    terminal_peak = np.linalg.norm(states[end:, :3] - planned[-1], axis=1).max()
    errors = np.linalg.norm(delta, axis=1)
    vx, vy = reference[: end + 1, 3:5].T
    speed = np.hypot(vx, vy)
    cross = np.divide(
        abs(vx * delta[:, 1] - vy * delta[:, 0]), speed, where=speed > 1e-9, out=np.zeros_like(speed)
    )
    commands = states[:end, 6:]
    throttle = commands[:, 0]
    limited = (commands[:, 3] > 0) | (throttle >= 1.0) | (throttle <= 0.0)
    return Prediction(
        times,
        planned,
        positions,
        errors,
        points,
        int(errors.argmax()),
        math.sqrt(np.mean(errors**2)),
        float(cross.max()),
        float(abs(delta[:, 2]).max()),
        math.degrees(commands[:, 1].max()),
        math.degrees(commands[:, 2].max()),
        (throttle.min(), throttle.max()),
        int(limited.sum()),
        ticks * 1000 / hz,
        max(errors[-1], terminal_peak),
    )
