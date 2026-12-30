"""L1 解析检查。只读本机控制档案和轨迹速度多项式，不依赖界面、ROS 或跟踪模型。"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .profile import require_values


@dataclass(frozen=True)
class Peak:
    name: str
    unit: str
    value: float
    limit: float
    time: float
    scale: float

    @property
    def exceeded(self) -> bool:
        return self.value > self.limit * (1 + 1e-9)


@dataclass(frozen=True)
class Checks:
    peaks: tuple[Peak, ...]

    @property
    def violations(self):
        return tuple(p for p in self.peaks if p.exceeded)

    @property
    def scale(self):
        return max((p.scale for p in self.violations), default=1.0)


def _axis(v0, v1, dt):
    """返回速度、加速、制动、Jerk 的峰值和归一化时刻。速度矢量沿线段单调插值。"""
    start, end = math.hypot(*v0), math.hypot(*v1)
    delta = v1 - v0
    change = math.hypot(*delta)
    yield max(start, end), float(end > start)
    if not change:
        yield from [(0.0, 0.0)] * 3
        return
    # v·a 变号处分开加速和制动。三次 smoothstep 反解变号时刻。
    r = -float(v0 @ delta) / change**2
    split = 0.5 + math.sin(math.asin(max(-1.0, min(1.0, 2 * r - 1))) / 3)
    for u in (max(0.5, split), min(0.5, split)):
        yield 6 * u * (1 - u) * change / dt, u
    yield 6 * change / dt**2, 0.0


def check_limits(preview, profile: dict) -> Checks:
    """逐相位检查极值，计算保持几何不变的统一时间拉伸系数。"""
    peaks = {}

    def record(name, unit, value, limit, t, scale):
        # 不同方向的弯段中，最大倾角与所需最长时间未必出现在同一相位。
        if name in peaks:
            previous = peaks[name]
            scale = max(previous.scale, scale)
            if value <= previous.value:
                value, t = previous.value, previous.time
        peaks[name] = Peak(name, unit, value, limit, t, scale)

    g = profile["gravity"]
    ratio = profile["thrust_ratio"]
    hover = profile["hover_throttle"]
    tilt = profile["max_tilt_degrees"]
    tangent = math.tan(math.radians(tilt))
    axes = (("xy", "水平", slice(0, 2)), ("z", "垂直", slice(2, 3)))
    quantities = (
        ("velocity", "速度", "m/s", 1),
        ("acceleration", "加速度", "m/s²", 2),
        ("deceleration", "减速度", "m/s²", 2),
        ("jerk", "Jerk", "m/s³", 3),
    )
    require_values(
        profile,
        ["max_yaw_rate"] + [f"s_curve_max_{key}_{axis}" for axis, _, _ in axes for key, *_ in quantities],
    )
    for segment in preview.intervals:
        for start, dt, v0, v1 in segment.path.ramps:
            t = segment.begin + start
            for axis, label, part in axes:
                for (value, u), (key, title, unit, order) in zip(_axis(v0[part], v1[part], dt), quantities):
                    limit = profile[f"s_curve_max_{key}_{axis}"]
                    if order == 2:
                        limit = min(limit, profile[f"max_acceleration_{axis}"])
                    record(label + title, unit, value, limit, t + u * dt, (value / limit) ** (1 / order))

            # 加速度沿固定方向由零增至峰值再回零。总推力模长为凸函数，最大值在端点或中点。
            ax, ay, az = 1.5 * (v1 - v0) / dt
            xy = math.hypot(ax, ay)
            mid = t + dt / 2
            down = g - profile["min_total_acceleration_z"]
            record("向下加速度", "m/s²", max(0.0, -az), down, mid, math.sqrt(max(0.0, -az) / down))
            angle = math.degrees(math.atan2(xy, g + az))
            record("倾角", "°", angle, tilt, mid, math.sqrt(max(0.0, xy / tangent - az) / g))
            total = math.hypot(xy, g + az)
            thrust = hover + (1 - hover) * max(0.0, total / g - 1) / (ratio - 1)
            # 求 |g + a/s²| <= g * ratio 的正边界。
            margin = g * g * (ratio * ratio - 1)
            stretch2 = (g * az + math.sqrt((g * az) ** 2 + margin * (xy * xy + az * az))) / margin
            record(
                "需求油门", "%", thrust * 100, 100.0, mid if total > g else t, math.sqrt(max(0.0, stretch2))
            )
        begin = segment.begin
        for i in range(segment.first + 1, segment.last + 1):
            end = preview.times[i]
            yaw = preview.marks[i].point.yaw - preview.marks[i - 1].point.yaw
            rate = abs(math.remainder(yaw, math.tau)) / (end - begin)
            limit = profile["max_yaw_rate"]
            record("偏航角速度", "°/s", math.degrees(rate), math.degrees(limit), begin, rate / limit)
            begin = end
    return Checks(tuple(peaks.values()))
