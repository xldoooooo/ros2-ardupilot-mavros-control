"""自由飞行离线航线。分段、预览时间轴和草稿格式不依赖 Qt 或飞行命令。"""

from __future__ import annotations

import csv
import io
import math
from bisect import bisect_right
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

from free_flight import Trajectory, plan

from .config import MAX_WAYPOINT_COUNT
from .waypoint_io import Waypoint, load_route_file, normalize_waypoint

# 偶数等分保证采到相位中点的加速度极值。
_PHASE_SAMPLES = 24


@dataclass(frozen=True)
class Mark:
    point: Waypoint
    stop: bool = True


@dataclass(frozen=True)
class Options:
    """预览默认值，速度与加减速度限制均为三维模长。"""

    speed: float = 0.7
    acceleration: float = 0.35
    deceleration: float = 0.4
    radius: float = 0.5
    hold: float = 0.3


@dataclass(frozen=True)
class Interval:
    begin: float
    first: int
    last: int
    path: Trajectory


@dataclass(frozen=True)
class Frame:
    pose: tuple[float, float, float, float]
    speed: float
    acceleration: float
    target: int
    holding: bool


class Preview:
    """仅按经停点拆分，首点即预览起点。悬停期间保持上一段末态。"""

    def __init__(self, marks: tuple[Mark, ...], options: Options, *, time_scale: float = 1.0):
        if not 2 <= len(marks) <= MAX_WAYPOINT_COUNT:
            raise ValueError(f"请输入 2 至 {MAX_WAYPOINT_COUNT} 个点")
        if not marks[0].stop or not marks[-1].stop:
            raise ValueError("首末点必须经停")
        if not math.isfinite(options.hold) or options.hold < 0:
            raise ValueError("经停时间必须是非负数")
        self.marks = marks
        self.time_scale = time_scale
        self.intervals: list[Interval] = []
        self.times = [0.0]
        self.radii = [0.0]
        self.duration = 0.0
        first = 0
        for i, mark in enumerate(marks[1:], 1):
            if math.dist(mark.point[:3], marks[i - 1].point[:3]) < 1e-10:
                raise ValueError(f"点 {i} 和 {i + 1} 的位置重合，请合并或移动其中一点")
            if not mark.stop:
                continue
            path = plan(
                [p.point[:3] for p in marks[first : i + 1]],
                options.speed,
                options.acceleration,
                options.deceleration,
                options.radius,
            )
            if time_scale != 1.0:
                path = path.stretched(time_scale)
            self.intervals.append(Interval(self.duration, first, i, path))
            self.times.extend(self.duration + t for t in path.times[1:])
            self.radii.extend(path.radii[1:])
            self.duration += path.duration
            if i < len(marks) - 1:
                self.duration += options.hold
            first = i

        # 每个多项式独立采样，覆盖边界、峰值和短弯，开销与点数而非飞行时长成正比。
        self.samples = []
        for section in self.intervals:
            for a, b in pairwise(section.path.breaks):
                for j in range(_PHASE_SAMPLES):
                    t = a + (b - a) * j / _PHASE_SAMPLES
                    state = section.path.sample(t)
                    self.samples.append(
                        (
                            section.begin + t,
                            tuple(state.position),
                            math.hypot(*state.velocity),
                            math.hypot(*state.acceleration),
                        )
                    )
            self.samples.append(
                (section.begin + section.path.duration, marks[section.last].point[:3], 0.0, 0.0)
            )
        self.length = sum(math.dist(a[1], b[1]) for a, b in pairwise(self.samples))
        self.peak_speed = max(s[2] for s in self.samples)
        self.peak_acceleration = max(s[3] for s in self.samples)

    def sample(self, time: float) -> Frame:
        """按真实分段时间采样，图标航向只做最短角插值，不参与平移规划。"""
        t = min(max(0.0, time), self.duration)
        section = self.intervals[bisect_right(self.intervals, t, key=lambda s: s.begin) - 1]
        elapsed = t - section.begin
        state = section.path.sample(elapsed)
        target = min(bisect_right(self.times, t), section.last)
        start = max(section.begin, self.times[target - 1])
        fraction = min(1.0, (t - start) / (self.times[target] - start))
        yaw = self.marks[target - 1].point.yaw
        yaw += math.remainder(self.marks[target].point.yaw - yaw, math.tau) * fraction
        return Frame(
            (*state.position, math.remainder(yaw, math.tau)),
            math.hypot(*state.velocity),
            math.hypot(*state.acceleration),
            target,
            t >= self.times[section.last] and t < self.duration,
        )


def copy_route(points) -> tuple[Mark, ...]:
    """普通航线只复制坐标，历史航点默认全部经停，不带入任何业务行为。"""
    return tuple(Mark(Waypoint(*p[:4])) for p in points)


# 独立表头防止离线草稿被执行入口误读为普通航线，航向沿用度数。
_HEADER = ("x", "y", "z", "yaw", "stop")


def draft_bytes(marks: tuple[Mark, ...]) -> bytes:
    """只导出点位和到点方式，避免原航线业务字段进入自由飞行。"""
    text = io.StringIO()
    writer = csv.writer(text)
    writer.writerow(_HEADER)
    for m in marks:
        writer.writerow((*m.point[:3], math.degrees(m.point.yaw), int(m.stop)))
    return text.getvalue().encode("utf-8")


def load_draft(path: Path) -> tuple[Mark, ...]:
    """支持独立经过属性及原地面站 CSV。解析完再替换编辑内容。"""
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.reader(file, strict=True)
        if tuple(next(reader, ())) != _HEADER:
            return copy_route(load_route_file(path).waypoints)
        marks = []
        for i, row in enumerate(reader, 2):
            if not row:
                continue
            if len(row) != 5 or row[4] not in ("0", "1"):
                raise ValueError(f"第 {i} 行需要四项坐标和 stop（0 经过，1 经停）")
            point = normalize_waypoint((*row[:3], math.radians(float(row[3]))))
            marks.append(Mark(point, row[4] == "1"))
            if len(marks) > MAX_WAYPOINT_COUNT:
                raise ValueError("航点数量超出上限")
    if len(marks) < 2 or not marks[0].stop or not marks[-1].stop:
        raise ValueError("草稿至少需要两个点，首末点必须经停")
    return tuple(marks)
