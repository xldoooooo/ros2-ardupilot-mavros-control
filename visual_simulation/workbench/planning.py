"""Causal display of registered scan returns and native planner output."""

from bisect import bisect_right
from operator import itemgetter

import numpy as np

# Sample each cubic independently. Never connect separate planner segments.
SUBDIVISIONS = 24


def plan_lines(segments):
    """Return start/end pairs in the planner's ENU axes, using each segment's own clock."""
    lines = []
    for segment in segments:
        xyz = np.asarray([segment[k] for k in ("x", "y", "z")], dtype=float)
        duration = segment["duration"]
        if xyz.shape != (3, 4) or not np.isfinite(xyz).all() or not np.isfinite(duration) or duration <= 0:
            raise ValueError("规划多项式或时长无效")
        time = np.linspace(0., duration, SUBDIVISIONS + 1)
        points = np.polynomial.polynomial.polyval(time, xyz.T).T
        lines.append(np.stack([points[:-1], points[1:]], axis=1))
    return np.concatenate(lines).reshape(-1, 3) if lines else None


def _cloud(record, row):
    path = (record.path / row["path"]).resolve()
    if not path.is_relative_to(record.path.resolve()) or path.suffix != ".npy":
        raise ValueError("点云路径不属于本记录")
    data = np.load(path, allow_pickle=False)
    if data.dtype != np.dtype("<f4") or data.shape != (row["count"], 3) or not np.isfinite(data).all():
        raise ValueError(f"点云格式或数量异常 {path.name}")
    return data


class PlanningReplay:
    """Retain only the most recent eligible samples. Never fill missing data."""

    def __init__(self):
        self.scan = self.plan = self.xyz = self.lines = None

    def seek(self, record, t):
        if record is None:
            self.scan = self.plan = self.xyz = self.lines = None
            return
        if not record.streams.get("plans") and not record.streams.get("scans"):
            self.scan = self.plan = self.xyz = self.lines = None
            return
        planner = record.manifest.get("planner", {})
        if (planner.get("frame"), planner.get("mode")) != ("map", "identity"):
            self.scan = self.plan = self.xyz = self.lines = None
            raise ValueError("规划坐标缺少 map 到场景的恒等变换")
        plans = record.streams.get("plans", ())
        index = bisect_right(plans, t, key=itemgetter("t")) - 1
        # Mode 0 is a periodic status heartbeat, not a trajectory replacement.
        while index >= 0 and plans[index]["mode"] == 0:
            index -= 1
        plan = plans[index] if index >= 0 else None
        if plan and (not plan.get("ready") or t >= plan["t"] + sum(s["duration"] for s in plan["segments"])):
            plan = None
        if self.plan is not plan:
            self.plan, self.lines = plan, None
            if plan:
                self.lines = plan_lines(plan["segments"])

        mount = record.manifest["scene"].get("world", {}).get("lidar")
        scan = record.at("scans", t, max_age=1.5 / mount["hz"]) if mount else None
        if self.scan is not scan:
            self.scan, self.xyz = scan, None
            if scan:
                self.xyz = _cloud(record, scan)
