"""Causal display of registered scan returns and native planner output."""

from bisect import bisect_right
from operator import itemgetter
from pathlib import Path

import numpy as np

from ..geometry import MAX_SCAN_GAP_NS

# Sample each cubic independently. Never connect separate planner segments.
SUBDIVISIONS = 24
PATH_AGE_S = 0.8  # Same validity window as the station's executable path preview.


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


def _points(root, row):
    path = (root / row["path"]).resolve()
    if not path.is_relative_to(root.resolve()) or path.suffix != ".npy":
        raise ValueError("点云或执行路径不属于本记录")
    data = np.load(path, allow_pickle=False)
    if data.dtype != np.dtype("<f4") or data.shape != (row["count"], 3) or not np.isfinite(data).all():
        raise ValueError(f"点云或执行路径格式或数量异常 {path.name}")
    return data


class PlanningReplay:
    """Retain only the most recent eligible samples. Never fill missing data."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.scan = self.plan = self.xyz = self.lines = None
        self.execution = self._path = self._root = None
        self.cylinder = self.anchor = None
        self.executed = False

    def _samples(self, root, geometry, scan, path):
        """An obstacle persists between changes. Returns and paths have shorter lifetimes."""
        self.cylinder = geometry.get("cylinder") if geometry else None
        self.anchor = geometry.get("anchor") if geometry else None
        if self._root != root:
            self._root = root
            self.scan = self._path = self.execution = self.xyz = self.plan = self.lines = None
        if not scan or not self.scan or (scan["path"], scan["count"]) != (self.scan["path"], self.scan["count"]):
            self.scan = self.xyz = None
        key = (path["path"], path["count"]) if path and path["count"] else None
        if self._path != key:
            self._path = self.execution = None
            self.execution = _points(root, path) if key else None
            self._path = key
        if self.executed:
            p = self.execution
            self.lines = np.stack([p[:-1], p[1:]], axis=1).reshape(-1, 3) if p is not None and len(p) > 1 else None
        if scan and self.xyz is None:
            self.xyz = _points(root, scan)
        self.scan = scan

    def live(self, root, scan, t, *, executing=False, cloud=True):
        """Load only current arrays from the isolated session's own recording."""
        self.plan = self.lines = None
        self.executed = True
        if not scan or not 0 <= t - scan["t"] <= MAX_SCAN_GAP_NS * 1e-9:
            self._samples(None, None, None, None)
            return
        path = scan.get("execution")
        if not executing or not path or not 0 <= t - path["t"] <= PATH_AGE_S:
            path = None
        self._samples(Path(root), scan, scan if cloud else None, path)

    def seek(self, record, t):
        if record is None or not (record.streams.get("plans") or record.streams.get("scans")):
            self.clear()
            return
        planner = record.manifest.get("planner", {})
        if (planner.get("frame"), planner.get("mode")) != ("map", "identity"):
            self.clear()
            raise ValueError("规划坐标缺少 map 到场景的恒等变换")
        # The demo follows execution. Research runs keep their original candidate curves.
        world = record.manifest["scene"].get("world", {})
        if self.executed and not world.get("cylinder_demo"):
            self.clear()
        self.executed = bool(world.get("cylinder_demo"))
        geometry = record.at("scans", t, max_age=None)
        mount = world.get("lidar")
        scan = record.at("scans", t, max_age=1.5 / mount["hz"]) if mount else None
        if self.executed:
            self.plan = self.lines = None
            status = record.at("status", t, max_age=PATH_AGE_S)
            path = record.at("executed_paths", t, max_age=PATH_AGE_S)
            if not status or status.get("avoidance_state") != 2:
                path = None
            self._samples(record.path, geometry, scan, path)
            return
        self._samples(record.path, geometry, scan, None)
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
