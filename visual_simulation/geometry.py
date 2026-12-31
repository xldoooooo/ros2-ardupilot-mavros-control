"""Time-dependent obstacle geometry in recorder seconds and ENU metres."""

import math
import threading

# The old demonstration inserted the pole only after two seconds of steady airborne scans.
SETTLE_S = 2.0
MAX_SCAN_GAP_NS = 500_000_000  # Discontinuous input cannot demonstrate a steady hover.


def boxes_at(boxes, t):
    """Resolve each moving centre from its activation point, without mutating the scene."""
    result = []
    for box in boxes:
        start, end = box.get("active_s", (0, float("inf")))
        if "active_s" in box and not start <= t < end:
            continue
        if velocity := box.get("velocity_m_s"):
            center = [x + v * (t - start) for x, v in zip(box["center"], velocity, strict=True)]
            box = dict(box, center=center)
        result.append(box)
    return result


def room_bounds(config, anchor):
    """Place the interior faces at fixed ENU offsets from the first usable pose."""
    return tuple([p + d for p, d in zip(anchor, config[key], strict=True)] for key in ("lower", "upper"))


def room_walls(bounds):
    """Build the same six inward faces for first returns and swept contacts."""
    low, high = bounds
    span = [b - a for a, b in zip(low, high, strict=True)]
    middle = [(a + b) / 2 for a, b in zip(low, high, strict=True)]
    thickness = 0.02  # All thickness lies outside the surveyed room.
    for axis, name in enumerate("xyz"):
        for edge, sign in ((low, -1), (high, 1)):
            center, size = middle.copy(), span.copy()
            center[axis], size[axis] = edge[axis] + sign * thickness / 2, thickness
            yield {"id": f"room-{name}{sign:+}", "kind": "wall", "center": center, "size": size}


class CylinderDemo:
    """Serialize manual changes and automatic insertion at actual scan timestamps."""

    def __init__(self, config):
        self.config = config
        self.automatic = config["automatic"]
        self.anchor = self.bounds = self.cylinder = None
        self.revision = 0
        self._last = self._settled = self._pending = None
        self._lock = threading.Lock()

    def _pole(self, xy):
        low, high = self.bounds
        if xy is None:
            xy = [a + b for a, b in zip(self.anchor[:2], self.config["center_xy"], strict=True)]
        radius = self.config["radius_m"]
        if (not isinstance(xy, (list, tuple)) or len(xy) != 2
                or any(type(v) not in (int, float) or not low[i] + radius <= v <= high[i] - radius
                       for i, v in enumerate(xy))):
            raise ValueError("圆柱中心需要房间内的 ENU 米制 XY 坐标")
        return {"id": "cylinder", "kind": "cylinder", "shape": "cylinder",
                "center": [*xy, (low[2] + high[2]) / 2], "size": [2 * radius, 2 * radius, high[2] - low[2]]}

    def request(self, enabled, after_ns, center_xy=None):
        """Return the queued revision. Never apply it to an earlier, delayed observation."""
        with self._lock:
            if type(enabled) is not bool or (not enabled and center_xy is not None):
                raise ValueError("增删圆柱需要布尔开关，仅插入时可指定位置")
            if self.anchor is None or self._pending is not None:
                raise ValueError("请等待本轮扫描或上一次圆柱指令生效")
            self._pending = after_ns, self._pole(center_xy) if enabled else None
            return self.revision + 1

    def sample(self, stamp_ns, pose):
        """Advance exactly once per fresh scan. A manual setting overrides automatic insertion."""
        point = list(pose[:3])
        with self._lock:
            if self.anchor is None:
                self.anchor = point
                self.bounds = room_bounds(self.config, self.anchor)
            if self._pending is not None:
                if stamp_ns > self._pending[0]:
                    self.cylinder = self._pending[1]
                    self._pending = None
                    self.automatic = False
                    self.revision += 1
            elif self.automatic and self.cylinder is None:
                dt = stamp_ns - self._last[0] if self._last else 0
                settled = (0 < dt <= MAX_SCAN_GAP_NS and point[2] - self.anchor[2] > 0.2
                           and math.dist(point, self._last[1]) < 0.1 * dt * 1e-9)
                if not settled:
                    self._settled = None
                elif self._settled is None:
                    self._settled = stamp_ns
                elif stamp_ns - self._settled >= SETTLE_S * 1e9:
                    self.cylinder = self._pole(None)
                    self.revision += 1
            self._last = stamp_ns, point
            return {"anchor": self.anchor, "revision": self.revision,
                    "automatic": self.automatic, "cylinder": self.cylinder}


def recorded_room(config, scans):
    """Rebuild half-open contact intervals from applied revisions, never from requests."""
    if not scans:
        return []
    objects = list(room_walls(room_bounds(config, scans[0]["anchor"])))
    previous = active = None
    for row in scans:
        if row["revision"] == previous:
            continue
        previous = row["revision"]
        if active is not None:
            active["active_s"][1] = row["t"]
        active = row["cylinder"]
        if active is not None:
            active = dict(active, active_s=[row["t"], math.inf])
            objects.append(active)
    return objects
