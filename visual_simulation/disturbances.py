"""One-shot sensor interruptions on the SITL source clock, independent of display rate."""

import math
from queue import SimpleQueue

# These affect sensor delivery or pixels only. No simulated controller responses.
ACTIONS = ("odin_freeze", "odin_outage", "camera_stop", "hide_tags")


def validate(plan):
    """Accept one unambiguous trigger per action. Waypoints are one-based."""
    if not isinstance(plan, list):
        raise TypeError("disturbances 必须是数组")
    for item in plan:
        if not isinstance(item, dict) or item.get("action") not in ACTIONS:
            raise ValueError(f"扰动类型须为 {ACTIONS}")
        trigger = item.keys() - {"action", "duration_s", "delay_s"}
        if len(trigger) != 1 or not trigger <= {"at_s", "waypoint", "event"}:
            raise ValueError("每项扰动须指定 at_s、waypoint、event 之一")
        if not 0 < item.get("duration_s", 0) < math.inf:
            raise ValueError("扰动时长必须为正有限值")
        if "at_s" in item and not 0 <= item["at_s"] < math.inf:
            raise ValueError("扰动源时刻无效")
        if "waypoint" in item and (type(item["waypoint"]) is not int or item["waypoint"] < 1):
            raise ValueError("扰动航点从 1 开始")
        if "delay_s" in item:
            delay = item["delay_s"]
            if "waypoint" not in item or type(delay) not in (int, float) or not 0 <= delay < math.inf:
                raise ValueError("delay_s 只适用于航点触发，须为非负有限值")
        if "event" in item and (not isinstance(item["event"], str) or not item["event"]):
            raise ValueError("扰动事件需为非空事件名")


class Schedule:
    """Apply triggers once, retaining source and arrival evidence even for overlapping outages."""

    def __init__(self, rec):
        self.rec = rec
        self.pending = list(rec.manifest["experiment"]["disturbances"])
        self.manual = SimpleQueue()
        self.until = {}
        self.frozen = None
        self.waypoint = None
        self.leg_start = None

    def inject(self, action, duration):
        item = {"action": action, "duration_s": duration, "at_s": 0}
        validate([item])
        self.manual.put(item)

    def tick(self, source, t, waypoint):
        """Consume operator inputs on the next source sample and persist their effective times."""
        # Offset injections from actual leg entry, independent of SITL startup and takeoff time.
        if waypoint != self.waypoint:
            self.waypoint, self.leg_start = waypoint, source
        while not self.manual.empty():
            item = self.manual.get_nowait()
            item["at_s"] = source
            self.pending.append(item)
            self.rec.event("manual_injection", item["action"], t=t, replay=item)
        for action, end in list(self.until.items()):
            if source >= end:
                self.rec.event("disturbance_end", action, t=t, source_s=source)
                del self.until[action]
        for item in self.pending[:]:
            if (
                "at_s" in item
                and source < item["at_s"]
                or "waypoint" in item
                and (waypoint + 1 != item["waypoint"] or source < self.leg_start + item.get("delay_s", 0))
                or "event" in item
                and item["event"] not in self.rec.stages
            ):
                continue
            action = item["action"]
            self.until[action] = max(source + item["duration_s"], self.until.get(action, 0))
            self.pending.remove(item)
            self.rec.event("disturbance", action, t=t, source_s=source, trigger=item)

    def odin(self, observed):
        if "odin_freeze" not in self.until:
            self.frozen = None
        if "odin_outage" in self.until or observed is None:
            return None
        if "odin_freeze" in self.until:
            if not self.frozen:
                self.frozen = observed[0]
            # Keep stamps current. Bias metadata for the moving solution is invalid here.
            return self.frozen, {"frozen": True}
        return observed
