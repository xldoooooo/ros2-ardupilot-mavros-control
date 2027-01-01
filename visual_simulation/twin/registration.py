"""Display-only ENU registration. All positions are FCU-centred and in metres.
No scale, reflection, flight client or change to the recorded samples.
"""

import math
from dataclasses import dataclass
from uuid import uuid4

# v1 fixes gravity, metres, right-handed axes and a single yaw about +Z.
VERSION = 1
MAX_ANCHORS = 64  # Fits the same bounded local UI channel as a complete state.
COORDINATE_LIMIT_M = 1e6  # Same local ENU range as the manual editor.


@dataclass(frozen=True)
class Alignment:
    """Rotate task vectors into scene ENU by yaw (rad), then translate points only."""

    xyz: tuple[float, float, float]
    yaw: float

    def vector(self, v):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]

    def point(self, p):
        return [a + b for a, b in zip(self.vector(p), self.xyz, strict=True)]

    def pose(self, pose):
        return [*self.point(pose), *pose[3:5], math.remainder(pose[5] + self.yaw, math.tau)]


def _xyz(p):
    if not isinstance(p, (tuple, list)) or len(p) != 3 or any(
            type(x) not in (int, float) or not abs(x) <= COORDINATE_LIMIT_M for x in p):
        raise ValueError("需要三个有限的本地坐标，单位米，绝对值不超过 10⁶")
    return tuple(p)


def _centre(points):
    return tuple(math.fsum(col) / len(points) for col in zip(*points, strict=True))


def _fit(before, after, yaw=None):
    """Fit corresponding horizontal baselines. Estimate height separately."""
    a, b = _centre(before), _centre(after)
    if yaw is None:
        xx = xy = yx = yy = left = right = 0.
        for p, q in zip(before, after, strict=True):
            u, v, x, y = p[0] - a[0], p[1] - a[1], q[0] - b[0], q[1] - b[1]
            xx += u * x
            xy += u * y
            yx += v * x
            yy += v * y
            left += u * u + v * v
            right += x * x + y * y
        # Floating-point degeneracy, not a field accuracy threshold. A straight
        # baseline is sufficient when the two frames already agree on gravity.
        norm = math.sqrt(left * right)
        if not norm or math.hypot(xx + yy, xy - yx) <= 1e-12 * norm:
            raise ValueError("水平锚点重合或无法确定航向")
        # A baseline ratio beyond 10:1 is closer (in log space) to cm/m than
        # to a rigid fit. Do not infer the unit or silently rescale the input.
        if max(left, right) > 100 * min(left, right):
            raise ValueError("水平基线相差超过十倍，请核对米、厘米、毫米和锚点编号")
        if xx * yy - xy * yx < -1e-12 * norm * norm:
            raise ValueError("对应关系含镜像，请核对坐标轴和锚点编号")
        yaw = math.atan2(xy - yx, xx + yy)
    rotated = Alignment((0., 0., 0.), yaw).vector(a)
    return Alignment(_xyz([x - y for x, y in zip(b, rotated, strict=True)]), yaw)


def solve(profile, binding):
    """Validate the selected identity and recompute the fit, including held-out checks."""
    if (not isinstance(profile, dict) or not binding or profile.get("version") != VERSION
            or profile.get("binding") != binding):
        raise ValueError("配准版本、场地、机型、装配或定位系与当前来源不符")
    method = profile.get("method")
    yaw = profile.get("yaw_deg")
    if method in ("manual", "anchor"):
        if type(yaw) not in (int, float) or not math.isfinite(yaw):
            raise ValueError("手动或单锚点需指定航向差，轴向已确认相同时填 0°")
        yaw = math.radians(math.remainder(yaw, 360.))
    if method == "manual":
        return Alignment(_xyz(profile.get("translation_m")), yaw), {"method": method}
    anchors = profile.get("anchors")
    if (method not in ("anchor", "tags") or not isinstance(anchors, list)
            or not 1 <= len(anchors) <= MAX_ANCHORS or (len(anchors) == 1) != (method == "anchor")):
        raise ValueError("单锚点需要 1 对，多点拟合需要 2 至 64 对")
    if any(not isinstance(a, dict) or type(a.get("id")) is not int for a in anchors):
        raise ValueError("锚点编号必须是整数")
    if len({a["id"] for a in anchors}) != len(anchors):
        raise ValueError("锚点编号重复")
    before = [_xyz(a.get("task_m")) for a in anchors]
    after = [_xyz(a.get("scene_m")) for a in anchors]
    alignment = _fit(before, after, yaw if method == "anchor" else None)
    errors = []
    for i, (p, q) in enumerate(zip(before, after, strict=True)):
        item = {"id": anchors[i]["id"], "error_m": math.dist(alignment.point(p), q)}
        if len(before) > 2:
            try:
                left_out = _fit(before[:i] + before[i+1:], after[:i] + after[i+1:])
                item["holdout_m"] = math.dist(left_out.point(p), q)
            except ValueError:
                item["holdout_m"] = None
        errors.append(item)
    quality = {"method": method, "residuals": errors}
    if method == "tags":
        for name, points in (("task", before), ("scene", after)):
            quality[name + "_baseline_m"] = max(math.dist(p[:2], q[:2]) for p in points for q in points)
        quality["rms_m"] = math.sqrt(math.fsum(item["error_m"] ** 2 for item in errors) / len(errors))
        quality["max_m"] = max(item["error_m"] for item in errors)
    return alignment, quality


class Registration:
    """A profile requires explicit selection in the current continuous localization segment."""

    def __init__(self, assets):
        self.assets = assets
        self.binding = {}
        self.epoch = self.revision = self.reason = ""
        self.active = None
        self.quality = {}

    def update(self, state, session, change, cut):
        frame = state.get("frame_id")
        model = self.assets
        binding = {}
        if (state["kind"] == "estimate" and state["pose"] and model.aircraft and not state.get("calibrating")
                and frame in ("odom", "fcu_local", "map") and (frame != "map" or state["map_id"])):
            binding = {"layout_hash": model.identity["layout_hash"], "aircraft_id": model.aircraft,
                       "rig_hash": model.rig.rig_hash, "frame_id": frame, "map_id": state["map_id"]}
            # A new local origin cannot reuse a translation from a previous flight.
            if frame != "map":
                binding["session_id"] = state.get("session_id", session)
                if state.get("origin_id"):
                    binding["origin_id"] = state["origin_id"]
        if self.binding != binding or (cut and binding):
            self.epoch = uuid4().hex if binding else ""
            self.binding = binding
            if self.active:
                self.reason = "配准失效 · 定位段、场地或来源变化，请重新核对"
                self.active, self.quality = None, {}
        if change and self.revision != change["revision"]:
            self.revision = change["revision"]
            self.active, self.quality, self.reason = None, {}, ""
            if change["profile"] is None:
                return
            if change["epoch"] != self.epoch or not binding:
                self.reason = "配准失效 · 定位段已变化"
                return
            try:
                self.active, self.quality = solve(change["profile"], binding)
            except (ValueError, TypeError, OverflowError) as exc:
                self.reason = f"配准未应用 · {exc}"

    def status(self):
        if self.active:
            method = self.quality["method"]
            fit = {"manual": "手动", "anchor": "锚点", "tags": "多点"}[method]
            if method == "tags":
                fit += f" RMS {self.quality['rms_m']:.3f} m"
            return f"{fit} · 未核验 · 相对展示"
        return "配准失效 · 相对展示" if self.reason else "未配准 · 相对展示"

    def metrics(self):
        values = {"binding": self.binding, "epoch": self.epoch, "reason": self.reason, "quality": self.quality,
                  "active": bool(self.active), "revision": self.revision}
        if self.binding:
            values["tags"] = self.assets.tags[:MAX_ANCHORS]
        if self.active:
            values.update(xyz=self.active.xyz, yaw_deg=math.degrees(self.active.yaw))
        return values

    def apply(self, data):
        """Only task-frame overlays move. Static template geometry remains in scene ENU."""
        if not self.active:
            return
        data["segment"] += "-" + self.revision
        if data["velocity"]:
            data["velocity"] = self.active.vector(data["velocity"])
        for layer in ("route", "trace", "reference", "path", "cloud", "tags", "obstacles"):
            if layer in data:
                data[layer] = [[*(round(x, 3) for x in self.active.point(p)), *p[3:]] for p in data[layer]]
