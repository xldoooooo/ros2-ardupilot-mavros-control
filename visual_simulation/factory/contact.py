"""Independent flexible geometry checks in ENU metres, never an algorithm input.

The scanner uses moving section envelopes. Narrow probes intersect the corresponding
GLB triangles. Body distance keeps separate rigid, berry and soft-foliage estimates.
"""

import numpy as np

from ..coordinates import mount_transform
from ..geometry import boxes_at
from ..scanner import _signed, first_hits
from .propeller import guard_rails


def collision_boxes(world):
    """Include the actual brackets and boards on both sides of a new aisle."""
    from .rig import brackets

    boxes = world["boxes"]
    if not world.get("layout"):
        return boxes
    plates = [{"id": f"plate-{t['id']}", "kind": "target", "center": t["center"], "size": t["size"]}
              for t in world.get("targets", [])]
    mounts = [{"id": f"bracket-{i}", "kind": "bracket", "center": center, "size": size}
              for i, (center, size) in enumerate(brackets(world))]
    return [*boxes, *plates, *mounts]


def swept_clearance(scene, rows):
    """Keep the original five-sphere verdict and add two independent layout checks."""
    from ..scanner import clearance

    world = scene["world"]
    boxes = collision_boxes(world)
    result = clearance(rows, boxes, world.get("body"))
    if result and world.get("layout"):
        from .envelopes import full_travel_boxes, vehicle_sweep

        expanded = full_travel_boxes(world, boxes)
        canopy = [box for box in expanded if box["kind"] == "foliage"]
        result["plant_travel"] = clearance(rows, canopy, world["body"])
        result["airframe_04"] = vehicle_sweep(rows, world, expanded)
    return result


def _intersection(origin, direction, xyz, faces):
    """Two-sided Möller–Trumbore. Keep the nearest positive hit only."""
    a, b, c = xyz[faces].transpose(1, 0, 2)
    e, f = b - a, c - a
    h = np.cross(direction, f)
    det = np.einsum("ij,ij->i", e, h)
    inv = np.divide(1, det, out=np.zeros_like(det), where=abs(det) > 1e-12)
    s = origin - a
    u = inv * np.einsum("ij,ij->i", s, h)
    q = np.cross(s, e)
    v = inv * np.einsum("ij,j->i", q, direction)
    t = inv * np.einsum("ij,ij->i", f, q)
    valid = (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)
    return float(t[valid].min(initial=np.inf))


class Survey:
    """Use the identical vertex binding for narrow-phase contacts and single-ray audits."""

    def __init__(self, world, rig):
        self.world, self.rig = world, rig
        self.parts = {part.name: part for part in rig.parts if part.count}
        self.objects = collision_boxes(world)
        self.fixed = [b for b in self.objects if b["kind"] != "foliage"]
        self.edge = world["crop"]["aisle_width_m"] / 2
        self.racks = {r["id"]: r for r in world.get("layout", {}).get("racks", [])}
        self.fruit = np.array([o[0] == "fruit" for o in rig.organs])

    def boxes(self, t, data):
        """Update only moving patches. Retain the scanner's existing coarse per-bay resolution."""
        dynamic = np.any(data != 0, axis=1)
        result = []
        for box in boxes_at(self.objects, t):
            part = self.parts.get(box["id"])
            if part and dynamic[part.begin : part.begin + part.count].any():
                vertices, _ = self.rig.deformed(part, data)
                lo, hi = vertices.min(axis=0), vertices.max(axis=0)
                box = dict(box, center=(hi + lo) * 0.5, size=hi - lo)
            result.append(box)
        return result

    def ray(self, origin, direction, data):
        """Fully triangulated factory probe, excluding independent target artwork."""
        best = (np.inf, None)
        for part in self.rig.parts:
            vertices, _ = self.rig.meshes[part.mesh]
            # Include the motion margin before selecting patches to triangulate.
            lo, hi = vertices[:, :3].min(axis=0), vertices[:, :3].max(axis=0)
            box = {"center": part.center + (lo + hi) * 0.5, "size": hi - lo + (0.28 if part.count else 0)}
            if not np.isfinite(first_hits(origin, direction[None], [box])[0]):
                continue
            xyz, indices = self.rig.deformed(part, data)
            depth = _intersection(origin, direction, xyz, indices)
            if depth < best[0]:
                best = depth, part.name
        return {"distance_m": best[0] if best[1] else None, "part": best[1]}

    def clearance(self, pose, data, t=0.0):
        """Closest per-organ AABB against five spheres and four rotated rail envelopes."""
        bounds = {"soft": [], "fruit": [], "rigid": []}
        overhang = -np.inf
        for box in boxes_at(self.objects, t):
            part = self.parts.get(box["id"])
            if not part:
                bounds["rigid"].append((box["center"], np.array(box["size"]) * 0.5))
                continue
            xyz, _ = self.rig.deformed(part, data)
            if self.racks:
                rack = self.racks[box["rack_id"]]
                depth = box["normal_y"] * (xyz[:, 1] - rack["y"]) - rack["depth_m"] / 2
                overhang = max(overhang, depth.max())
            else:
                overhang = max(overhang, self.edge - np.min(np.abs(xyz[:, 1])))
            vertices, _ = self.rig.meshes[part.mesh]
            group = vertices[:, 8].astype(int)
            lo = np.full((part.count, 3), np.inf)
            hi = -lo
            np.minimum.at(lo, group, xyz)
            np.maximum.at(hi, group, xyz)
            for i, (mid, half) in enumerate(zip((lo + hi) * 0.5, (hi - lo) * 0.5)):
                bounds["fruit" if self.fruit[part.begin + i] else "soft"].append((mid, half))
        body = self.world["body"]
        rotation, center = mount_transform(pose, np.eye(4))
        h = body["hub_xy_m"]
        hubs = [[h * i, h * j, 0.0] for i in (-1, 1) for j in (-1, 1)]
        result = {"intrusion_m": float(overhang)}
        for kind, boxes in bounds.items():
            if not boxes:
                result[kind + "_m"] = None
                continue
            points, sizes = np.array(boxes).transpose(1, 0, 2)
            distance = _signed(center - points, sizes) - body["body_radius_m"]
            for axis in hubs:
                sep = _signed(center + rotation @ axis - points, sizes) - body["rotor_radius_m"]
                distance = np.minimum(distance, sep)
            for _, pos, size in guard_rails(body):
                half = np.abs(rotation) @ np.asarray(size) * 0.5
                sep = _signed(center + rotation @ pos - points, sizes + half)
                distance = np.minimum(distance, sep)
            result[kind + "_m"] = float(distance.min())
        return result
