"""Export static 04 landmarks for the UE/EGL fixed-pose image audit.

The Qt observer and native geometry supply independent planes. These are
calculated projections only. Image measurements live in ue.landmarks.
"""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
from PySide6.QtGui import QMatrix4x4, QVector3D, QVector4D
from PySide6.QtWidgets import QApplication

from .. import render3d
from ..camera_rig import CameraRig
from ..factory import checked_asset
from ..factory.rig import Rig
from ..ground import Ground, tag_extent
from ..inspection_plan import TRANSIT_Z, in_frame, pixels, plate_corners, pose
from ..layout import aisle_specs, layout_scene
from ..recording import sha256, write_json
from ..render3d import BASIS, CENTIMETRES, position
from ..scene import line_paths, tag_corners
from ..ue.export import _layers, _quad_mesh
from .map_view import MapView

_CORNERS = ("TL", "TR", "BR", "BL")  # Reading order from the printed side.
_MAP_SIZE = (1720, 645)  # Keep logical map pixels stable across desktop resolutions.
_ERRORS = ("qt_map_return_m", "qt_enu_error_m", "ue_enu_error_m",
           "qt_error_px", "ue_model_error_px", "qt_floor_plane_error_px")


def _source_hashes():
    root = Path(__file__).resolve().parents[1]
    native = root / "ue/StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private"
    files = [native / "FarmRig.cpp", native / "FarmOptics.cpp", root / "render3d.py",
             root / "workbench/World.qml", root / "ue/export.py", root / "inspection_plan.py",
             root / "workbench/map_view.py", Path(__file__).resolve()]
    return {path.relative_to(root.parent).as_posix(): sha256(path) for path in files}


def _enu(vector):
    return np.array([vector.x(), vector.y(), vector.z()]) @ BASIS / CENTIMETRES


def _point(plane, u, v):
    """Transform a point on a Quick 3D rectangle from local metres to ENU."""
    local = QVector3D(u * CENTIMETRES, v * CENTIMETRES, 0.)
    return _enu(plane["at"] + plane["rotation"].rotatedVector(local))


def _qt(camera, body_pose, mount, xyz):
    """Follow World.qml's aircraft → optic hierarchy and asymmetric clipping bounds."""
    width, height = camera["width"], camera["height"]
    optic = render3d.frustum(width, height, camera["K"], mount)
    world = QMatrix4x4()
    for node in (render3d.aircraft(body_pose), optic):
        world.translate(node["at"])
        world.rotate(node["rotation"])
    view, ok = world.inverted()
    if not ok:
        raise ValueError("Qt 相机变换不可逆")
    near, far = 2., 10000.  # Onboard FrustumCamera clip planes in centimetres.
    projection = QMatrix4x4()
    projection.frustum(*(optic[k] * near for k in ("left", "right", "bottom", "top")), near, far)
    result = []
    for point in xyz:
        clip = projection.map(view.map(QVector4D(position(point), 1.)))
        if clip.w() <= 0 or not -1 <= clip.z() / clip.w() <= 1:
            raise ValueError(f"Qt 相机裁剪范围外的点 {point}")
        result.append([(clip.x() / clip.w() + 1) * width / 2 - .5,
                       (1 - clip.y() / clip.w()) * height / 2 - .5])
    return np.array(result)


def _ue_model(camera, transform, xyz):
    """Model FarmRig.cpp OpticalPose and FarmOptics.cpp's custom projection."""
    if np.any(camera["D"]):
        raise ValueError("04 固定姿态核验需要无畸变网格")
    mirror = np.array([1., -1., 1.])  # Unreal is left-handed, in centimetres.
    origin = transform[:3, 3] * mirror * 100
    forward = transform[:3, 2] * mirror
    up = -transform[:3, 1] * mirror
    right = np.cross(up, forward)
    view = (xyz * mirror * 100 - origin) @ np.stack([right, up, forward]).T
    if np.any(view[:, 2] <= 0):
        raise ValueError("UE 参考点位于相机后方")
    k = camera["K"]
    w, h = camera["width"], camera["height"]
    projection = np.array([[2*k[0][0]/w, 0., 0., 0.], [0., 2*k[1][1]/h, 0., 0.],
                           [2*(k[0][2]+.5)/w-1, 1-2*(k[1][2]+.5)/h, 0., 1.], [0., 0., 1., 0.]])
    clip = np.column_stack([view, np.ones(len(view))]) @ projection
    ndc = clip[:, :2] / clip[:, 3:4]
    return (ndc * [1, -1] + 1) * [w/2, h/2] - .5


class _Audit:
    """Pair physical landmarks, observer geometry and exported meshes by object and pose."""

    def __init__(self, widget):
        self.widget = widget
        self.rig = CameraRig("04")
        self.cameras = self.rig.cameras
        self.groups = []
        self.rows = []

    def add(self, kind, ident, aisle, labels, camera_id, body_pose, truth, qt_world, ue_world, source, floor_z=None):
        """Record one camera at a fixed, independent pose with no joint history."""
        self.rig.reset()
        matrix = self.rig.poses(body_pose)[camera_id]
        mount = self.rig.body_poses()[camera_id]
        camera = self.cameras[camera_id]
        truth, qt_world, ue_world = (np.asarray(points, float) for points in (truth, qt_world, ue_world))
        reference = pixels(camera, matrix, truth)
        qt = _qt(camera, body_pose, mount, qt_world)
        ue = _ue_model(camera, matrix, ue_world)
        if not all(in_frame(camera, xy) for xy in (reference, qt, ue)):
            raise ValueError(f"{kind} {ident} 的参考点超出 {camera_id} 画面")
        floor = None
        if floor_z is not None:
            # The observer recesses only the floor texture to avoid z-fighting.
            shifted = qt_world.copy()
            shifted[:, 2] = floor_z
            floor = _qt(camera, body_pose, mount, shifted)
        self.groups.append({
            "kind": kind, "id": ident, "aisle_id": aisle, "camera_id": camera_id,
            "pose_enu_flu": body_pose, "T_fcu_camera": mount.tolist(), "T_world_camera": matrix.tolist(),
            "gimbals": self.rig.gimbals, "pose_source": source, "point_labels": labels,
        })
        for i, (label, xyz) in enumerate(zip(labels, truth, strict=True)):
            screen = self.widget.screen(xyz[:2])
            self.rows.append({
                "kind": kind, "object_id": ident, "aisle_id": aisle, "landmark": label, "camera_id": camera_id,
                "x_m": xyz[0], "y_m": xyz[1], "z_m": xyz[2], "qt_map_u": screen.x(), "qt_map_v": screen.y(),
                "qt_map_return_m": np.linalg.norm(self.widget.world(screen) - xyz[:2]),
                "qt_enu_error_m": np.linalg.norm(qt_world[i] - xyz), "ue_enu_error_m": np.linalg.norm(ue_world[i] - xyz),
                "qt_u": qt[i, 0], "qt_v": qt[i, 1], "ue_model_u": ue[i, 0], "ue_model_v": ue[i, 1],
                "research_u": reference[i, 0], "research_v": reference[i, 1],
                "qt_error_px": np.linalg.norm(qt[i] - reference[i]),
                "ue_model_error_px": np.linalg.norm(ue[i] - reference[i]),
                "qt_floor_plane_error_px": np.linalg.norm(floor[i] - reference[i]) if floor is not None else None,
            })

    def rack_ends(self, path):
        """Locate the aisle-facing end post centres independently in collision boxes and GLB vertices."""
        world = self.widget.scene["world"]
        hall = Rig(path, world["origin"])
        parts = {item.name: item for item in hall.parts}
        boxes = {item["id"]: item for item in world["boxes"]}
        racks = {item["id"]: item for item in world["layout"]["racks"]}
        for lane in aisle_specs(world["layout"]):
            for side, sign, name in (("north", -1, "gimbal_left"), ("south", 1, "gimbal_right")):
                rack = racks[lane[side + "_rack"]]
                # Offset the optical probe outside the row to see the post slots.
                for label, bay, dx in (("west", 0, .032), ("east", rack["bays"], -.032)):
                    ident = f'post-{rack["id"]}-{sign:+d}-{bay}'
                    box, part = boxes[ident], parts[ident]
                    vertices = hall.meshes[part.mesh][0][:, :3]
                    extents = np.stack([vertices.min(axis=0), vertices.max(axis=0)]) + np.asarray(part.center, float)
                    face = extents.mean(axis=0)
                    face[1] = extents[1 if sign > 0 else 0, 1]
                    expected = np.asarray(box["center"], float)
                    expected[1] += sign * box["size"][1] / 2
                    probe = [expected[0] - dx, lane["center_y_m"], expected[2] - .07, 0., 0., 0.]
                    self.add("rack_end", ident, lane["id"], [label], name, probe,
                             [expected], [_enu(position(face))], [face],
                             "static optical probe of the aisle-facing end post, no executed flight")

    def prints(self, folder):
        """Use the same planes and reading order as the Qt and native UE exports."""
        scene = self.widget.scene
        plan = scene["inspection_plan"]
        ground = Ground(scene)
        if len(ground.tape) != len(scene["lines"]) or ground.tape_patches:
            raise ValueError("固定姿态量尺要求每条胶带为一条完整的连续带")
        quick = folder / "qt"
        quick.mkdir()  # The two renderers can use the same file name for different Tag layers.
        planes = list(render3d._textures(scene, *render3d._bounds(scene), quick))
        plates = (p for p in planes if p["plate"])
        prints = (p for p in planes if not p["ground"] and not p["plate"])
        quads = {}
        for key, _, faces, surface in _layers(ground, folder):
            if key.startswith(("plate-", "tag-", "tape-")):
                center, (vertices, _) = _quad_mesh(faces, surface)
                quads[key] = vertices[:, :3].astype(float) + center
        targets = {t["id"]: (t, p) for t, p in zip(scene["world"]["targets"], plates, strict=True)}
        for row in plan["checkpoints"]:
            for name, ident in row["target_ids"].items():
                target, plane = targets[ident]
                w, h = plane["scale"].x(), plane["scale"].y()
                corners = [_point(plane, u*w/2, v*h/2) for u, v in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
                if sha256(plane["url"].toLocalFile()) != sha256(folder / f"plate-{ident}.png"):
                    raise ValueError(f"标牌 {ident} 的 Qt 和 UE 贴图不一致")
                self.add("target", str(ident), row["aisle_id"], _CORNERS, name, pose(row),
                         plate_corners(target), corners, quads[f"plate-{ident}"], f'planned checkpoint {row["index"]}')
        jobs = {row["tag_id"]: row for row in plan["waypoints"] if "tag_id" in row}
        for tag, plane in zip(scene["tags"], prints, strict=True):
            ident, width = tag["id"], tag["size"]
            if ident not in jobs:
                raise ValueError(f"Tag {ident} 缺少对应的校准航点")
            row = jobs[ident]
            theta = np.radians(tag.get("yaw_deg", 0.))
            c, s = np.cos(theta), np.sin(theta)
            corners = [_point(plane, width*(c*u-s*v)/2, width*(s*u+c*v)/2)
                       for u, v in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            paper = quads[f"tag-{ident}"]
            origin = paper.mean(axis=0)
            border = origin + (paper - origin) * (width / tag_extent(tag))
            self.add("tag", str(ident), row["aisle_id"], _CORNERS, "down", pose(row),
                     tag_corners(tag), corners, border, f'planned calibration {row["index"]}')
        for i, (line, path) in enumerate(zip(scene["lines"], line_paths(scene), strict=True)):
            # Midpoints of the two open quad edges are the physical tape ends.
            for j, label, indices in ((0, "start", [0, 3]), (-1, "end", [-3, -2])):
                x, y = path[j]
                z = scene["ground_z"]
                native = quads[f"tape-{i}"][indices].mean(axis=0)
                probe = [x - .193, y + .055, z + TRANSIT_Z, 0., 0., 0.]
                self.add("line_end", line["id"], line["aisle_id"], [label], "down", probe,
                         [[x, y, z]], [[*self.widget.paths[i][j], z]], [native],
                         "static offset downward view, no executed flight", _enu(planes[0]["at"])[2])


def _maxima(rows):
    return {key: max((float(row[key]) for row in rows if row[key] is not None), default=None) for key in _ERRORS}


def export(layout, output, *, mesh_version=None):
    """Write a new map and landmark table with its matching pose and asset hashes."""
    output = Path(output)
    scene = layout_scene(layout, mesh_version=mesh_version)
    world = scene["world"]
    layout = world["layout"]
    output.mkdir(parents=True, exist_ok=False)
    path = checked_asset(world, "hall")
    app = QApplication.instance() or QApplication(["projection", "-platform", "offscreen"])
    widget = MapView()
    try:
        widget.resize(*_MAP_SIZE)
        widget.set_scene(scene)
        if widget.error:
            raise ValueError(widget.error)
        if not widget.grab().save(str(output / "qt-map.png")):
            raise OSError("无法保存 Qt 俯视图")
        audit = _Audit(widget)
        audit.rack_ends(path)
        with TemporaryDirectory(dir=output) as folder:
            audit.prints(Path(folder))
    finally:
        widget.close()
        app.processEvents()
    table = output / "audit.csv"
    with table.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, list(audit.rows[0]))
        writer.writeheader()
        writer.writerows(audit.rows)
    totals = Counter(group["kind"] for group in audit.groups)
    summary = {
        "farm": layout["farm"], "layout_id": layout["layout_id"], "revision": layout["revision"],
        "layout_hash": scene["layout_hash"], "mesh_version": world["crop"]["mesh_version"],
        "native_glb_sha256": sha256(path), "rig_hash": audit.rig.rig_hash, "aircraft_id": "04",
        "source_code": _source_hashes(), "map_resolution": _MAP_SIZE,
        "source": "Qt observer, native UE mesh and modelled camera matrix, 04 geometric projection",
        "units": "metres, pixel centres at zero, distances are 2D/3D Euclidean",
        "aisles": len(layout["aisles"]), "samples": len(audit.rows), "groups": dict(totals),
        "maxima": _maxima(audit.rows), "poses": audit.groups, "audit_sha256": sha256(table),
        "maxima_by_kind": {k: _maxima([r for r in audit.rows if r["kind"] == k]) for k in totals},
    }
    write_json(output / "summary.json", summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description="生成 04 静态同名点的 Qt、UE 模型与科研投影参考表")
    parser.add_argument("layout", type=Path, help="L1 多廊布局")
    parser.add_argument("--mesh-version", type=int, help="复核指定原生几何版本，省略时使用最新版")
    parser.add_argument("--output", type=Path, required=True, help="输出至新目录")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    try:
        info = export(args.layout, args.output, mesh_version=args.mesh_version)
    except (ValueError, TypeError, KeyError, OSError) as exc:
        parser.error(str(exc))
    fields = ("farm", "samples", "groups", "maxima", "audit_sha256")
    print(json.dumps({key: info[key] for key in fields}, indent=2))


if __name__ == "__main__":
    main()
