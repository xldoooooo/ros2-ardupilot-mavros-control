"""Offline comparison of a native UE data root with a portable layout and the
meshes used by Qt and EGL. All outputs are portable counts, hashes and metres.
"""

import hashlib
import json
from pathlib import Path

import numpy as np

from ..ground import Ground, tag_extent
from ..layout import layout_digests, layout_scene, load_layout
from ..scene import tag_corners
from . import checked_asset, signature
from .envelopes import ROUNDING_M
from .rig import Rig


def _sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def _read_meshes(meta, data):
    """Reject overlapping ranges, truncated triangles, non-finite vertices and trailing bytes."""
    offset = 0
    for i, mesh in enumerate(meta["meshes"]):
        count, n = mesh["vertices"], mesh["indices"]
        if mesh["offset"] != offset or count < 3 or n < 3 or n % 3:
            raise ValueError(f"原生网格 {i} 范围或面数无效")
        v = np.frombuffer(data, "<f4", 14 * count, offset).reshape(-1, 14)
        offset += v.nbytes
        faces = np.frombuffer(data, "<u4", n, offset)
        offset += faces.nbytes
        if faces.max() >= len(v) or not np.isfinite(v).all():
            raise ValueError(f"原生网格 {i} 顶点或索引无效")
        yield v, faces
    if offset != len(data):
        raise ValueError("几何文件存在未引用数据")


def _organs(meta, hall, path):
    """Compare every ordered root, rest tip, normal, area and tissue kind."""
    kinds = ["leaf", "small", "flower", "fruit"]
    rows = np.fromfile(path, dtype=[("kind", "<u4"), ("values", "<f4", 10)])
    if (path.stat().st_size != len(rows) * 44 or meta["organ_stride"] != 44 or meta["organ_kinds"] != kinds
            or len(rows) != meta["organ_count"] or len(rows) != len(hall.organs)):
        raise ValueError("全局器官表长度或格式不符")
    for i, (kind, root, tip, normal, area) in enumerate(hall.organs):
        if (rows["kind"][i] != kinds.index(kind)
                or not np.array_equal(rows["values"][i], np.float32([*root, *tip, *normal, area]))):
            raise ValueError(f"全局器官 {i} 与原生绑定不符")


def _check_layers(ground, folder, parts, meshes, first):
    """Compare the optical layer and reconstruct physical corners from exported UV0."""
    from ..ue.export import _layers, _quad_mesh

    errors = {"tag": 0., "plate": 0., "tape": 0., "cover": 0., "bracket": 0., "slab": 0.}
    tags = {f"tag-{tag['id']}": tag for tag in ground.scene["tags"]}
    targets = {f"plate-{t['id']}": t for t in ground.scene["world"]["targets"]}
    layers = _layers(ground, folder, read_only=True)
    for i, (name, texture, faces, surface) in enumerate(layers, first):
        part = parts.pop(name)
        if (part["texture"] != texture or part["body"] or part["begin"] or part["count"] or part["mesh"] != i):
            raise ValueError(f"{name} 印刷或支架绑定错误")
        v, index = meshes[i]
        _, (expected, triangles) = _quad_mesh(faces, surface)
        if not np.array_equal(v[:, 3:], expected[:, 3:]) or not np.array_equal(index, triangles):
            raise ValueError(f"{name} 法线、UV 或三角面不匹配")
        actual = v[:, :3] + part["center"]
        reference = np.concatenate([q[0] for q in faces])
        error = np.max(np.abs(actual - reference))
        if name in tags:
            tag = tags[name]
            # Printed corners include the quiet zone. Recover the black border.
            center = actual.mean(axis=0)
            border = center + (actual - center) * (tag["size"] / tag_extent(tag))
            error = max(error, np.max(np.abs(border - tag_corners(tag))))
        if name in targets:
            t = targets[name]
            sign = t["normal_y"]
            offset = np.array([[sign, sign, 1], [-sign, sign, 1], [-sign, sign, -1], [sign, sign, -1]])
            corners = t["center"] + .5 * offset * t["size"]
            error = max(error, np.max(np.abs(actual - corners)))
        if not np.isfinite(error) or error > ROUNDING_M:
            raise ValueError(f"{name} ENU 位置偏差 {error} m")
        kind = name.split("-")[0]
        errors[kind] = max(errors[kind], float(error))
    if parts or i + 1 != len(meshes):
        raise ValueError("场地有多余组件或原型")
    return errors


def verify_native(layout, output, farm=None, mesh_version=None):
    """Read-only compare binary geometry, anchors, bindings and optional baked visibility."""
    from ..ue.export import _native_lamps

    layout = load_layout(layout)
    if farm is not None and farm != layout["farm"]:
        raise ValueError("场地与 --farm 不符")
    folder = Path(output) / layout["farm"]
    meta = json.loads((folder / "scene.json").read_bytes())
    revision = meta.get("mesh_version", 1)
    if mesh_version is not None and mesh_version != revision:
        raise ValueError("场地与 --mesh-version 不符")
    scene = layout_scene(layout, mesh_version=revision)
    world = scene["world"]
    racks = {r["id"]: r for r in layout["racks"]}
    expected = {k: layout[k] for k in ("farm", "layout_id", "revision", "generator_version")}
    expected.update(layout_digests(layout), hall_hash=signature(world, "hall"),
                    geometry_sha256=_sha(folder / "geometry.bin"), organ_hash=_sha(folder / "organs.bin"))
    crop = world["crop"]
    expected.update(half_width=crop["aisle_width_m"] / 2, pitch=crop["pitch_m"], first_lip=crop["first_lip_m"])
    for key, value in expected.items():
        if meta.get(key) != value:
            raise ValueError(f"原生数据摘要或身份不符 {key}")
    meshes = list(_read_meshes(meta, (folder / "geometry.bin").read_bytes()))
    parts = {p["name"]: p for p in meta["parts"]}
    if len(parts) != len(meta["parts"]):
        raise ValueError("原生组件名称重复")
    boxes = {b["id"]: b for b in world["boxes"]}
    first, worst = 0, 0.
    for role in ("hall", "aircraft"):
        rig = Rig(checked_asset(world, role), world["origin"] if role == "hall" else (0, 0, 0))
        if role == "hall":
            _organs(meta, rig, folder / "organs.bin")
        if (folder / f"{role}.jpg").read_bytes() != rig.atlas:
            raise ValueError(f"{role} 原生图集不符")
        for i, (vertices, indices) in enumerate(rig.meshes, first):
            v, faces = meshes[i]
            if not np.array_equal(v, vertices) or not np.array_equal(faces, indices):
                raise ValueError(f"原生网格 {i} 与观察端顶点或索引不符")
        for part in rig.parts:
            p = parts.pop(part.name)
            if (p["mesh"] != first + part.mesh or p["center"] != part.center.tolist()
                    or p["body"] != (role == "aircraft") or p["texture"] != f"{role}.jpg"
                    or (p["begin"], p["count"]) != (part.begin, part.count)):
                raise ValueError(f"{part.name} 原生位置或器官区间不符")
            if role == "hall":
                b = boxes[part.name]
                for key in ("rack_id", "aisle_id", "level", "normal_y", "species", "plants"):
                    if p.get(key) != b.get(key):
                        raise ValueError(f"{part.name} 的物理绑定 {key} 不符")
                if revision >= 2 and "rack_id" in b:
                    rack = racks[b["rack_id"]]
                    if any(p.get(k) != rack[k] for k in ("pitch_m", "first_lip_m", "levels")):
                        raise ValueError(f"{part.name} 的层距、层数或高度不符")
                xyz = meshes[p["mesh"]][0][:, :3]
                extents = np.array([xyz.min(axis=0), xyz.max(axis=0)]) + p["center"]
                target = b["center"] + np.outer([-.5, .5], b["size"])
                error = float(np.max(np.abs(extents - target)))
                if error > ROUNDING_M:
                    raise ValueError(f"{part.name} 原生边界偏差 {error} m")
                worst = max(worst, error)
        first += len(rig.meshes)
    errors = _check_layers(Ground(scene), folder, parts, meshes, first)
    lamps = [{k: v for k, v in p.items() if k != "group"} for p in meta["parts"]]
    if _native_lamps(lamps, meshes, layout) != meta["fixtures"] or lamps != meta["parts"]:
        raise ValueError("实际灯带与原生灯具清单不符")
    static = None
    if (folder / "bake.json").exists() or (folder / "static.bin").exists():
        bake = json.loads((folder / "bake.json").read_bytes())
        count = sum(len(meshes[p["mesh"]][0]) for p in meta["parts"] if not p["body"] and not p["count"])
        static = _sha(folder / "static.bin")
        if (bake["scene_sha256"] != _sha(folder / "scene.json") or bake["sha256"] != static
                or bake["geometry_sha256"] != meta["geometry_sha256"] or bake["vertices"] != count
                or (folder / "static.bin").stat().st_size != count):
            raise ValueError("静态烘焙与场地清单不符")
    return {**expected, "mesh_version": revision, "static_sha256": static,
            "parts": len(meta["parts"]), "fixtures": len(meta["fixtures"]), "organs": meta["organ_count"],
            "tags": len(scene["tags"]), "targets": len(world["targets"]), "lines": len(scene["lines"]),
            "max_delta_m": {"boxes": worst, **errors}}
