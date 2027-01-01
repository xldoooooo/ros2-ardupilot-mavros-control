"""Export the two metric factory rigs and optical layers for Unreal.

Keep the original 14-float Rig vertex format and ENU winding. The viewer
alone converts to centimetres and switches handedness.
"""

import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from ..factory import checked_asset, signature
from ..factory.rig import Part, Rig, brackets
from ..ground import Ground
from ..inspection_media.gimbal import _face, _plate
from .surface import refine

# Slots 0..4 are the existing GLB surfaces. UV1 is reserved for plant joints.
SLAB, PRINT = 5, 6
UV = ((0, 0), (1, 0), (1, 1), (0, 1))  # TL, TR, BR, BL in the source image.
# One little-endian ID-addressed record per real organ. The sparse state
# packet indexes these rows, never the optional display-only leaves.
ORGAN_KINDS = ("leaf", "small", "flower", "fruit")
ORGAN_DTYPE = np.dtype([("kind", "<u4"), ("root", "<f4", 3), ("tip", "<f4", 3),
                        ("normal", "<f4", 3), ("area", "<f4")])


def _quad_mesh(faces, surface):
    """Build flat faces with declared outward normals without mirroring their prints."""
    vertices = np.zeros((4 * len(faces), 14), dtype="<f4")
    indices = []
    center = np.mean([xyz for xyz, _ in faces], axis=(0, 1))
    for i, (xyz, normal) in enumerate(faces):
        start = 4 * i
        quad = vertices[start:start + 4]
        quad[:, :3] = xyz - center
        quad[:, 3:6] = normal
        quad[:, 6:8] = UV
        quad[:, 13] = surface
        order = np.array([0, 1, 2, 0, 2, 3])
        if np.dot(np.cross(xyz[1] - xyz[0], xyz[2] - xyz[0]), normal) < 0:
            order = order[::-1]
        indices.extend(order + start)
    return center, (vertices, np.array(indices, dtype="<u4"))


def _layers(ground, directory, *, read_only=False):
    """Recreate the physical layers from the same sources as the EGL cameras."""
    scene = ground.scene
    world = scene["world"]

    def floor(xy, z):
        return np.column_stack((xy, np.full(4, z))), (0, 0, 1)

    def paint(name, bgr):
        path = directory / f"{name}.png"
        if read_only:
            if not np.array_equal(cv2.imread(str(path), cv2.IMREAD_UNCHANGED), bgr):
                raise ValueError(f"原生贴图与实物层不符 {path.name}")
        elif not cv2.imwrite(str(path), bgr):
            raise OSError(f"无法写入贴图 {path}")
        return path.name

    background = scene["background"]
    xmin, ymin, xmax, ymax = background["bounds"]
    xy = [[xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    slab = Path(background["texture"]).read_bytes()
    if read_only:
        if (directory / "slab.jpg").read_bytes() != slab:
            raise ValueError("原生地坪与布局不符")
    else:
        (directory / "slab.jpg").write_bytes(slab)
    # Lower the slab by a sheet thickness to keep prints exactly on the calibrated plane.
    yield "slab", "slab.jpg", [floor(xy, ground.z - 0.0003)], SLAB
    for n, (band, color) in enumerate(ground.tape):
        name = f"tape-{n}"
        faces = [floor(band[[i, i + 1, -i - 2, -i - 1]], ground.z) for i in range(len(band) // 2 - 1)]
        yield name, paint(name, np.full((2, 2, 3), color, "u1")), faces, PRINT
    for n, (texture, corners) in enumerate(ground.tape_patches):
        name = f"tape-patch-{n}"
        yield name, paint(name, texture), [floor(corners, ground.z - .0001)], PRINT
    for tag, (marker, paper, z) in zip(scene["tags"], ground.papers, strict=True):
        name = f"tag-{tag['id']}"
        yield name, paint(name, marker), [floor(paper, z)], PRINT
    for n, (polygon, color) in enumerate(ground.covers):
        if len(polygon) != 4 or any(tag.get("z", ground.z) != ground.z for tag in scene["tags"]):
            raise ValueError("UE 的平面遮挡物需四个角，所有 Tag 须在地坪高度")
        name = f"cover-{n}"
        yield name, paint(name, np.full((2, 2, 3), color, "u1")), [floor(polygon, ground.z + .0001)], PRINT
    for target in world["targets"]:
        name = f"plate-{target['id']}"
        sign = target.get("normal_y", -1)
        xyz = _face(np.array(target["center"], float), target["size"], 1, sign)
        if sign == 1:
            xyz = xyz[[1, 0, 3, 2]]  # Text reads left to right from the opposite aisle face.
        yield name, paint(name, _plate(target["id"])), [(xyz, (0, sign, 0))], PRINT
    texture = paint("bracket", np.full((2, 2, 3), (105, 94, 81), "u1"))
    for n, (center, size) in enumerate(brackets(world)):
        faces = [
            (_face(np.array(center), size, axis, sign), normal * sign)
            for axis, normal in enumerate(np.eye(3))
            for sign in (-1, 1)
        ]
        yield f"bracket-{n}", texture, faces, 0


def export(farm, output, *, detail=False, sample=False, layout=None, mesh_version=None):
    """Write shared prototypes once and preserve all per-instance organ offsets."""
    if mesh_version is not None and layout is None:
        raise ValueError("--mesh-version 仅用于多廊归档数据")
    if layout is not None:
        from ..layout import load_layout

        layout = load_layout(layout)
        if sample or detail:
            raise ValueError("自定义布局使用原生科研层，不能套用旧展示资产")
        if farm is not None and layout["farm"] != farm:
            raise ValueError("布局场地与 --farm 不一致")
        farm = layout["farm"]
        directory = Path(output) / farm
        if directory.exists() and any(directory.iterdir()):
            raise FileExistsError(f"请给新布局使用独立空目录 {directory}")
    farm = farm or "fuyang"
    source = layout if layout is not None else f"strawberry_{farm}"
    if mesh_version is not None:
        from ..layout import layout_scene

        source = layout_scene(layout, mesh_version=mesh_version)
    ground = Ground(source)
    world = ground.scene["world"]
    crop = world["crop"]
    hall = Rig(checked_asset(world, "hall"), world["origin"])
    aircraft = Rig(checked_asset(world, "aircraft"))
    directory = Path(output) / farm
    directory.mkdir(parents=True, exist_ok=True)
    if sample and farm == "fuyang":
        export_airframes(output, aircraft)
    parts, meshes = [], []

    def add(part, texture, body=False, first=0):
        parts.append({"name": part.name, "mesh": first + part.mesh, "center": part.center.tolist(),
                          "begin": part.begin, "count": part.count, "texture": texture, "body": body})

    for role, rig in (("hall", hall), ("aircraft", aircraft)):
        texture = f"{role}.jpg"
        (directory / texture).write_bytes(rig.atlas)
        refine(rig.atlas, directory, aircraft=role == "aircraft")
        for part in rig.parts:
            add(part, texture, role == "aircraft", len(meshes))
        meshes.extend(rig.meshes)
    for name, texture, faces, surface in _layers(ground, directory):
        center, mesh = _quad_mesh(faces, surface)
        add(Part(name, len(meshes), center, 0, 0), texture)
        meshes.append(mesh)

    if sample or detail:
        from .presentation import build
        from .surface import refine_berries, refine_slab

        refine_berries(directory)
        refine_slab(directory, ground.scene)

        if sample and farm != "fuyang":
            raise ValueError("六米样板仅适用于富阳")
        shown, prototypes, lights = build(hall, aircraft, crop, parts, meshes, sample=sample)
        target = directory / ("sample" if sample else "detail")
        path = _geometry(target, hall, crop, shown, prototypes, lights)
        if sample:
            return path
    # Legacy halls have no organ index file. Do not give them an L1 layout identity.
    metadata = {"farm": farm, "legacy_hall_hash": signature(world, "hall")}
    if layout is not None:
        metadata = _layout_index(directory, hall, world, parts)
    return _geometry(directory, hall, crop, parts, meshes, _native_lamps(parts, meshes, layout), **metadata)


def _layout_index(directory, hall, world, parts):
    """Publish the rig's physical ranges before the final geometry manifest."""
    from ..layout import layout_digests

    layout = world["layout"]
    table = np.empty(len(hall.organs), dtype=ORGAN_DTYPE)
    for i, (kind, root, tip, normal, area) in enumerate(hall.organs):
        table[i] = (ORGAN_KINDS.index(kind), root, tip, normal, area)
    (directory / "organs.bin").write_bytes(table.tobytes())
    boxes = {box["id"]: box for box in world["boxes"]}
    tiers = {r["id"]: r for r in layout["racks"]}
    version = world["crop"]["mesh_version"]
    for part in parts:
        if box := boxes.get(part["name"]):
            for key in ("rack_id", "aisle_id", "level", "normal_y", "species", "plants"):
                if key in box:
                    part[key] = box[key]
            if version >= 2 and "rack_id" in box:
                rack = tiers[box["rack_id"]]
                for key in ("first_lip_m", "pitch_m", "levels"):
                    part[key] = rack[key]
            if part.get("species", "strawberry") != "strawberry":
                part["foliage"] = True  # Non-fruiting crops have no berry material pass.
    metadata = {"mesh_version": version} if version >= 2 else {}
    return dict(farm=layout["farm"], layout_id=layout["layout_id"], revision=layout["revision"], **metadata,
                generator_version=layout["generator_version"], **layout_digests(layout),
                hall_hash=signature(world, "hall"), organ_hash=hashlib.sha256(table).hexdigest(),
                organ_stride=ORGAN_DTYPE.itemsize, organ_kinds=ORGAN_KINDS)


def _native_lamps(parts, meshes, layout=None):
    """Measure the paired strips on the legacy sensor mesh without rewriting its UVs."""
    racks = {r["id"]: r for r in layout["racks"]} if layout else {}
    lamps = []
    for part in parts:
        name = part["name"]
        if name == "roof":
            group = 12
        elif "rack_id" in part and name.startswith(("lights-", "bed-")):
            # The display has six fixed drivers per side. Additional levels
            # share the highest driver. Each physical fixture stays separate.
            shelf = part["level"] - (1 if name.startswith("lights-") else 2)
            group = min(5, shelf)
            if shelf >= 0 and part["rack_id"] == layout["aisles"][0]["south_rack"]:
                group += 6
        elif name.startswith(("lights-", "bed-")):
            kind, side, *level = name.split("-")
            shelf = 5 if kind == "lights" else int(level[0]) - 1
            # The native GLB also has unused lower covers below the first tier.
            group = shelf + (6 if side == "south" else 0) if shelf >= 0 else -1
        else:
            continue
        part["group"] = group
        if group < 0:
            continue
        v, _ = meshes[part["mesh"]]
        bottom = v[(v[:, 13] == 2) & (v[:, 5] < -.98), :3] + np.array(part["center"])
        for bank in bottom.reshape(-1, 8, 3):
            width, height, _ = np.ptp(bank, axis=0)
            lamps.append({"group": group, "center": bank.mean(axis=0).tolist(), "width": width, "height": height})
            if "rack_id" in part:
                row = racks[part["rack_id"]]
                lamps[-1]["outer"] = row["depth_m"] / 2 - abs(lamps[-1]["center"][1] - row["y"]) < .14
    return lamps


def _geometry(directory, hall, crop, parts, meshes, fixtures=None, **metadata):
    """Store independent indexed prototypes in the loader's little-endian format."""
    manifest = {"organ_count": len(hall.organs), "half_width": crop["aisle_width_m"] / 2,
                "pitch": crop["pitch_m"], "first_lip": crop["first_lip_m"], "meshes": [], "parts": parts}
    if fixtures is not None:
        manifest["fixtures"] = fixtures
    manifest.update(metadata)
    return _write_geometry(directory, manifest, meshes)


def _write_geometry(directory, manifest, meshes):
    """Store the same mesh and index format for rooms and standalone aircraft."""
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / "geometry.bin").open("wb") as stream:
        for vertices, indices in meshes:
            manifest["meshes"].append({"offset": stream.tell(), "vertices": len(vertices), "indices": len(indices)})
            stream.write(vertices.astype("<f4", copy=False).tobytes())
            stream.write(indices.astype("<u4", copy=False).tobytes())
    if "layout_hash" in manifest or "legacy_hall_hash" in manifest or "model" in manifest:
        with (directory / "geometry.bin").open("rb") as stream:
            manifest["geometry_sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
    path = directory / "scene.json"
    path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return path


def export_airframes(output, aircraft=None):
    """Export 03 and 04 without rebuilding the accepted room or its original 01."""
    from .airframe03 import components

    if aircraft is None:
        from ..scene import load_scene

        aircraft = Rig(checked_asset(load_scene("strawberry_fuyang")["world"], "aircraft"))
    folder = Path(output) / "fuyang" / "aircraft"
    for model in ("03", "04"):
        parts, meshes = [], []
        for name, (pivot, mesh) in components(aircraft, model).items():
            parts.append({"name": name, "center": (pivot / 1000).tolist(), "mesh": len(meshes),
                          "body": True, "texture": "aircraft.jpg", "begin": 0, "count": 0})
            meshes.append(mesh)
        _write_geometry(folder / model, {"model": model, "meshes": [], "parts": parts}, meshes)
    return folder


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--farm", choices=("fuyang", "jiande"), help="默认富阳，自定义布局时按文件选择")
    parser.add_argument("--layout", type=Path, help="导出一份独立的定版多廊布局")
    parser.add_argument("--mesh-version", type=int, help="按归档指定原生几何版本，省略时用最新版")
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--detail", action="store_true", help="另生成展示档三档植株、精细机体与真实灯具")
    scope.add_argument("--sample", action="store_true", help="仅生成富阳 x=4~10m 展示样板")
    scope.add_argument("--airframes", action="store_true", help="仅生成样板 03/04 机体，保留 01 和原厂房数据")
    scope.add_argument("--verify", action="store_true", help="按布局复核已有原生数据和烘焙摘要，不改写数据根目录")
    parser.add_argument("--output", required=True, type=Path, help="资产根目录，下级目录按场地命名")
    args = vars(parser.parse_args())
    if args.pop("verify"):
        from ..factory.native_check import verify_native

        if args["layout"] is None:
            parser.error("--verify 需要 --layout 作为核验依据")
        try:
            report = verify_native(args["layout"], args["output"], args["farm"], args["mesh_version"])
        except (OSError, KeyError, ValueError, IndexError, TypeError) as exc:
            parser.error(str(exc))
        print(json.dumps(report, indent=2, allow_nan=False))
    elif args.pop("airframes"):
        if args["farm"] == "jiande" or args["layout"] is not None or args["mesh_version"] is not None:
            parser.error("独立机体仅用于富阳样板")
        print(export_airframes(args["output"]))
    else:
        print(export(**args))
