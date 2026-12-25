"""Export the two metric factory rigs and optical layers for Unreal.

Keep the original 14-float Rig vertex format and ENU winding. The viewer
alone converts to centimetres and switches handedness.
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from ..factory import checked_asset
from ..factory.rig import Part, Rig, brackets
from ..ground import Ground
from ..inspection_media.gimbal import _face, _plate
from .surface import refine

# Slots 0..4 are the existing GLB surfaces. UV1 is reserved for plant joints.
SLAB, PRINT = 5, 6
UV = ((0, 0), (1, 0), (1, 1), (0, 1))  # TL, TR, BR, BL in the source image.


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


def _layers(ground, directory):
    """Recreate the physical layers from the same sources as the EGL cameras."""
    scene = ground.scene
    world = scene["world"]

    def floor(xy, z):
        return np.column_stack((xy, np.full(4, z))), (0, 0, 1)

    def paint(name, bgr):
        path = directory / f"{name}.png"
        if not cv2.imwrite(str(path), bgr):
            raise OSError(f"无法写入贴图 {path}")
        return path.name

    background = scene["background"]
    xmin, ymin, xmax, ymax = background["bounds"]
    xy = [[xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]
    (directory / "slab.jpg").write_bytes(Path(background["texture"]).read_bytes())
    # Lower the slab by a sheet thickness to keep prints exactly on the calibrated plane.
    yield "slab", "slab.jpg", [floor(xy, ground.z - 0.0003)], SLAB
    for n, (band, color) in enumerate(ground.tape):
        name = f"tape-{n}"
        faces = [floor(band[[i, i + 1, -i - 2, -i - 1]], ground.z) for i in range(len(band) // 2 - 1)]
        yield name, paint(name, np.full((2, 2, 3), color, "u1")), faces, PRINT
    for tag, (marker, paper, z) in zip(scene["tags"], ground.papers, strict=True):
        name = f"tag-{tag['id']}"
        yield name, paint(name, marker), [floor(paper, z)], PRINT
    for target in world["targets"]:
        name = f"plate-{target['id']}"
        xyz = _face(np.array(target["center"], float), target["size"], 1, -1)
        yield name, paint(name, _plate(target["id"])), [(xyz, (0, -1, 0))], PRINT
    texture = paint("bracket", np.full((2, 2, 3), (105, 94, 81), "u1"))
    for n, (center, size) in enumerate(brackets(world)):
        faces = [
            (_face(np.array(center), size, axis, sign), normal * sign)
            for axis, normal in enumerate(np.eye(3))
            for sign in (-1, 1)
        ]
        yield f"bracket-{n}", texture, faces, 0


def export(farm, output, *, detail=False, sample=False):
    """Write shared prototypes once and preserve all per-instance organ offsets."""
    ground = Ground(f"strawberry_{farm}")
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
    return _geometry(directory, hall, crop, parts, meshes, _native_lamps(parts, meshes))


def _native_lamps(parts, meshes):
    """Measure the paired strips on the legacy sensor mesh without rewriting its UVs."""
    lamps = []
    for part in parts:
        name = part["name"]
        if name == "roof":
            group = 12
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
    return lamps


def _geometry(directory, hall, crop, parts, meshes, fixtures=None):
    """Store independent indexed prototypes in the loader's little-endian format."""
    manifest = {"organ_count": len(hall.organs), "half_width": crop["aisle_width_m"] / 2,
                "pitch": crop["pitch_m"], "first_lip": crop["first_lip_m"], "meshes": [], "parts": parts}
    if fixtures is not None:
        manifest["fixtures"] = fixtures
    return _write_geometry(directory, manifest, meshes)


def _write_geometry(directory, manifest, meshes):
    """Store the same mesh and index format for rooms and standalone aircraft."""
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / "geometry.bin").open("wb") as stream:
        for vertices, indices in meshes:
            manifest["meshes"].append({"offset": stream.tell(), "vertices": len(vertices), "indices": len(indices)})
            stream.write(vertices.astype("<f4", copy=False).tobytes())
            stream.write(indices.astype("<u4", copy=False).tobytes())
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
    parser.add_argument("--farm", choices=("fuyang", "jiande"), default="fuyang")
    scope = parser.add_mutually_exclusive_group()
    scope.add_argument("--detail", action="store_true", help="另生成展示档三档植株、精细机体与真实灯具")
    scope.add_argument("--sample", action="store_true", help="仅生成富阳 x=4~10m 展示样板")
    scope.add_argument("--airframes", action="store_true", help="仅生成样板 03/04 机体，保留 01 和原厂房数据")
    parser.add_argument("--output", required=True, type=Path, help="资产根目录，下级目录按场地命名")
    args = vars(parser.parse_args())
    if args.pop("airframes"):
        if args["farm"] != "fuyang":
            parser.error("独立机体仅用于富阳样板")
        print(export_airframes(args["output"]))
    else:
        print(export(**args))
