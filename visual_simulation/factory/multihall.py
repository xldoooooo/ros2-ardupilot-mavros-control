"""Convert portable aisle plans to shared collision, plant and camera geometry.
Ground textures and native GLBs are content-addressed local derivatives. No
editable scene points at a writable production asset or a Blender workspace.
"""

import hashlib
import json
import shutil
from functools import lru_cache
from pathlib import Path
from tempfile import TemporaryDirectory

from . import signature
from .crops import layout_beds

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / "local" / "multihall"
# v2 keeps longitudinal members intact. v3 distributes complete roof lamps by aisle.
MESH_VERSION = 3
# Readers keep the two archived mesh revisions alongside the current generator.
SUPPORTED_MESH_VERSIONS = (1, 2, MESH_VERSION)


def _room(hall):
    """The dimensions in a plan are between the inner faces of walls and ceiling."""
    left, right = hall["west_x_m"], hall["east_x_m"]
    bottom, top, height = hall["south_y_m"], hall["north_y_m"], hall["height_m"]
    w, d = right - left, top - bottom
    x, y = (left + right) / 2, (bottom + top) / 2
    for key, cx in (("west", left - .15), ("east", right + .15)):
        yield {"id": key, "kind": "wall", "center": [cx, y, height / 2], "size": [.3, d + .6, height]}
    for key, cy in (("south", bottom - .15), ("north", top + .15)):
        yield {"id": key, "kind": "wall", "center": [x, cy, height / 2], "size": [w, .3, height]}
    yield {"id": "roof", "kind": "ceiling", "center": [x, y, height + .17], "size": [w, d, .34]}


@lru_cache(maxsize=2)
def _template_hash(site):
    """Tie cache identity to the native source geometry, independent of its path."""
    with (HERE / site / "hall.glb").open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def world_from_layout(layout, *, mesh_version=None):
    """Share archived aircraft parameters, keeping new rows and plant IDs local to this plan."""
    from ..layout import aisle_specs, layout_digests, load_layout
    from ..scene import load_scene

    # The in-memory builder and an exported JSON snapshot must use the same
    # numeric spelling (e.g. 2 and 2.0) for all content-addressed assets.
    layout = load_layout(layout)
    site = layout["farm"]
    if mesh_version is None:
        mesh_version = MESH_VERSION
    if type(mesh_version) is not int or mesh_version not in SUPPORTED_MESH_VERSIONS:
        raise ValueError(f"未知原生几何版本 {mesh_version}")
    world = load_scene("strawberry_" + site)["world"]
    lane = aisle_specs(layout)[0]
    first = layout["racks"][0]
    # These scalar fields remain available to the single-aisle preview. The
    # physical sources are the individual racks, including edited tier spacing.
    crop = dict(layout["crop"], site=site, seed=layout["seed"],
                rack_depth_m=first["depth_m"], first_lip_m=first["first_lip_m"],
                pitch_m=first["pitch_m"], levels=first["levels"], bays=first["bays"],
                start_x_m=lane["start_x_m"], length_m=lane["end_x_m"] - lane["start_x_m"],
                aisle_width_m=lane["width_m"], template_sha256=_template_hash(site),
                mesh_version=mesh_version, binding_hash=layout_digests(layout)["binding_hash"])
    world.update(layout=layout, origin=layout["origin"], crop=crop, targets=[],
                 boxes=[*_room(layout["hall"]), *layout_beds(layout)])
    world["asset"] = str(CACHE / signature(world, "hall") / "hall.glb")
    return world


def background_from_layout(layout):
    """Cache a clean floor. Printed marks and defects remain independent optical layers."""
    from ..layout import aisle_specs, load_layout

    layout = load_layout(layout)
    hall = layout["hall"]
    bounds = [hall["west_x_m"], hall["south_y_m"], hall["east_x_m"], hall["north_y_m"]]
    lanes = aisle_specs(layout)
    floor = {"seed": layout["seed"], "site": layout["farm"], "rails": layout["rails"],
                 "bays": layout["racks"][0]["bays"], "lanes": lanes}
    digest = hashlib.sha256(json.dumps([bounds, floor], sort_keys=True).encode()).hexdigest()
    path = CACHE / "floors" / f"{digest}.jpg"
    if not path.exists():
        import cv2

        from .textures import epoxy

        path.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=path.parent) as folder:
            temp = Path(folder) / "slab.jpg"
            if not cv2.imwrite(str(temp), epoxy(bounds, floor)):
                raise OSError(f"无法生成地坪 {path}")
            temp.replace(path)
    return {"texture": str(path), "bounds": bounds}


def prepare(world):
    """Publish complete caches only. Never use a layout-supplied path as a write destination."""
    from .prototypes import build_hall

    path = CACHE / signature(world, "hall") / "hall.glb"
    if path != Path(world["asset"]) or path.resolve() != path:
        raise ValueError("厂房缓存与几何不符，请重新导入布局")
    if path.is_file() and path.with_name("aircraft.glb").is_file():
        return
    site = world["crop"]["site"]
    if site not in ("fuyang", "jiande") or _template_hash(site) != world["crop"]["template_sha256"]:
        raise ValueError("场地或原生模板已变更，请重新生成布局")
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as folder:
        model = Path(folder) / "hall.glb"
        build_hall(world, HERE / site / "hall.glb", model)
        aircraft = model.with_name("aircraft.glb")
        shutil.copyfile(HERE / site / "aircraft.glb", aircraft)
        aircraft.replace(path.with_name("aircraft.glb"))
        model.replace(path)
