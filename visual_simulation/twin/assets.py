"""Bind one station scene to a verified UE package, native geometry and camera assembly.
All file access, hashing and optional scientific dependencies stay in the observer process.
"""

import hashlib
import json
import math
import os
from pathlib import Path

from ..camera import camera_transform
from ..camera_rig import CameraRig
from ..factory import checked_asset, signature
from ..recording import sha256
from ..scene import SCENES
from ..ue import bridge
from ..ue.observer import observer_data

HOME = Path(__file__).resolve().parents[1] / "local/digital-twin"
PROGRAM = Path("Linux/StrawberrySim/Binaries/Linux/StrawberrySim-Linux-Shipping")
PROTOCOL = 1  # Shared by the package stamp, state extension and DigitalTwin in FarmMode.


def package(path=None):
    """An older scientific or workbench build cannot interpret invalid and stale samples."""
    default = HOME / PROGRAM
    if path is None:
        # Research and display may deliberately use different installed revisions.
        path = os.environ.get("VISUAL_SIM_TWIN_UE") or (default if default.is_file()
                                                       else os.environ.get("VISUAL_SIM_UE") or default)
    path = Path(path).expanduser().resolve()
    if not path.is_file() or not os.access(path, os.X_OK):
        raise ValueError("本机未安装数字孪生 UE5 Shipping 或不可执行，请检查观察包")
    stamp = path.with_name("digital-twin.json")
    if not stamp.is_file() or path.name != PROGRAM.name:
        raise ValueError("程序缺少数字孪生版本标识，请安装配套的 Linux Shipping 包")
    info = json.loads(stamp.read_text(encoding="utf-8-sig"))
    if info.get("protocol") != PROTOCOL or info.get("sha256") != sha256(path):
        raise ValueError("数字孪生协议或程序摘要不匹配，请重新安装同版观察包")
    return path, info


def roots(local_only=False):
    """Accept a single export or a small collection of exports, never search the whole disk."""
    setting = os.environ.get("VISUAL_SIM_TWIN_DATA")
    paths = [HOME / "data"] if local_only else (
        setting.split(os.pathsep) if setting else [HOME / "data", os.environ.get("VISUAL_SIM_UE_DATA")])
    for entry in paths:
        if not entry:
            continue
        path = Path(entry).expanduser().resolve()
        if path.is_dir():
            yield path
            yield from (p.resolve() for p in sorted(path.iterdir()) if p.is_dir() and p.name not in bridge.SITES)


def _geometry(folder, key, value):
    meta = json.loads((folder / "scene.json").read_text(encoding="utf-8-sig"))
    if meta.get(key) != value or not meta.get("geometry_sha256") or sha256(folder / "geometry.bin") != meta["geometry_sha256"]:
        raise ValueError(f"{value} 原生几何版本或 geometry.bin 摘要不符，请重新导出")
    return meta


def _body(paths, model):
    reason = ""
    for root in paths:
        folder = root / "fuyang"
        if not all((folder / f"aircraft-{layer}.png").is_file() for layer in ("fine", "relief")):
            continue
        try:
            if model == "01":
                meta = _geometry(folder, "farm", "fuyang")
                if not any(part["body"] for part in meta["parts"]):
                    raise ValueError("缺少 01 机体")
            else:
                _geometry(folder / "aircraft" / model, "model", model)
            return root
        except (ValueError, KeyError, OSError) as exc:
            reason = str(exc)
    raise ValueError(f"缺少匹配的 {model} 机体资源 · {reason or '请安装数字孪生数据包'}")


def _hall(paths, site, world, identity, recorded):
    layout_hash = identity.get("layout_hash")
    reason = ""
    for root in paths:
        folder = root / site
        manifest = folder / "scene.json"
        if not manifest.is_file():
            continue
        try:
            meta = json.loads(manifest.read_text(encoding="utf-8-sig"))
            if meta.get("layout_hash") != layout_hash:
                continue
            if layout_hash:
                observer_data(root, site, layout_hash, world=world, recorded=recorded, native_only=True)
                identity["organ_hash"] = meta["organ_hash"]
            else:
                _geometry(folder, "farm", site)
                if (meta.get("legacy_hall_hash") != signature(world, "hall")
                        or {"layout_id", "binding_hash", "hall_hash"} & meta.keys()):
                    raise ValueError("旧单廊未经校验或与源模型不一致")
                identity.update(layout_hash=f"legacy-{site}-v1", hall_hash=meta["legacy_hall_hash"])
            return root
        except (ValueError, KeyError, OSError) as exc:
            reason = str(exc)
    label = (layout_hash or "旧单廊")[:12]
    raise ValueError(f"{site} 场地 {label} 缺包或版本不符 · {reason or '请按当前布局重新导出原生层'}")


def installed_sensor(scene):
    """Only the default station installation is shared. Never use observer overrides for science."""
    program, _ = package(HOME / PROGRAM)
    world = scene["world"]
    identity = {"layout_hash": scene.get("layout_hash")}
    root = _hall(roots(local_only=True), world["crop"]["site"], world, identity, None)
    return {"VISUAL_SIM_UE": str(program), "VISUAL_SIM_UE_DATA": str(root)}


def scene_digest(scene):
    """Return the display identity of an already validated frozen scene, without requiring UE."""
    world = scene.get("world", {})
    if crop := world.get("crop"):
        return scene.get("layout_hash") or f"legacy-{crop['site']}-v1"
    return _sketch(scene)[0]


def _sketch(scene):
    world = scene.get("world", {})
    if "layout" in world or scene.get("layout_hash"):
        raise ValueError("布局缺少对应的物理场景")
    boxes, moving = [], []
    for box in world.get("boxes", []):
        if "active_s" in box or "velocity_m_s" in box:
            moving.append(box)
        else:
            boxes.append([*box["center"], *box["size"]])
    content = [scene["name"], scene["ground_z"], boxes, scene.get("tags"), world.get("targets")]
    if moving or "cylinder_demo" in world:
        content.extend([moving, world.get("cylinder_demo")])
    digest = hashlib.sha256(json.dumps(content, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return digest, boxes, moving


class Assets:
    """One immutable geometry binding. View and layer switches never change a source."""

    def __init__(self, scene, *, rig=None, sensors="all", model="", recorded=None):
        world = scene.get("world", {})
        self.world = world
        self.name = scene["name"]
        self.ground = scene["ground_z"]
        self.asset = None
        self.sketch = ""
        self.dynamic = []
        self.boxes = []
        self.site = world.get("crop", {}).get("site", "fuyang")
        paths = tuple(roots())
        if world.get("crop"):
            self.asset = checked_asset(world, "hall", prepare_missing=False)
            self.identity = bridge.observer_identity(world, self.asset, recorded)
            if scene.get("layout_hash") != self.identity.get("layout_hash"):
                raise ValueError("冻结场地与布局摘要不一致")
            self.data = _hall(paths, self.site, world, self.identity, recorded)
        else:
            self.sketch, self.boxes, self.dynamic = _sketch(scene)
            self.identity = {"layout_hash": self.sketch}
        self.targets = [target["center"] for target in world.get("targets", [])]
        self.tags = [[t["x"], t["y"], t.get("z", self.ground), t["id"]] for t in scene.get("tags", [])]
        self.route = [[p["x"], p["y"], p["z"]] for p in scene.get("waypoints", [])]
        # refresh/02 has a known down-facing camera but no distinct UE body. Never imply a
        # second inspection camera, live gimbal or model identification on this path.
        self.schematic = not rig and model not in ("01", "03", "04")
        self.rig = CameraRig("01", "down") if self.schematic else CameraRig(rig or model, sensors)
        self.model = self.rig.snapshot["aircraft_id"]
        if self.model not in ("01", "03", "04"):
            raise ValueError(f"没有对应的机体模型 {self.model}")
        # The mesh ID is not evidence of vehicle identity. 02 borrows the 01 mesh.
        self.aircraft = (model or "") if self.schematic else self.model
        if self.identity.get("rig_hash", self.rig.rig_hash) != self.rig.rig_hash:
            raise ValueError("记录中的相机装配摘要不符")
        cameras = self.rig.cameras
        self.identity.update(camera_ids=list(cameras), rig_hash=self.rig.rig_hash)
        self.fov = {k: math.degrees(2 * math.atan(v["width"] / (2 * v["K"][0][0]))) for k, v in cameras.items()}
        self.body = _body(paths, self.model)
        if self.sketch:
            self.data = self.body

    def snapshot_binding(self):
        """Record only a local template name or a digest, never an asset or telemetry path."""
        return {"scene_key": self.name if self.name in {p.stem for p in SCENES.glob("*.yaml")} else "",
                "model": self.aircraft, "rig_hash": self.rig.rig_hash,
                "camera_ids": self.identity["camera_ids"], "layout_hash": self.identity["layout_hash"]}

    def check_binding(self, binding):
        """A replay must not silently put telemetry in a different building or assembly."""
        if binding.get("layout_hash", self.identity["layout_hash"]) != self.identity["layout_hash"]:
            raise ValueError("快照场地摘要不符，请在相对场景菜单选择录制时的同版布局")
        if (binding.get("rig_hash", self.rig.rig_hash) != self.rig.rig_hash
                or binding.get("camera_ids", list(self.rig.cameras)) != list(self.rig.cameras)):
            raise ValueError("快照与本机机体或装配摘要不符，请核对机型与相机版本")

    def optical(self, pose, joints):
        """Use the same FCU centre, joint angles and optical axes as the research renderer."""
        lenses = []
        for key, mount in self.rig.body_poses(joints).items():
            rotation, offset = camera_transform(pose, mount)
            matrix = [list(r) + [t] for r, t in zip(rotation, offset)] + [[0, 0, 0, 1]]
            lenses.append({"camera_id": key, "T_world_camera": matrix, "fov_deg": self.fov[key]})
        return lenses


def snapshot_settings(binding, scene, model):
    """Recover built-ins by allowlist. A private layout must be supplied by the user."""
    from ..layout import layout_catalog, layout_hash, load_layout

    digest = binding.get("layout_hash")
    if digest in ("legacy-jiande-v1", "legacy-fuyang-v1"):
        scene = "strawberry_" + digest.split("-")[1]
    elif key := binding.get("scene_key"):
        if key not in {p.stem for p in SCENES.glob("*.yaml")}:
            raise ValueError("未识别的内置场景名称")
        scene = SCENES / f"{key}.yaml"
    elif digest:
        for entry in layout_catalog():
            if entry.path and entry.path.is_file() and layout_hash(load_layout(entry.path)) == digest:
                scene = entry.path
                break
    if "model" in binding:
        model = binding["model"]
        if model not in ("", "01", "02", "03", "04"):
            raise ValueError("快照机型无效")
    elif not model and "rig_hash" in binding:
        # Early snapshots did not distinguish the 02 schematic from 01.
        model = next((k for k in ("03", "04") if CameraRig(k).rig_hash == binding["rig_hash"]), "")
    return scene, model, binding.get("camera_ids", "all")
