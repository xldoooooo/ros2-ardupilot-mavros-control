"""Offline two-stage builder. Project Python prepares assets, Blender exports the GLBs."""

import argparse
import json
import os
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from ..scene import load_scene, save_scene
from . import bounds, checked_asset, fixed_boxes, signature
from .textures import PALETTE, atlas, crop_palette, epoxy, floor

HERE = Path(__file__).resolve().parent


def _blender(executable, script, folder, payload):
    (folder / "job.json").write_text(json.dumps(payload))
    env = {k: v for k, v in os.environ.items() if k not in ("DISPLAY", "WAYLAND_DISPLAY", "PYTHONPATH")}
    subprocess.run(
        [
            executable,
            "-b",
            "--factory-startup",
            "--python-exit-code",
            "1",
            "--python",
            HERE / script,
            "--",
            folder / "job.json",
        ],
        check=True,
        env=env,
    )


def verify(world):
    """Every visual assembly must fit its matching metric collision proxy."""
    model = bounds(checked_asset(world, "hall"))
    origin = np.array(world.get("origin", [0, 0, 0]))
    for box in fixed_boxes(world):
        extent = np.array(box["center"]) + np.outer([-0.5, 0.5], box["size"])
        actual = model.pop(str(box["id"])) + origin
        if not np.allclose(extent, actual, rtol=0, atol=1e-5):
            raise ValueError(f"{box['id']} GLB 范围偏离标称碰撞体 {actual.tolist()}")
    if model:
        raise ValueError(f"多余网格 {list(model)}")
    hull = checked_asset(world, "aircraft")
    sections = bounds(hull)
    if "rotor1" in sections:
        from . import glb_header
        from .propeller import HEIGHT_M, MOTORS

        offsets = {n["name"]: n.get("translation", [0, 0, 0]) for n in glb_header(hull)["nodes"]}
        h = world["body"]["hub_xy_m"]
        for i, (sx, sy, _) in enumerate(MOTORS, 1):
            if not np.allclose(offsets[f"rotor{i}"], [sx*h, HEIGHT_M, -sy*h], atol=1e-6):
                raise ValueError(f"旋翼 {i} 轴心与机架不符")
        x, y, z = world["cameras"]["gimbal"]["offset"]
        if not np.allclose(offsets["gimbal"], [x, z, -y], atol=1e-6):
            raise ValueError("云台中心与标定不符")
    return sections


def build(source, target, blender):
    """Stage and validate the generated assets before replacing a scene's files."""
    scene = load_scene(source)
    world = scene["world"]
    if world.get("layout"):
        raise ValueError("多廊布局直接生成原生缓存，请用 visual_simulation.ue.export --layout 导出")
    if world.get("model") != "factory":
        raise ValueError("仅支持以 factory 为模板的场景")
    if target:
        target.mkdir(parents=True, exist_ok=False)
        world["asset"] = str((target / "hall.glb").resolve())
        scene["background"]["texture"] = str((target / "slab.jpg").resolve())
    hall = Path(world["asset"])
    if hall.name != "hall.glb" or Path(scene["background"]["texture"]) != hall.with_name("slab.jpg"):
        raise ValueError("请使用同一目录下的 hall.glb 与 slab.jpg")
    hall.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=hall.parent) as folder:
        tmp = Path(folder)
        boxes = fixed_boxes(world)
        crop = world.get("crop")
        palette = crop_palette() if crop else PALETTE
        job = {
            "world": dict(world, boxes=boxes),
            "tiles": {key: i for i, key in enumerate(palette)},
            "hall": signature(world, "hall"),
            "aircraft": signature(world, "aircraft"),
        }
        sheet = atlas(palette)
        mini = cv2.resize(sheet, (1024, 1024), interpolation=cv2.INTER_AREA)
        area = scene["background"]["bounds"]
        ground = epoxy(area, crop) if crop else floor(area, boxes)
        for name, image in (("atlas", sheet), ("hull", mini), ("slab", ground)):
            if not cv2.imwrite(
                str(tmp / f"{name}.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, 84 if name == "slab" else 90]
            ):
                raise OSError(f"无法写入纹理 {name}")
        _blender(blender, "blender.py", tmp, job)
        airframe = verify(dict(world, asset=str(tmp / "hall.glb")))
        for item in ("hall.glb", "aircraft.glb", "slab.jpg"):
            (tmp / item).replace(hall.with_name(item))
    if target:
        save_scene(scene, target / "factory.yaml")
    print(f"{len(boxes)} 个静态网格已核验，机体包围盒 FLU (m) {airframe['airframe'].round(4).tolist()}")


def preview(source, path, blender):
    """Render the existing models offline, including the actual floor and target artwork."""
    from ..ground import Ground
    from ..inspection_media.gimbal import _plate

    scene = load_scene(source)
    verify(scene["world"])
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as folder:
        tmp = Path(folder)
        area = scene["background"]["bounds"]
        size = np.ceil((np.array(area[2:]) - area[:2]) * 160).astype(int)
        cv2.imwrite(str(tmp / "floor.png"), Ground(scene).map_image(area, *size))
        for i, target in enumerate(scene["world"]["targets"]):
            cv2.imwrite(str(tmp / f"target{i}.png"), _plate(target["id"]))
        _blender(blender, "preview.py", tmp, {"scene": scene, "path": str(path.resolve())})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="factory")
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--output", type=Path, help="生成独立 YAML 和模型的新目录。省略时更新场景旁的资产。")
    output.add_argument("--preview", type=Path, help="直接导入现有 GLB，以 Cycles 输出离线预览 PNG。")
    parser.add_argument("--blender", default=shutil.which("blender") or HERE.parent / "local/blender/blender")
    args = parser.parse_args()
    if args.preview:
        preview(args.scene, args.preview, args.blender)
    else:
        build(args.scene, args.output, args.blender)


if __name__ == "__main__":
    main()
