"""Render calibrated viewpoints without a display and check the actual pixels."""

import argparse
import os
import time
from pathlib import Path

import cv2
import numpy as np

from ..camera import Renderer, image_camera, load_camera, scene_camera
from ..metrics import stats
from ..recording import write_json
from . import Factory


def _marker(image, expected):
    """Check the physical ID and nearest projected corners independently of winding."""
    family = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    # The default square extractor can group the white paper edge with the black code.
    params = (cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create")
              else cv2.aruco.DetectorParameters())
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    corners, ids, _ = cv2.aruco.detectMarkers(image, family, parameters=params)
    if ids is None or expected["id"] not in ids:
        raise ValueError("EGL 成像未检出目标 AprilTag")
    observed = corners[list(ids.ravel()).index(expected["id"])].reshape(4, 2)
    delta = np.linalg.norm(observed[:, None, :] - np.asarray(expected["corners"]), axis=2)
    # Print orientation is fixed by the tag family and the ground projection.
    if not np.array_equal(delta.argmin(axis=1), [2, 3, 0, 1]):
        raise ValueError("EGL 实测 Tag 角点顺序或朝向不一致")
    return {"id": expected["id"], "nearest_corner_max_px": float(delta.min(axis=1).max()),
            "ordered_corner_px": delta[np.arange(4), [2, 3, 0, 1]].tolist()}


def bench(scene, destination, index, count, alignment=False):
    """Time each full sensor exposure and the paired loop with synchronous readback."""
    if os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"):
        raise ValueError("离屏验收须移除 DISPLAY 与 WAYLAND_DISPLAY")
    if count < 2:
        raise ValueError("至少需要两个运动样本")
    destination.mkdir(parents=True, exist_ok=False)
    cv2.setNumThreads(1)
    world = Factory(scene, index)
    lens = image_camera(scene_camera(world.scene, load_camera()), {"rectify": True, "residual_px": 0})
    optics = Renderer(world.scene, lens)
    goal = world.scene["waypoints"][0]
    start = [goal[k] for k in ("x", "y", "z")] + [0., 0., 0.]
    checks = []
    for i, (yaw, dz) in enumerate(((0, 0), (np.pi / 2, 0), (0, 1.0))):
        pose = start.copy()
        pose[2] += dz
        pose[5] = yaw
        frame = world.capture("down", pose)[0]
        expected = next(r for r in optics.annotations(pose)["tags"] if r["id"] == goal["tag_id"])
        checks.append(dict(pose=pose, **_marker(frame, expected)))
        cv2.imwrite(str(destination / f"tag-{i}.png"), frame)
    first, end, totals, images = {}, {}, {}, {}
    for name in world.lenses:
        first[name] = world.capture(name, start)[0]
        totals[name] = {key: [] for key in ("draw", "read", "jpeg", "total")}
    begin = time.perf_counter()
    for i in range(count):
        pose = start.copy()
        pose[0] += (i+1) / count
        for name, durations in totals.items():
            before = time.perf_counter()
            frame, draw, read = world.capture(name, pose, i/30)
            raw = time.perf_counter()
            ok, packet = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not ok or not packet.size:
                raise RuntimeError("JPEG 编码失败")
            after = time.perf_counter()
            durations["draw"].append(draw)
            durations["read"].append(read)
            durations["jpeg"].append((after - raw) * 1000)
            durations["total"].append((after - before) * 1000)
            end[name] = frame
    elapsed = time.perf_counter() - begin
    for name, durations in totals.items():
        before, after = first[name], end[name]
        _, _, width, height = world.lenses[name]
        if any(a.shape != (height, width, 3) or not np.ptp(a, axis=(0, 1)).any() for a in (before, after)):
            raise ValueError(f"{name} 传感器尺寸不符或出现纯色帧")
        if np.array_equal(before, after):
            raise ValueError(f"{name} 没有随姿态变化")
        images[name] = {"size": [width, height], "motion_mean_abs": float(cv2.absdiff(before, after).mean()),
                            "ms": {k: stats(v) for k, v in durations.items()}}
        cv2.imwrite(str(destination / f"{name}.png"), before)
        cv2.imwrite(str(destination / f"{name}-moved.png"), after)
    result = {"scene": world.scene["name"], "renderer": world.renderer, "pairs": count, "wall_s": elapsed,
                  "paired_hz": count / elapsed, "tag_checks": checks, "sensors": images}
    if alignment:
        from .alignment import verify_alignment

        result["alignment"] = verify_alignment(world, start, destination)
    write_json(destination / "bench.json", result)
    print(f"{world.renderer} · {count} 对图像 · {result['paired_hz']:.2f} 对/秒 · {destination}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene")
    parser.add_argument("--mesh-version", type=int, help="多廊 L1 布局的原生几何版本，分卷回放默认沿用实录")
    parser.add_argument("--device", type=int, default=0)
    parser.add_argument("--count", type=int, help="双路命令为图像对数，多实例为源状态行数")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--alignment", action="store_true", help="核对首点同姿态的遮挡、配准点云和机体净空")
    parser.add_argument("--camera-rig", help="版本 1 装配文件或预设名，默认使用旧双路")
    parser.add_argument("--sensors", help="all 或用逗号分隔的实例 ID")
    parser.add_argument("--start", type=int, default=0, help="第一个源状态行号，从 0 开始")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--replay", type=Path, help="UE 同名 jsonl/bin 记录的 jsonl，或 ue.record 导出的目录")
    source.add_argument("--checkpoints", action="store_true", help="对各计划拍照和校准位姿独立静态成像")
    args = parser.parse_args()
    if args.start < 0 or (args.count is not None and args.count < 1):
        parser.error("起始行须非负，计数须为正")
    if args.camera_rig:
        if args.alignment or (args.checkpoints and (args.start or args.count)):
            parser.error("多实例不支持 --alignment，--checkpoints 必须核对完整计划")
        from .rig_bench import run

        run(args, _marker)
    else:
        if args.sensors or args.start or args.replay or args.checkpoints or args.mesh_version is not None:
            parser.error("此模式需要 --camera-rig，不能退回旧双路")
        bench(args.scene or "factory", args.output, args.device, args.count or 120, args.alignment)
