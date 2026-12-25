"""Score full-resolution UE sensor captures against their replay source.

Decode the complete image and estimate pose from the configured map first.
Only the offline scorer sees the simulated pose and physical print layout.
"""

import argparse
import json
import sys
from pathlib import Path

import cv2 as cv
import numpy as np

from ..camera import Renderer, camera_transform, image_camera, load_camera, scene_camera
from ..field.survey import markers
from ..inspection_media.gimbal import HEIGHT, WIDTH
from ..metrics import stats
from ..recording import sha256, write_json
from ..scene import load_scene, tag_corners


def _fcu(corners, tag, calibration):
    """Invert the observed map-to-camera PnP transform and remove the FLU lever arm."""
    xyz = tag_corners(tag)
    origin = xyz.mean(axis=0)
    ok, rvec, tvec = cv.solvePnP(
        xyz - origin, corners.astype(float), np.array(calibration["K"]), np.array(calibration["D"])
    )
    if not ok or tvec[2, 0] <= 0 or not np.isfinite([rvec, tvec]).all():
        return None
    camera = cv.Rodrigues(rvec)[0].T
    mount = np.array(calibration["T_fcu_camera"])
    body = camera @ mount[:3, :3].T
    return body, origin - camera @ tvec[:, 0] - body @ mount[:3, 3]


def _observations(image, configured, calibration):
    """Keep all decoded IDs and solve only those on the configured map."""
    return {
        key: (xy, _fcu(xy, configured[key], calibration) if key in configured else None)
        for key, xy in markers(image).items()
    }


def _score(frame, state, observed, renderer):
    """Use the physical corner order without fitting a permutation to the truth."""
    pose = state["pose"]
    rotation, position = camera_transform(pose, np.eye(4))
    labels = renderer.annotations(pose, t=state["t"])["tags"]
    rows = []
    for label in labels:
        key = label["id"]
        row = {"id": key, "in_frame": label["in_frame"], "box_occlusion": label["occlusion"],
                   "detected": key in observed}
        rows.append(row)
        if not label["in_frame"]:
            continue
        row["expected_px"] = label["corners"]
        if key not in observed:
            continue
        points, estimate = observed[key]
        row["measured_px"] = points.tolist()
        row["corner_error_px"] = np.linalg.norm(points - label["corners"], axis=1).tolist()
        if estimate is not None:
            axes, center = estimate
            cosine = (np.trace(rotation.T @ axes) - 1) / 2
            row["rotation_error_deg"] = float(np.degrees(np.arccos(np.clip(cosine, -1, 1))))
            row["position_error_mm"] = float(np.linalg.norm(center - position) * 1000)
    return {"frame": frame, "t": state["t"], "ids": sorted(observed), "tags": rows,
                "unexpected_ids": sorted(observed.keys() - {label["id"] for label in labels})}


def _tag_summary(rows):
    """Keep occlusion risks and misses in the full-print denominator."""
    labels = [tag for row in rows for tag in row["tags"]]
    full = [tag for tag in labels if tag["in_frame"]]
    hits = sum(tag["detected"] for tag in full)
    return {
        "full": len(full), "partial": len(labels) - len(full), "box_occluded": sum(tag["box_occlusion"] > 0 for tag in full),
        "detected": hits, "detection_rate": hits / len(full) if full else None,
        "unexpected_ids": sum(len(row["unexpected_ids"]) for row in rows),
        "corner_error_px": stats(x for tag in full for x in tag.get("corner_error_px", [])),
        "position_error_mm": stats(tag.get("position_error_mm") for tag in full),
        "rotation_error_deg": stats(tag.get("rotation_error_deg") for tag in full),
        "rows": rows,
    }


def _history(previous, current, reconstructed):
    """Project reconstruction error onto the previous frame's change, ignoring DC bias."""
    change = previous.astype(np.float32) - current
    residual = reconstructed.astype(np.float32) - current
    change -= change.mean()
    residual -= residual.mean()
    power = np.mean(change * change, dtype=float)
    fraction = float(np.mean(residual * change, dtype=float) / power) if power else None
    return {"change_rms_gray": float(np.sqrt(power)), "history_fraction": fraction}


def _read(path, size):
    image = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
    if image is None or image.shape[::-1] != size:
        raise ValueError(f"{path} 需要可解码的 {size[0]}×{size[1]} 原图")
    return image


def _camera(name, size, folders, states, renderer, configured, calibration, step):
    """Join by exact source frame and break history on missing or noncausal pairs."""
    files = {
        mode: {int(p.stem.split("_")[1]): p for p in folder.glob(f"{name}_" + "[0-9]" * 6 + ".png")}
        for mode, folder in folders.items()
    }
    rows = {mode: [] for mode in folders}
    comparison = []
    last, previous = None, None
    for frame in sorted(set().union(*files.values())):
        if frame not in states:
            raise ValueError(f"{name} 帧 {frame} 缺少同号回放状态")
        state = states[frame]
        images = {mode: _read(paths[frame], size) for mode, paths in files.items() if frame in paths}
        if name == "down":
            for mode, image in images.items():
                observed = _observations(image, configured, calibration)
                rows[mode].append(_score(frame, state, observed, renderer))
        if len(images) == 2:
            current, rebuilt = images["native"], images["reconstructed"]
            row = {"frame": frame, "t": state["t"], "mae_gray": cv.mean(cv.absdiff(current, rebuilt))[0]}
            if last == frame - step and state["t"] > states[last]["t"]:
                row.update(dt_s=state["t"] - states[last]["t"], **_history(previous, current, rebuilt))
            comparison.append(row)
            last, previous = frame, current
    result = {}
    for mode, paths in files.items():
        result[mode] = {"frames": len(paths)}
        if name == "down":
            result[mode].update(_tag_summary(rows[mode]))
    if len(folders) == 2:
        result["paired"] = {
            "frames": len(comparison), "native_only": sorted(files["native"].keys() - files["reconstructed"].keys()),
            "reconstructed_only": sorted(files["reconstructed"].keys() - files["native"].keys()),
            "mae_gray": stats(row["mae_gray"] for row in comparison),
            "history_fraction": stats(row.get("history_fraction") for row in comparison),
            "rows": comparison,
        }
    return result


def evaluate(samples, native, reconstructed=None, *, farm="fuyang", step=1):
    """Measure sparse grabs or consecutive replays without importing UE, Qt or ROS."""
    if step < 1:
        raise ValueError("相邻抓帧的源帧号差应为正整数")
    folders = {"native": native}
    if reconstructed is not None:
        folders["reconstructed"] = reconstructed
    states = {}
    with samples.open(encoding="utf-8") as stream:
        for state in map(json.loads, stream):
            frame = state["frame"]
            if frame in states:
                raise ValueError(f"回放帧号重复 {frame}")
            states[frame] = {"t": state["t"], "pose": state["pose"]}
    scene = load_scene(f"strawberry_{farm}")
    calibration = image_camera(load_camera(), {"rectify": True, "residual_px": 0})
    renderer = Renderer(scene, scene_camera(scene, calibration))
    configured = {tag["id"]: tag for tag in scene["configured_tags"]}
    result = {"farm": farm, "source_sha256": sha256(samples), "step": step, "opencv": cv.__version__}
    sizes = {"down": (calibration["width"], calibration["height"]), "gimbal": (WIDTH, HEIGHT)}
    for name, size in sizes.items():
        result[name] = _camera(name, size, folders, states, renderer, configured, calibration, step)
    for mode, folder in folders.items():
        if not any(result[name][mode]["frames"] for name in sizes):
            raise ValueError(f"{folder} 缺少 down_000000.png 或 gimbal_000000.png 格式的原图")
    return result


def main():
    """Print the complete score or save its per-frame evidence and print a summary."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path, help="含 frame、t、pose 的 demo.jsonl 或 flight.jsonl")
    parser.add_argument("native", type=Path, help="原生抓帧目录")
    parser.add_argument("--reconstructed", type=Path, help="同次回放同机位的重建抓帧目录")
    parser.add_argument("--farm", choices=("fuyang", "jiande"), default="fuyang")
    parser.add_argument("--step", type=int, default=1, help="连续曝光对应的源帧号间隔")
    parser.add_argument("--output", type=Path, help="保存含逐帧明细的 JSON，终端仅显示摘要")
    args = parser.parse_args()
    try:
        result = evaluate(args.samples, args.native, args.reconstructed, farm=args.farm, step=args.step)
    except (ValueError, KeyError, OSError) as error:
        parser.error(f"无法核验抓帧  {error}")
    if args.output:
        write_json(args.output, result)
        for name in ("down", "gimbal"):
            for metrics in result[name].values():
                metrics.pop("rows", None)
    for mode, metrics in result["down"].items():
        if mode == "paired":
            continue
        if not metrics["full"]:
            print(f"{mode} 无完整入镜的下视 Tag，检出率和误差无样本", file=sys.stderr)
        elif not metrics["detected"]:
            print(f"{mode} 下视 Tag 全部漏检，角点和位姿误差无样本", file=sys.stderr)
    for name in ("down", "gimbal"):
        if args.reconstructed and result[name]["paired"]["history_fraction"] is None:
            print(f"{name} 缺少连续且有变化的配对原图，无法估计残影", file=sys.stderr)
    print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
