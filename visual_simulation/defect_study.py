"""Paired defect exposures and a short, repeatable line/Tag SITL campaign.

Only the scorer sees poses and masks. Vision uses original JPEGs and the
algorithm camera plus the independent Tag table.
"""

import argparse
import copy
import hashlib
from pathlib import Path

import cv2
import numpy as np
import yaml

from .camera import Renderer, camera_transform, image_camera, load_camera, scene_camera
from .defects import KINDS, preset, tape_length
from .metrics import stats
from .recording import revision, write_json
from .scene import line_paths, load_scene, save_scene
from .search.plan import case

# Freeze the same route, acquisition and fault-free controls before changing paint.
TAG = {"id": 1, "x": 4.0, "y": 0.0, "size": 0.15}
ROUTE = [{"x": x, "y": 0.0, "z": 1.25, **({"tag_id": 1} if x == 4 else {})} for x in (0.0, 4.0, 5.4)]
LINES = [{"start": [x, 0.0], "end": [end, 0.0], "width": 0.015} for x, end in ((0.2, 3.8), (4.2, 5.4))]
VIDEO = {"fps": 30, "rectify": True, "residual_px": 0}
CASES = ("clean", "line-light", "line-heavy", "tag-light", "tag-heavy", "both-light", "both-heavy", "restored")


def _edit(scene, name, seed, line=0, tag=0, kinds=KINDS):
    """Keep locations, IDs and the service configuration invariant across the main set."""
    edited = copy.deepcopy(scene)
    if name == "restored":
        edited = _edit(scene, "both-heavy", seed, line, tag, kinds)
    for target, item in (("line", edited["lines"][line]), ("tag", edited["tags"][tag])):
        if name.startswith((target + "-", "both-")):
            length = tape_length(item, scene) if target == "line" else None
            item["defects"] = preset(target, name.endswith("-heavy"), seed, kinds, length_m=length)
        else:
            item.pop("defects", None)
    if name == "wrong-id":
        edited["tags"][tag]["id"] = 2
    return edited


def plan(seed=42, names=CASES):
    """Generate ordinary batch input. A protected stop must retain its specific reason."""
    data = {"waypoints": ROUTE, "lines": LINES, "tags": [TAG], "configured_tags": [TAG.copy()]}
    rows = []
    for name in names:
        failed = name in ("both-heavy", "tag-heavy", "wrong-id")
        row = case(
            name,
            0.0,
            points=ROUTE,
            lines=LINES,
            tags=[TAG],
            strategy="line",
            error="可用净空或搜索范围耗尽" if failed else None,
            video=VIDEO,
            shared_camera=True,
            shared_recording=True,
            odin={"drift_m": [0, 0.004, 0]},
        )
        row["replace"] = _edit(data, name, seed)
        if not failed:
            row["check"].update(seen=[1], landed=True)
        if name == "line-heavy":
            row["check"]["line_reacquired"] = True
        rows.append(row)
    return {"defaults": {"mode": "sitl", "scene": "standard", "seed": seed}, "cases": rows}


def _poses(scene, lens, line, tag, line_u):
    """Use identical pose samples including opposite attitudes for every print variant."""
    path = line_paths(scene)[line]
    distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    if not 0 <= line_u <= 1:
        raise ValueError("线的采样位置应在 0～1 之间")
    u = line_u * distance[-1]
    point = np.array([np.interp(u, distance, axis) for axis in path.T])
    direction = np.diff(path, axis=0)[max(0, np.searchsorted(distance, u) - 1)]
    marker = scene["tags"][tag]
    for target, center, yaw in (
        ("line", point, np.arctan2(*direction[::-1])),
        ("tag", [marker["x"], marker["y"]], np.radians(marker.get("yaw_deg", 0))),
    ):
        for n in (-2, -1, 0, 1, 2):
            pose = np.array([0.0, 0.0, scene["ground_z"] + ROUTE[0]["z"], 0.013 * n, -0.017 * n, yaw + 0.03 * n])
            _, origin = camera_transform(pose, lens["T_fcu_camera"])
            pose[:2] = center - origin[:2] + np.array([0.03 * n, 0.015 * n])
            yield target, pose.tolist()


class _Detector:
    """Run the existing detector implementations. No truth in either detector call."""

    def __init__(self, lens, configured, ground_z):
        from correction_service.config import DetectionSettings, Intrinsics, TagPose
        from correction_service.detector import AprilTagDetector

        from line_follow.config import load_settings
        from line_follow.detector import Detector

        from .sitl.isolation import workspace

        root = workspace() / "config/aircraft"
        general = yaml.safe_load((root / "uav002/correction/general_settings.yaml").read_text())
        detection = DetectionSettings(**dict(general["detection"], image_scale=1.0, roi_enabled=True))
        k = np.asarray(lens["K"])
        self.mount = np.asarray(lens["T_fcu_camera"])
        self.tags = {
            t["id"]: TagPose(
                t["id"], t["x"], t["y"], t.get("z", ground_z), np.radians(t.get("yaw_deg", 0)), t["size"]
            )
            for t in configured
        }
        self.detector = AprilTagDetector(
            Intrinsics(lens["width"], lens["height"], k, np.asarray(lens["D"]), None), detection
        )
        settings = load_settings(root / "simulation")
        self.line = Detector(settings.image_scale, settings.roi_enabled)

    def observe(self, jpeg, stamp):
        from correction_service.geometry import (
            configured_tag_from_standard,
            world_tag_transform,
        )

        gray = cv2.imdecode(np.frombuffer(jpeg, "u1"), cv2.IMREAD_GRAYSCALE)
        detection = self.line.detect(gray, stamp)
        # Each frame is a controlled, independent exposure without a preceding ROI.
        self.detector.reset()
        batch = self.detector.detect_compressed(jpeg, self.tags)
        observed = {}
        for item in batch.detections:
            camera_from_tag = item.camera_from_tag_standard @ configured_tag_from_standard()
            body = world_tag_transform(self.tags[item.tag_id]) @ np.linalg.inv(self.mount @ camera_from_tag)
            observed[item.tag_id] = (item.corners[[2, 3, 0, 1]], (body[:3, :3], body[:3, 3]))
        return gray, detection, batch.marker_ids, observed


def _line_error(segments, lines):
    """Separate true cross-track error from distance to the end of a broken line."""
    if not segments or not lines:
        return {"error_px": None, "lateral_error_px": None}
    pieces = np.array([[p, q] for line in lines for p, q in zip(line["pixels"], line["pixels"][1:])])
    starts, vectors = pieces[:, 0], pieces[:, 1] - pieces[:, 0]
    centers = np.asarray(segments).reshape(-1, 2, 2).mean(axis=1)
    delta = centers[:, None] - starts
    dot = (delta * vectors).sum(axis=2) / np.maximum(1e-12, (vectors**2).sum(axis=1))
    distances = np.linalg.norm(delta - np.clip(dot, 0, 1)[..., None] * vectors, axis=2)
    index = np.arange(len(centers)), distances.argmin(axis=1)
    lateral = np.linalg.norm(delta[index] - dot[index][:, None] * vectors[index[1]], axis=1)
    return {"error_px": float(distances[index].mean()), "lateral_error_px": float(lateral.mean())}


def _series(scene, seed, line, tag, changed):
    if changed:
        yield "reference", scene
        yield "changed", load_scene(changed)
        return
    yield "clean", _edit(scene, "clean", seed, line, tag)
    for name in CASES[1:-1]:
        if not name.startswith("both-"):
            for kind in KINDS:
                yield f"{name}-{kind}", _edit(scene, name, seed, line, tag, (kind,))
        yield name, _edit(scene, name, seed, line, tag)
    yield "restored", _edit(scene, "restored", seed, line, tag)


def _measure(renderer, detector, poses, output, seed, reference):
    """Archive unmodified JPEGs, then join measured geometry to physical labels."""
    from .ue.optics import _score, _summary

    results, strips, tags = [], [], []
    for frame, (target, pose) in enumerate(poses):
        t = frame / VIDEO["fps"]
        jpeg = renderer.jpeg(pose, seed=seed + frame, t=t)
        path = output / f"down_{frame:06d}.jpg"
        path.write_bytes(jpeg)
        gray, seen, ids, observations = detector.observe(jpeg, round(t * 1e9))
        labels = renderer.annotations(pose, t=t)
        tag_rows = _score(observations, labels["tags"], *camera_transform(pose, np.eye(4)))
        row = {"frame": frame, "t": t, "source": {"path": path.name}, "tags": tag_rows}
        row.update(
            pose=pose,
            target=target,
            mean_gray=cv2.mean(gray)[0],
            path=path.name,
            sha256=hashlib.sha256(jpeg).hexdigest(),
            ids=list(map(int, ids)),
        )
        if reference is None:
            row["changed_pixels"] = 0
            row["mae_gray"] = 0.0
        else:
            delta = cv2.absdiff(cv2.imread(str(reference / path.name), cv2.IMREAD_GRAYSCALE), gray)
            row.update(changed_pixels=cv2.countNonZero(delta), mae_gray=float(delta.mean()))
        for tag in row["tags"]:
            tag["detected"] = tag["id"] in row["ids"]
        row["unexpected_ids"] = sorted(set(row["ids"]) - {tag["id"] for tag in row["tags"]})
        row["unconfigured_ids"] = sorted(set(row["ids"]) - detector.tags.keys())
        if target == "line":
            lines = labels["lines"]
            row["line"] = dict(
                detected=bool(seen.valid),
                reason=seen.reason,
                segments=seen.segments,
                **_line_error(seen.segments, lines),
                visible_m=sum(item["length_m"] for item in lines),
            )
            strips.append(row["line"])
        else:
            tags.append(row)
        results.append(row)
    write_json(output / "frames.json", results)
    tag_summary = _summary(tags, "tags")
    tag_summary.pop("rows")
    line_summary = {
        "frames": len(strips),
        "detected": sum(item["detected"] for item in strips),
        "error_px": stats(item["error_px"] for item in strips),
        "lateral_error_px": stats(item["lateral_error_px"] for item in strips),
        "visible_m": sum(item["visible_m"] for item in strips),
    }
    tag_summary["visible_fraction"] = stats(
        1 - tag["box_occlusion"] for row in tags for tag in row["tags"] if tag["in_frame"]
    )
    return {
        "line": line_summary,
        "tags": tag_summary,
        "print_weight": renderer.ground.print_weight,
        "changed_pixels": stats(row["changed_pixels"] for row in results),
        "mae_gray": stats(row["mae_gray"] for row in results),
        "unexpected_ids_all_frames": sum(len(row["unexpected_ids"]) for row in results),
        "unconfigured_ids_all_frames": sum(len(row["unconfigured_ids"]) for row in results),
        "jpeg_sha256": [row["sha256"] for row in results],
    }


def samples(output, seed=42, scene=None, changed=None, line_id=None, tag_id=None, backend="opencv", line_u=0.55):
    """Measure clean/light/heavy/restored runs or an exact pair of user-supplied layouts."""
    scene = load_scene(scene) if scene else load_scene(load_scene("standard") | plan(seed)["cases"][0]["replace"])
    line = next(
        (i for i, obj in enumerate(scene["lines"]) if line_id is None or str(obj.get("id", i)) == line_id), None
    )
    tag = next((i for i, obj in enumerate(scene["tags"]) if tag_id is None or obj["id"] == tag_id), None)
    if line is None or tag is None:
        raise ValueError("请选择本场地存在的线和 Tag")
    if scene["tags"][tag].get("family", "tag36h11") != "tag36h11":
        raise ValueError("校准服务当前只支持 tag36h11")
    klass = Renderer
    if backend == "egl":
        from .egl import Downcam

        if not scene.get("world", {}).get("asset"):
            raise ValueError("EGL 需要已构建场景资产，请指定 --scene")
        klass = Downcam
    camera = image_camera(load_camera(), VIDEO)
    poses = list(_poses(scene, scene_camera(scene, camera), line, tag, line_u))
    output.mkdir(parents=True, exist_ok=False)
    write_json(
        output / "manifest.json",
        {
            "revision": revision(),
            "backend": backend,
            "seed": seed,
            "line_index": line,
            "line_u": line_u,
            "tag_id": scene["tags"][tag]["id"],
            "poses": poses,
            "camera": camera,
        },
    )
    summary, reference = {}, None
    for name, variant in _series(scene, seed, line, tag, changed):
        folder = output / name
        folder.mkdir()
        save_scene(variant, folder / "scene.json")
        detector = _Detector(camera, variant.get("configured_tags", variant["tags"]), variant["ground_z"])
        renderer = klass(variant, scene_camera(variant, camera))
        try:
            device = renderer.prepare()
            summary[name] = _measure(renderer, detector, poses, folder, seed, reference)
            if reference is None:
                reference = folder
            summary[name]["renderer"] = device or "OpenCV " + cv2.__version__
            clean = next(iter(summary.values()))
            length = clean["line"]["visible_m"]
            summary[name]["line"]["visible_ratio"] = (
                summary[name]["line"]["visible_m"] / length if length else None
            )
            summary[name]["same_as_reference"] = summary[name]["jpeg_sha256"] == clean["jpeg_sha256"]
        finally:
            if backend == "egl":
                renderer.close()
    write_json(output / "metrics.json", summary)
    return summary


def main():
    """Keep generation, fixed-pose measurement and flight scoring independently runnable."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    generate = commands.add_parser("plan", help="生成带正常及预期失败判据的 5.4 m SITL 批次")
    generate.add_argument("--only", choices=(*CASES, "wrong-id"), nargs="+", default=CASES)
    generate.add_argument("--seed", type=int, default=42)
    capture = commands.add_parser("samples", help="合成相同位姿的下视样本，使用原生巡线和 Tag 检测器")
    capture.add_argument("--output", required=True, type=Path)
    capture.add_argument("--seed", type=int, default=42)
    capture.add_argument("--scene", help="默认使用 5.4 m 批次的干净场景")
    capture.add_argument("--changed", help="逐帧比较另一份完整场景，保留两份原始布设")
    capture.add_argument("--line-id", help="线的 ID，无 ID 时使用从零开始的数组下标")
    capture.add_argument("--line-u", type=float, default=0.55, help="沿线取样位置，0 为起点，1 为终点")
    capture.add_argument("--tag-id", type=int)
    capture.add_argument("--backend", choices=("opencv", "egl"), default="opencv")
    evaluate = commands.add_parser("score", help="按归档曝光评分单航次或整个 SITL 批次")
    evaluate.add_argument("path", type=Path)
    evaluate.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.action == "plan":
        print(yaml.safe_dump(plan(args.seed, args.only), sort_keys=False, allow_unicode=True), end="")
        return
    try:
        if args.action == "samples":
            result = samples(
                args.output,
                args.seed,
                args.scene,
                args.changed,
                args.line_id,
                args.tag_id,
                args.backend,
                args.line_u,
            )
            print(f"{len(result)} 组，详见 {args.output / 'metrics.json'}")
        else:
            from .defect_score import score

            result = score(args.path)
            if args.output.exists():
                raise FileExistsError(f"评分输出已存在，请换用新文件 {args.output}")
            write_json(args.output, result)
            print(f"{len(result)} 航次，详见 {args.output}")
            if any("score_error" in row for row in result.values()):
                raise SystemExit(1)
    except ImportError as exc:
        parser.error(f"请先载入隔离仿真栈及 correction_service  {exc}")
    except (OSError, TypeError, ValueError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
