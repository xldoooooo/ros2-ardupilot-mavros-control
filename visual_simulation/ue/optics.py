"""Score original UE/EGL camera captures against their replay source.

Decode full frames and solve poses from the configured map first. Only the
offline scorer sees physical poses, exposure transforms and print locations.
"""

import argparse
import json
import sys
from pathlib import Path

import cv2 as cv
import numpy as np

from ..camera import Renderer, camera_transform
from ..field.survey import markers
from ..inspection_media.gimbal import PlateReader
from ..inspection_plan import in_frame, pixels, plate_corners
from ..layout import aisle_specs
from ..metrics import stats
from ..recording import write_json
from ..scene import load_scene, tag_corners
from .bridge import world_geometry
from .multicam import legacy_layout
from .optics_capture import capture_index, decode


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


def _tag_labels(renderer, state):
    """Use the actual exposure transform, including physical installation errors."""
    rotation, position = camera_transform(state["pose"], np.eye(4))
    optical = state["T_world_camera"]
    mount = np.eye(4)
    mount[:3, :3] = rotation.T @ optical[:3, :3]
    mount[:3, 3] = rotation.T @ (optical[:3, 3] - position)
    renderer.camera["T_fcu_camera"] = mount
    labels = renderer.annotations(state["pose"], t=state["t"])["tags"]
    return labels, rotation, position


def _score(observed, labels, rotation, position):
    """Use physical print order without fitting a corner permutation to the truth."""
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
    return rows


class _Plates:
    """Score the two facing racks of the current aisle, independent of planned camera IDs."""

    def __init__(self, world):
        targets = world["targets"]
        # The reader only knows the inventory of print IDs, never positions or planned cameras.
        self.reader = PlateReader([{"id": target["id"]} for target in targets])
        self.aisles = {a["id"]: a for a in aisle_specs(world["layout"])} if world.get("layout") else {}
        self.targets = [(t, plate_corners({"normal_y": -1, **t})) for t in targets]

    def observe(self, image):
        """Match digits on the full image, downsampled as in the checkpoint reader."""
        return self.reader.visible(cv.resize(image, None, fx=.5, fy=.5, interpolation=cv.INTER_AREA), scale=2)

    def project(self, lens, matrix):
        """Project the outward face and the white digit panel, not the mounting centre."""
        eye_y = matrix[1, 3]
        labels = []
        for target, xyz in self.targets:
            if (eye_y - xyz[0, 1]) * target.get("normal_y", -1) <= 0:
                continue
            aisle = self.aisles.get(target.get("aisle_id"))
            if aisle and abs(eye_y - aisle["center_y_m"]) > aisle["width_m"] / 2:
                continue  # Farther aisles are separated by intervening racks.
            xy = pixels(lens, matrix, xyz)
            if (not np.isfinite(xy).all() or (xy.max(axis=0) < 0).any()
                    or (xy.min(axis=0) >= [lens["width"], lens["height"]]).any()):
                continue
            row = {k: target[k] for k in ("id", "aisle_id", "level", "face", "photo_no") if k in target}
            # Even subpixel grazing views stay in the geometric denominator.
            widths = np.linalg.norm(xy[[0, 3]] - xy[[1, 2]], axis=1)
            row.update(in_frame=in_frame(lens, xy), corners_px=xy.tolist(), face_width_px=float(widths.mean()))
            # PlateReader reports the mean corners of the white panel, below the blue header.
            uv = np.array([[12, 84], [338, 84], [338, 283], [12, 283]]) / [350, 300]
            panel = xyz[0] + uv @ (xyz[[1, 3]] - xyz[0])
            row["expected_px"] = pixels(lens, matrix, panel).mean(axis=0).tolist()
            row["face_center_px"] = pixels(lens, matrix, xyz.mean(axis=0, keepdims=True))[0].tolist()
            labels.append(row)
        return labels


def _plate_score(observed, labels):
    rows = []
    for label in labels:
        key = label["id"]
        row = dict(label, detected=key in observed)
        if row["detected"]:
            row["measured_px"] = observed[key]
            row["panel_error_px"] = float(np.linalg.norm(np.subtract(observed[key], row["expected_px"])))
        rows.append(row)
    return rows


def _summary(rows, subject):
    """Count missed prints, occlusions and absent exposures in the same denominator."""
    missing = [r["frame"] for r in rows if "missing" in r["source"]]
    result = {"frames": len(rows) - len(missing), "expected": len(rows), "missing": missing, "rows": rows,
              "delivery_rate": (len(rows) - len(missing)) / len(rows) if rows else None}
    for key in ("mean_gray", "detail_rms_gray", "detail_change_rms_gray", "frame_change_rms_gray"):
        if any(key in r for r in rows):
            result[key] = stats(r.get(key) for r in rows)
    if not subject:
        return result
    labels = [tag for row in rows for tag in row[subject]]
    full = [tag for tag in labels if tag["in_frame"]]
    hits = [tag for tag in full if tag["detected"]]
    expected_ids = {tag["id"] for tag in full}
    observed_ids = {tag["id"] for tag in hits}
    result.update(full=len(full), partial=len(labels) - len(full), detected=len(hits),
                  detection_rate=len(hits) / len(full) if full else None,
                  unexpected_ids=sum(len(row["unexpected_ids"]) for row in rows),
                  expected_ids=sorted(expected_ids), detected_ids=sorted(observed_ids),
                  id_coverage=len(observed_ids) / len(expected_ids) if expected_ids else None)
    if subject == "tags":
        result.update(box_occluded=sum(tag["box_occlusion"] > 0 for tag in full),
                      unconfigured_ids=sum(len(row.get("unconfigured_ids", [])) for row in rows),
                      corner_error_px=stats(x for tag in full for x in tag.get("corner_error_px", [])),
                      position_error_mm=stats(tag.get("position_error_mm") for tag in full),
                      rotation_error_deg=stats(tag.get("rotation_error_deg") for tag in full))
    else:
        result["panel_error_px"] = stats(tag.get("panel_error_px") for tag in full)
        result["missed_face_width_px"] = stats(tag["face_width_px"] for tag in full if not tag["detected"])
        result["read_face_width_px"] = stats(tag["face_width_px"] for tag in hits)
    return result


def _history(previous, current, reconstructed):
    """Project reconstruction error onto the previous frame's change, ignoring DC bias."""
    change = previous.astype(np.float32) - current
    residual = reconstructed.astype(np.float32) - current
    change -= change.mean()
    residual -= residual.mean()
    power = np.mean(change * change, dtype=float)
    fraction = float(np.mean(residual * change, dtype=float) / power) if power else None
    return {"change_rms_gray": float(np.sqrt(power)), "history_fraction": fraction}


def _adjacent(first, last, step):
    if last is None or first["t"] <= last["t"]:
        return False
    if "seq" in first and "seq" in last:
        return first["seq"] == last["seq"] + 1
    return first["frame"] == last["frame"] + step


def _detail(image, row, previous):
    """Measure high-frequency signal and temporal changes on unscaled 8-bit pixels."""
    # Diagonal Haar detail rejects DC and linear gradients. Texture contributes too.
    h, w = image.shape
    if min(w, h) < 2:
        return None
    gray = image[:h - h % 2, :w - w % 2].astype(np.float32)
    detail = (gray[::2, ::2] - gray[::2, 1::2] - gray[1::2, ::2] + gray[1::2, 1::2]) * .5
    row["detail_rms_gray"] = float(cv.norm(detail) / np.sqrt(detail.size))
    if previous:
        old, high = previous
        row["frame_change_rms_gray"] = float(cv.norm(image, old) / np.sqrt(image.size))
        row["detail_change_rms_gray"] = float(cv.norm(detail, high) / np.sqrt(detail.size))
    return image, detail


def _compare(first, other, current, image, previous, last, step):
    """Compare equal source exposures. Never bridge a missing frame or a time jump."""
    row = {"frame": first["frame"], "t": first["t"], "mae_gray": cv.mean(cv.absdiff(current, image))[0]}
    if "ids" in first:
        row["shared_ids"] = sorted(set(first["ids"]) & set(other["ids"]))
        row["different_ids"] = sorted(set(first["ids"]) ^ set(other["ids"]))
        for kind in ("tags", "plates"):
            native = {r["id"]: r for r in first.get(kind, []) if r["in_frame"] and r["detected"]}
            for item in other.get(kind, []):
                if item["in_frame"] and item["detected"] and item["id"] in native:
                    ref = native[item["id"]]
                    delta = np.subtract(ref["measured_px"], item["measured_px"])
                    row.setdefault("matched", []).append({
                        "id": item["id"], "delta_px": np.linalg.norm(np.atleast_2d(delta), axis=1).tolist(),
                    })
    if _adjacent(first, last, step):
        row.update(dt_s=first["t"] - last["t"], **_history(previous, current, image))
    return row


def _camera(lens, states, records, scene, step, decoded):
    """Read each exposure once per mode. The algorithm never gets a projected ROI."""
    name = lens["camera_id"]
    subject = {"navigation": "tags", "inspection": "plates"}.get(lens["role"])
    if subject == "tags":
        renderer = Renderer(scene, dict(lens["physical"], K=lens["K"], D=lens["D"]))
        configured = {tag["id"]: tag for tag in scene.get("configured_tags", scene["tags"])}
    if subject == "plates":
        plates = _Plates(scene["world"])
    rows = {mode: [] for mode in records}
    comparisons = {mode: [] for mode in records if mode != "native"}
    previous, last, detail = None, None, {}
    for frame, state in states.items():
        images, observations = {}, {}
        for mode, archive in records.items():
            image, trace = decode(archive.get((name, frame)), lens, frame, decoded / mode if decoded else None)
            row = {"frame": frame, "t": state["t"], "source": trace,
                   "T_world_camera": state["T_world_camera"].tolist(),
                   **{k: state[k] for k in ("seq", "exposure_ns", "phase") if k in state}}
            rows[mode].append(row)
            images[mode] = image
            observations[mode] = {}
            if image is not None:
                row["mean_gray"] = cv.mean(image)[0]
                old = detail.get(mode) if _adjacent(row, last, step) else None
                detail[mode] = _detail(image, row, old)
                if subject == "tags":
                    observations[mode] = _observations(image, configured, lens["algorithm"])
                if subject == "plates":
                    observations[mode] = plates.observe(image)
            else:
                detail.pop(mode, None)
        if subject:
            truth = _tag_labels(renderer, state) if subject == "tags" else (plates.project(lens, state["T_world_camera"]),)
            physical_ids = {label["id"] for label in truth[0]}
            for mode, found in observations.items():
                labels = _score(found, *truth) if subject == "tags" else _plate_score(found, *truth)
                row = rows[mode][-1]
                row.update(ids=sorted(found), unexpected_ids=sorted(found.keys() - physical_ids))
                if subject == "tags":
                    row["unconfigured_ids"] = sorted(found.keys() - configured.keys())
                row[subject] = labels
        current = images["native"]
        for mode, paired in comparisons.items():
            if current is not None and images[mode] is not None:
                prev = last if previous is not None and "missing" not in rows[mode][-2]["source"] else None
                paired.append(_compare(rows["native"][-1], rows[mode][-1], current, images[mode], previous, prev, step))
        previous, last = current, rows["native"][-1]

    result = {mode: _summary(data, subject) for mode, data in rows.items()}
    for mode, data in rows.items():
        phases = dict.fromkeys(r["phase"] for r in data if "phase" in r)
        if phases:
            for phase in phases:
                metrics = _summary([r for r in data if r.get("phase") == phase], subject)
                metrics.pop("rows")
                phases[phase] = metrics
            result[mode]["phases"] = phases
    for mode, paired in comparisons.items():
        first, other = set(result["native"]["missing"]), set(result[mode]["missing"])
        result["paired" if mode == "reconstructed" else "paired_egl"] = {
            "frames": len(paired), "native_only": sorted(other - first), f"{mode}_only": sorted(first - other),
            "both_missing": sorted(first & other), "mae_gray": stats(row["mae_gray"] for row in paired),
            "history_fraction": stats(row.get("history_fraction") for row in paired),
            "matched_delta_px": stats(x for row in paired for m in row.get("matched", []) for x in m["delta_px"]),
            "id_disagreements": sum(bool(row.get("different_ids")) for row in paired), "rows": paired,
        }
    return result


def evaluate(samples, native, reconstructed=None, *, farm="fuyang", step=1, camera_rig=None,
             sensors="all", layout=None, egl=None, decoded=None, start=0, count=None, stride=1):
    """Measure sparse captures or scheduled replays without UE, Qt, GPU or ROS."""
    if step < 1:
        raise ValueError("相邻抓帧的源帧号差应为正整数")
    folders = {"native": Path(native)}
    if reconstructed is not None:
        folders["reconstructed"] = Path(reconstructed)
    if egl is not None:
        folders["egl"] = Path(egl)
    scene = load_scene(layout or f"strawberry_{farm}")
    farm = scene["world"]["crop"]["site"]
    cameras, states, records, result = capture_index(
        Path(samples), folders, camera_rig, sensors, scene.get("layout_hash", legacy_layout(farm)),
        farm, start, count, stride, geometry=world_geometry(scene["world"]) if "layout" in scene["world"] else None,
    )
    result.update(farm=farm, step=step, opencv=cv.__version__, calibration={})
    if decoded:
        decoded = Path(decoded)
        decoded.mkdir(parents=True, exist_ok=False)
        for mode in folders:
            (decoded / mode).mkdir()
    for name, lens in cameras.items():
        result["calibration"][name] = {k: lens[k] for k in ("width", "height", "K", "D", "output_mode",
                                                             "role", "algorithm", "physical", "fps")}
        result[name] = _camera(lens, states[name], records, scene, step, decoded)
    if decoded:
        with (decoded / "manifest.jsonl").open("x", encoding="utf-8") as log:
            for name in cameras:
                for mode, folder in folders.items():
                    for row in result[name][mode]["rows"]:
                        entry = dict(row["source"], mode=mode, archive=folder.name,
                                     camera_id=name, frame=row["frame"])
                        print(json.dumps(entry, ensure_ascii=False), file=log)
    return result


def main():
    """Print the complete score or save per-frame evidence and print a summary."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path, help="源状态 JSONL 或含位姿和光心矩阵的 delivery.jsonl")
    parser.add_argument("native", type=Path, help="原生抓帧目录")
    parser.add_argument("--reconstructed", type=Path, help="同次回放同机位的重建抓帧目录")
    parser.add_argument("--egl", type=Path, help="同源 EGL 交付目录")
    parser.add_argument("--camera-rig", help="01、03、04 或装配文件，默认读原片目录的 camera_rig.json")
    parser.add_argument("--sensors", default="all", help="全部启用镜头 all 或逗号分隔的相机 ID")
    parser.add_argument("--layout", type=Path, help="多廊布局 JSON")
    parser.add_argument("--farm", choices=("fuyang", "jiande"), default="fuyang", help="旧单廊场景")
    parser.add_argument("--step", type=int, default=1, help="无曝光序号时，相邻曝光对应的源帧号差")
    parser.add_argument("--start", type=int, default=0, help="从第几行源状态开始曝光，从 0 计")
    parser.add_argument("--count", type=int, help="按采集脚本选择的源状态数，包含未曝光的状态")
    parser.add_argument("--stride", type=int, default=1, help="选择源状态的行间隔")
    parser.add_argument("--decoded", type=Path, help="另存无损 PNG 及原图来源清单，提供新目录")
    parser.add_argument("--output", type=Path, help="保存含逐帧明细的 JSON，终端仅显示摘要")
    args = vars(parser.parse_args())
    output = args.pop("output")
    cv.setNumThreads(1)
    try:
        result = evaluate(**args)
        if output:
            write_json(output, result)
    except (ValueError, KeyError, TypeError, OSError, cv.error) as error:
        parser.error(f"无法核验抓帧  {error}")
    for name, calibration in result["calibration"].items():
        for mode, metrics in result[name].items():
            if output:
                metrics.pop("rows", None)
            if metrics.get("missing"):
                print(f"{mode} {name} 缺少 {len(metrics['missing'])} 张原片，已计入分母", file=sys.stderr)
            if metrics.get("full") == 0:
                print(f"{mode} {name} 无完整入镜的标记，检出率和误差无样本", file=sys.stderr)
            elif metrics.get("detected") == 0:
                print(f"{mode} {name} 未检出完整标记，误差无样本", file=sys.stderr)
            if mode.startswith("paired") and metrics["history_fraction"] is None:
                print(f"{name} 缺少连续且有变化的配对原图，无法估计残影", file=sys.stderr)
        if output:
            calibration.pop("physical")
            calibration.pop("algorithm")
    print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
