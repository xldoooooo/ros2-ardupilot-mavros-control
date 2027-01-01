"""Read-only optical comparison for recorded flights, optionally with offline UE redraws.
The combined preview is derived from indexed originals. It never replaces them.
"""

import argparse
import csv
import hashlib
import json
import math
import time
from collections import Counter
from contextlib import ExitStack
from itertools import chain, islice, pairwise
from pathlib import Path

import cv2 as cv
import numpy as np

from line_follow.detector import Detector

from ..camera import Renderer, camera_transform, load_camera
from ..camera_rig import CameraRig, ExposureClock
from ..defect_study import _line_error
from ..field.survey import markers
from ..inspection_media.volume_io import read_jpeg
from ..metrics import stats
from ..recording import SCHEMA, iter_streams, sha256, write_json
from ..replay import exposure_time_matches, recording_inputs
from ..scene import load_scene
from ..ue.optics import _plate_score, _Plates, _score
from ..ue.StrawberrySim.Source.storage_guard import LOCAL, reserve
from .registration import solve
from .video_sync import STEP_NS, fit_clock, nanoseconds, synchronize

# Direct image differences are separate from original-to-geometry residuals.
PAIR_METRICS = ("pair_tag_px", "pair_panel_px", "pair_lateral_px", "pair_angle_deg")


def _delivery(root, camera, rows, rig):
    """Attach native UE timings by identity. File order and arrival are not identities."""
    path = root / ("captures.csv" if rig else "delivery.csv")
    if not path.is_file():
        return
    indexed = {r["seq"]: r for r in rows}
    with path.open(encoding="utf-8-sig") as stream:
        for entry in csv.DictReader(stream):
            if entry.get("camera_id" if rig else "sensor") != camera:
                continue
            row = indexed.get(int(entry["seq" if rig else "frame"]))
            if row is None:
                continue
            if rig:
                ok = (entry["session_id"] == row["session_id"] and entry["rig_hash"] == rig.rig_hash
                      and int(entry["frame"]) == row["frame"]
                      and int(entry["exposure_ns"]) == row["scheduled_ns"])
            else:
                ok = abs(float(entry["t"]) - row["t"]) <= 1e-9
            if not ok or "ue" in row:
                row["ue"] = {"reason": "unverified_delivery"}
            else:
                row["ue"] = {k: float(v) for k, v in entry.items() if k.endswith(("_s", "_ms"))}


def _native(root, name, pose, start, count):
    """Single-camera timeline or frozen rig receipts with the actual sampled FDM stamp."""
    manifest = json.loads((root / "manifest.json").read_text())
    if manifest.get("schema") != SCHEMA or manifest.get("status") == "running":
        raise ValueError("需要已停止写入的同版记录")
    identity, snapshot = recording_inputs(root, manifest)
    config = manifest["experiment"]
    rig = CameraRig(snapshot, config.get("sensors", "all")) if snapshot else None
    poses, images, joints, truth = [], [], {}, {}
    if rig:
        from ..inspection_media.rig_video import frame_path

        if name not in rig.cameras:
            raise ValueError(f"装配未启用 {name}")
        clock = ExposureClock(rig.cameras)
        with (root / "exposures.jsonl").open() as stream:
            for line in stream:
                row = json.loads(line)
                if row["camera_id"] == name and row["seq"] >= start:
                    images.append(row)
        # Camera workers can finish asynchronously. Source sequence defines exposure order.
        images = sorted(images, key=lambda r: r["seq"])[:count]
        selected = {r["frame"] for r in images}
    elif name != "down":
        raise ValueError("该记录仅有 down 镜头")
    streams = {pose, "events"} | ({"truth", "rig"} if rig else {"frames"})
    epoch = 0
    for row in iter_streams(root, streams):
        kind = row["stream"]
        if kind == "events" and row.get("stage") == "clock_step":
            epoch += 1
        if kind == pose:
            poses.append(dict(row, clock_segment=epoch))
        if kind == "frames" and row["frame"] >= start and len(images) < count:
            images.append(dict(row, seq=row["frame"], clock_segment=epoch))
        elif rig and kind == "rig" and row["frame"] in selected:
            joints[row["frame"]] = row
        elif rig and kind == "truth" and row["seq"] in selected:
            truth[row["seq"]] = (row, epoch)
    for row in images:
        row.pop("annotations", None)  # Never score a detection against stored truth labels.
        if rig:
            source, segment = truth.get(row["frame"], ({}, None))
            if (not identity.get("session_id") or row["session_id"] != identity["session_id"]
                    or row["rig_hash"] != rig.rig_hash or row["exposure_ns"] != clock.time_ns(name, row["seq"])
                    or row.get("path") and row["path"] != frame_path(rig.cameras[name], row["seq"])
                    or not exposure_time_matches(row, identity.get("origin_source_ns"))
                    or source.get("stamp_ns") != row.get("sample_ns") or source.get("t") != row["t"]
                    or source.get("source_s") != row.get("source_s")):
                raise ValueError(f"原始曝光与航次、镜头、采样时刻或装配不符 #{row['seq']}")
            joint = joints.get(row["frame"], {})
            if joint.get("source_s") == source.get("source_s") and joint.get("t") == row["t"]:
                row.update(gimbals=joint.get("gimbals"), gimbal_source="rig")
            row.update(scheduled_ns=row["exposure_ns"], clock_segment=segment)
        row["exposure_ns"] = row.get("sample_ns")
    _delivery(root, name, images, rig)
    session = identity.get("session_id") or manifest.get("station_id") or sha256(root / "manifest.json")
    domain = "system" if manifest["mode"] == "sitl" else "recording"
    meta = {"source": manifest["mode"], "backend": config["video"]["backend"], "pose_stream": pose,
            "session_id": session, "camera_id": name, "identity": identity,
            "index_sha256": sha256(root / "manifest.json"),
            "clocks": {"exposure_ns": domain, "pose_ns": domain, "stamp_ns": "image_header",
                       "scheduled_ns": "relative_source", "sample_mono_ns": "host_monotonic",
                       "arrival_ns": domain, "arrival_mono_ns": "host_monotonic", "ue": "ue_monotonic_s"}}
    return meta, images, poses, manifest["scene"], rig, manifest.get("image_camera"), None


def _mjpeg(path, name, start, count, step_ns):
    """Legacy capture timestamps diagnose clock steps but do not certify exposure."""
    if name != "down" or path.name != "frames.csv":
        raise ValueError("巡线归档仅支持 down 的 frames.csv")
    with path.open() as stream:
        rows = [{k: int(v) if v else None for k, v in r.items()} for r in csv.DictReader(stream)]
    digest = sha256(path)
    raw = path.parent.parent.parent
    if (raw.parent / "SHA256SUMS").is_file():
        from ..optics_review import archive_hashes

        if archive_hashes(raw).get(str(path.relative_to(raw))) != digest:
            raise ValueError("实机归档索引摘要不符")
    size = 0
    for row in rows:
        if row["offset"] != size or row["bytes"] <= 0:
            raise ValueError("巡线录像索引偏移异常")
        size += row["bytes"]
    if size != path.with_name("flight.mjpeg").stat().st_size:
        raise ValueError("巡线录像长度与索引不符")
    pairs = [r for r in rows if nanoseconds(r.get("mono_ns")) and nanoseconds(r.get("stamp_ns"))]
    fits = fit_clock(((r["mono_ns"], r["stamp_ns"]) for r in pairs), step_ns)
    for part in fits:
        for i, error in enumerate(part.pop("residuals_ns", []), part["first"]):
            pairs[i].update(capture_residual_ns=error, capture_segment=part["segment"])
    images = list(islice((dict(r, seq=r["sequence"], path="flight.mjpeg")
                          for r in rows if r["sequence"] >= start), count))
    meta = {"source": "line_archive", "session_id": path.parent.name, "camera_id": name, "index_sha256": digest,
            "clocks": {"stamp_ns": "capture_system", "mono_ns": "capture_monotonic"},
            "capture_clock": fits, "warnings": ["仅采集时钟，无可核验的曝光事件"]}
    return meta, images, [], None, None, None, None


def _station(path, data, binding):
    """Use measured samples from the station snapshots, not their display cursor."""
    from .replay import Replay

    source = (path.parent / data["pose_path"]).resolve()
    if (source.suffix != ".jsonl" or not source.is_relative_to(path.parent) or "poses" in data
            or sha256(source) != data.get("pose_sha256") or data["clocks"]["pose_ns"] != "ros_status"):
        raise ValueError("地面站状态源路径、时钟或摘要不符")
    replay = Replay(source)
    if any(replay.binding.get(k, "") not in ("", binding["aircraft_id"]) for k in ("model_choice", "video_hint")):
        raise ValueError("地面站机型来源冲突，示意机体不能作为视频装配")
    if (replay.binding.get("layout_hash") != binding["layout_hash"]
            or replay.binding.get("model") != binding["aircraft_id"]
            or replay.binding.get("rig_hash") != binding["rig_hash"]
            or data["camera_id"] not in replay.binding.get("camera_ids", [])):
        raise ValueError("地面站快照与场地、机体、镜头或装配不符")
    rows, cuts, identity = replay.station_samples()
    if identity != (data["session_id"], binding["frame_id"], binding["map_id"]):
        raise ValueError("视频与地面站定位段的会话或坐标系不符")
    if rows[0].get("origin_id", "") != binding.get("origin_id", ""):
        raise ValueError("地面站首条定位原点与视频配准不符")
    segment = 0
    for i, row in enumerate(rows):
        segment += i in cuts
        row["segment"] = segment
    return rows


def _external(path, name, step_ns):
    """One explicit hardware localization segment with a frozen P9 registration."""
    from .assets import scene_digest

    data = json.loads(path.read_text())
    if data.get("version") != 1 or not data.get("session_id") or data["camera_id"] != name:
        raise ValueError("外部视频版本、航次或镜头不匹配")
    snapshot, scene = data["camera_rig"], data["scene"]
    if not isinstance(snapshot, dict) or not snapshot.get("resolved") or not snapshot.get("rig_hash"):
        raise ValueError("需要冻结的 camera_rig 快照")
    rig = CameraRig(snapshot, [name])
    frame = data["frame_id"]
    if frame not in ("odom", "fcu_local", "map") or frame == "map" and not data.get("map_id"):
        raise ValueError("定位坐标系或地图版本未知")
    scene = load_scene(scene, rig=snapshot)
    binding = {"layout_hash": scene_digest(scene), "rig_hash": rig.rig_hash, "aircraft_id": snapshot["aircraft_id"],
               "frame_id": frame, "map_id": data.get("map_id", "")}
    if frame != "map":
        binding["session_id"] = data["session_id"]
    origin = data.get("origin_id", "")
    if not isinstance(origin, str) or origin and frame != "odom":
        raise ValueError("仅 odom 校准段可指定定位原点")
    if origin:
        binding["origin_id"] = origin
    profile = data.get("registration")
    alignment, quality = solve(profile, binding) if profile else (None, None)
    clocks = data["clocks"]
    if not clocks.get("exposure_ns") or not clocks.get("pose_ns"):
        raise ValueError("必须声明相机曝光和位姿的时钟域")
    pairs = data.get("pairs", [])
    if pairs and (not data.get("anchor_source") or clocks["exposure_ns"] == clocks["pose_ns"]):
        raise ValueError("跨时钟校时须注明同一事件依据，已同钟时请去掉校时对")
    if "pose_path" in data:
        data["poses"] = _station(path, data, binding)
        clocks["received"] = "station_monotonic_s"
    else:
        data.setdefault("poses", [])
        if data["poses"] and data["poses"][0].get("origin_id", origin) != origin:
            raise ValueError("首条定位原点与视频索引不符")
    expected = dict(binding, session_id=data["session_id"], camera_id=name)
    # Later origin changes are continuity cuts, not a reason to discard earlier valid pairs.
    expected.pop("origin_id", None)
    for row in chain(data["frames"], data["poses"]):
        if any(k in row and row[k] != v for k, v in expected.items()):
            raise ValueError("同一片段内混入其他航次、定位系或镜头")
        if any(k in row and not clocks.get(k) for k in ("publish_ns", "ground_receive_ns", "decode_ns", "ue")):
            raise ValueError("发布、接收、解码和 UE 时间必须声明各自的时钟域")
    meta = {"source": "external", "session_id": data["session_id"], "camera_id": name, "clocks": clocks,
            "index_sha256": sha256(path), "pose_stream": "estimate", "registration": profile, "quality": quality,
            "anchor_source": data.get("anchor_source"), "pairs": pairs, "fits": fit_clock(pairs, step_ns)}
    if "pose_path" in data:
        meta.update(pose_stream="station", pose_sha256=data["pose_sha256"])
    return meta, data["frames"], data["poses"], scene, rig, None, alignment


def _decode(root, row, archive):
    """Read only the selected JPEG, including indexed USTAR and legacy MJPEG sources."""
    if archive:
        with (root / "flight.mjpeg").open("rb") as stream:
            stream.seek(row["offset"])
            data = stream.read(row["bytes"])
    else:
        if row.get("status", "ok") != "ok" or not row.get("path") or not row.get("sha256"):
            raise ValueError(row.get("reason") or "缺原片或摘要")
        if not (root / row["path"]).resolve().is_relative_to(root.resolve()):
            raise ValueError("原片路径越出源记录")
        data = read_jpeg(root, row)
        if hashlib.sha256(data).hexdigest() != row["sha256"]:
            raise ValueError("原片摘要不符")
    image = cv.imdecode(np.frombuffer(data, np.uint8), cv.IMREAD_COLOR)
    if image is None:
        raise ValueError("原片不可解码")
    return image


def _angle(segments, lines):
    """Compare the longest observed span with the nearest projected tangent, modulo 180°."""
    if not segments or not lines:
        return None
    spans = np.asarray(segments).reshape(-1, 2, 2)
    p, q = max(spans, key=lambda pair: np.linalg.norm(pair[1] - pair[0]))
    mid = (p + q) / 2
    nearest = math.inf
    angle = None
    for line in lines:
        for a, b in pairwise(np.asarray(line["pixels"])):
            v = b - a
            if not v.any():
                continue
            t = np.clip((mid - a) @ v / (v @ v), 0, 1)
            distance = np.linalg.norm(mid - a - t * v)
            if distance < nearest:
                nearest = distance
                delta = math.atan2(*(q - p)[::-1]) - math.atan2(*v[::-1])
                angle = math.degrees(math.remainder(delta, math.pi))
    return angle


def _outline(image, points, color, closed=True):
    cv.polylines(image, [np.rint(points).astype(np.int32)], closed, color, 3, cv.LINE_AA)


def _mount(rig, camera, row):
    """Require actual joint telemetry. CameraRig's neutral fallback is not a measurement."""
    mounts = {m["mount_id"]: m for m in rig.snapshot["mounts"]}
    name = camera["mount_id"]
    joints = {}
    while name != "body":
        if name not in mounts:
            raise ValueError("non_body_mount")
        mount = mounts[name]
        if "joint" in mount:
            measured = row.get("gimbals")
            if (row.get("gimbal_source") not in ("rig", "feedback", "encoder", "telemetry")
                    or not isinstance(measured, dict) or name not in measured):
                raise ValueError("missing_gimbal")
            joints[name] = measured[name]
        name = mount["parent_id"]
    return rig.body_poses(joints)[camera["camera_id"]]


def _image_difference(original, redraw):
    """Compare independent detections before geometric overlays. Never pair by proximity alone."""
    delta = {}
    for label, field in (("tag", "detections"), ("panel", "plate_detections")):
        a, b = original.get(field, {}), redraw.get(field, {})
        ids = sorted(a.keys() & b.keys())
        distances = [np.linalg.norm(np.subtract(a[key], b[key]), axis=-1) for key in ids]
        delta[label + "_ids"] = ids
        delta[label + "_px"] = float(np.mean(distances)) if distances else None
    segments = original.get("segments", ())
    lines = [{"pixels": np.asarray(span).reshape(2, 2)} for span in redraw.get("segments", ())]
    delta.update(lateral_px=_line_error(segments, lines)["lateral_error_px"], angle_deg=_angle(segments, lines))
    return delta


class Optics:
    """One output lens per flight. Only mount and scene time vary per exposure."""

    def __init__(self, meta, scene, rig, lens):
        self.rig = rig
        self.camera = rig.cameras[meta["camera_id"]] if rig else None
        self.inspection = False
        if self.camera:
            c = self.camera
            self.inspection = c["role"] == "inspection"
            # The resolved D already describes the archived output grid, not the raw sensor.
            lens = dict(c["physical"], K=c["K"], D=c["D"], rectified=c["output_mode"] == "rectified")
            meta.update(rig_hash=rig.rig_hash, camera=c)
        if lens:
            meta["image_camera"] = load_camera(lens)
        self.renderer = Renderer(scene, lens) if scene and lens else None
        self.plates = _Plates(scene["world"]) if self.inspection and scene.get("world", {}).get("targets") else None
        self.line = Detector(use_roi=False)

    def _observe(self, image, row, color):
        """Measure the unmarked grayscale image, then draw only on the preview copy."""
        gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
        tags = markers(gray)
        result = {"detections": {k: p.tolist() for k, p in tags.items()}}
        for points in tags.values():
            _outline(image, points, color)
        stamp = row.get("exposure_ns")
        if not self.inspection and (nanoseconds(stamp) or nanoseconds(row.get("stamp_ns"))):
            # Independent detection uses no temporal prior, including on unmatched originals.
            observed = self.line.detect(gray, stamp if nanoseconds(stamp) else row["stamp_ns"])
            result.update(segments=observed.segments, line_status=observed.reason, line_quality=observed.quality)
            for segment in observed.segments:
                _outline(image, np.asarray(segment).reshape(-1, 2), color, False)
        if self.plates:
            result["plate_detections"] = self.plates.observe(gray)
            for center in result["plate_detections"].values():
                cv.drawMarker(image, tuple(np.rint(center).astype(int)), color, cv.MARKER_CROSS, 28, 3)
        return result

    def compare(self, image, row, match, redraw=None):
        """Measure each original independently, then project through the interpolated pose."""
        result = self._observe(image, row, (0, 210, 255))
        if match.get("reason"):
            return result, None
        if not self.renderer:
            return dict(result, reason="missing_calibration"), None
        lens = self.renderer.camera
        if ((image.shape[1], image.shape[0]) != (lens["width"], lens["height"])
                or any(k in row and row[k] != lens.get(k) for k in ("width", "height", "rectified"))):
            return dict(result, reason="calibration_mismatch"), None
        if self.rig:
            try:
                mount = _mount(self.rig, self.camera, row)
            except (TypeError, ValueError) as exc:
                return dict(result, reason=str(exc)), None
            lens["T_fcu_camera"] = mount.tolist()
        pose, t = match["pose"], row.get("t", 0.)
        optical = np.eye(4)
        optical[:3, :3], optical[:3, 3] = camera_transform(pose, lens["T_fcu_camera"])
        labels = self.renderer.annotations(pose, t=t)
        if redraw is None:
            virtual = self.renderer.render(pose, t=t)
        elif row.get("occluded"):
            return dict(result, reason="unsupported_hidden_tags"), None
        else:
            virtual, result["redraw"] = redraw.capture(row, match, optical)
            measured = self._observe(virtual, row, (194, 70, 255))
            result.update(redraw_detections=measured, difference=_image_difference(result, measured))
        detected = {k: (np.asarray(xy), None) for k, xy in result["detections"].items()}
        scores = _score(detected, labels["tags"], None, None)
        result.update(T_world_camera=optical.tolist(), tags=scores, predicted_lines=labels["lines"])
        for tag in scores:
            if tag["in_frame"]:
                _outline(virtual, tag["expected_px"], (235, 235, 50))
        if not self.inspection:
            lines = labels["lines"]
            segments = result.get("segments", ())
            result.update(line_angle_deg=_angle(segments, lines), **_line_error(segments, lines))
            for line in lines:
                _outline(virtual, line["pixels"], (235, 235, 50), False)
        if self.plates:
            panels = self.plates.project(lens, optical)
            result["plates"] = _plate_score(result["plate_detections"], panels)
            for panel in panels:
                _outline(virtual, panel["corners_px"], (235, 235, 50))
                xy = tuple(np.rint(panel["expected_px"]).astype(int))
                cv.putText(virtual, str(panel["id"]), xy, cv.FONT_HERSHEY_SIMPLEX, .9, (235, 235, 50), 2)
        return result, virtual


def _preview(path, image, virtual):
    """Keep both panels on the same playback frame, with black bars instead of stretching."""
    panel = np.full((500, 1600, 3), (29, 26, 23), np.uint8)
    for left, source in ((0, image), (800, virtual)):
        if source is None:
            cv.putText(panel, "NO MATCH", (left + 290, 250), cv.FONT_HERSHEY_SIMPLEX, 1, (154, 154, 154), 2)
            continue
        h, w = source.shape[:2]
        scale = min(800 / w, 500 / h)
        width, height = max(1, round(w * scale)), max(1, round(h * scale))
        x, y = left + (800 - width) // 2, (500 - height) // 2
        panel[y:y+height, x:x+width] = cv.resize(source, (width, height), interpolation=cv.INTER_AREA)
    if not cv.imwrite(str(path), panel, [cv.IMWRITE_JPEG_QUALITY, 90]):
        raise OSError(f"并排预览写入失败 {path}")


def _summary(meta, row, match, result):
    """Flatten timing proof and residuals. Detailed corners and transforms stay in JSONL."""
    out = {k: meta.get(k) for k in ("source", "session_id", "camera_id", "pose_stream")}
    for k in ("seq", "frame", "t", "path", "sha256", "scheduled_ns", "source_ns", "sample_delta_ns",
              "exposure_ns", "stamp_ns", "mono_ns", "sample_mono_ns", "arrival_ns", "arrival_mono_ns",
              "ground_receive_ns", "decode_ns", "offline_decode_mono_ns", "capture_segment", "capture_residual_ns",
              "gimbal_source"):
        out[k] = row.get(k)
    for k in ("clock_segment", "clock_offset_ns", "query_ns", "pose_run", "pose_epoch", "pose_delta_ns", "fraction"):
        out[k] = match.get(k)
    for k in ("before", "after"):
        for field in ("stamp_ns", "publish_ns", "arrival_ns", "ground_receive_ns", "received"):
            out[f"{k}_{field}"] = match.get(k, {}).get(field)
    for k in ("request_s", "readback_s", "encoded_s", "done_s", "readback_ms", "encode_ms", "deliver_ms", "reason"):
        out["ue_" + k] = row.get("ue", {}).get(k)
    for k in ("line_status", "line_quality", "line_angle_deg", "lateral_error_px", "error_px"):
        out[k] = result.get(k)
    tags = result.get("tags", [])
    corners = [e for tag in tags for e in tag.get("corner_error_px", [])]
    panels = [p["panel_error_px"] for p in result.get("plates", []) if p["detected"] and p["in_frame"]]
    reason = result.get("reason", match.get("reason", ""))
    if "redraw" in meta:
        receipt = result.get("redraw", {})
        detected = result.get("redraw_detections", {})
        difference = result.get("difference", {})
        out.update(redraw_line_status=detected.get("line_status"),
                   redraw_tag_observed=len(detected["detections"]) if detected else None,
                   pair_tags=len(difference["tag_ids"]) if difference else None,
                   pair_panels=len(difference["panel_ids"]) if difference else None)
        for key in PAIR_METRICS:
            out[key] = difference.get(key.removeprefix("pair_"))
        for field in ("frame", "path", "sha256", "host_begin_ns", "host_end_ns", "request_s", "done_s",
                      "readback_s", "encoded_s", "readback_ms", "encode_ms", "deliver_ms"):
            out["redraw_" + field] = receipt.get(field)
    out.update(reason=reason, tag_observed=len(result["detections"]) if "detections" in result else None,
               tag_in_frame=sum(t["in_frame"] for t in tags) if not reason else None,
               tag_occluded=sum(t["box_occlusion"] > 0 for t in tags) if not reason else None,
               tag_corner_px=float(np.mean(corners)) if corners else None,
               panel_px=float(np.mean(panels)) if panels else None)
    return out


def _anchors(path, meta, summary):
    """Never attribute a nearby calibration event's residual to an unmeasured frame."""
    residuals = {}
    if meta.get("pairs"):
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("segment", "camera_ns", "pose_ns", "residual_ns"))
            for part in meta["fits"]:
                errors = part.get("residuals_ns", [None])
                for i, error in enumerate(errors, part["first"]):
                    x, y = meta["pairs"][i]
                    writer.writerow((part["segment"], x, y, error))
                    residuals[part["segment"], x] = error
    for row in summary:
        row["anchor_residual_ns"] = residuals.get((row["clock_segment"], row["exposure_ns"]))


def _page(path, meta, rows):
    """Self-contained controller. Javascript never converts raw epoch timestamps to Number."""
    archive = meta["source"] == "line_archive"
    frames = []
    for i, row in enumerate(rows):
        key = "mono_ns" if archive else "exposure_ns"
        current = row[key]
        segment = "capture_segment" if archive else "clock_segment"
        previous = rows[i-1][key] if i and row[segment] == rows[i-1][segment] else None
        interval = (current - previous) / 1e6 if nanoseconds(previous) and nanoseconds(current) and current > previous else None
        continuous = i > 0 and row["seq"] == rows[i-1]["seq"] + 1 and row["pose_epoch"] == rows[i-1]["pose_epoch"]
        frames.append({"image": row["preview"], "seq": row["seq"], "ms": interval,
                       "join": continuous, "original": row.get("redraw_path"),
                       "stamp": str(current) if nanoseconds(current) else "—",
                       "reason": row["reason"], "line": row["line_status"], "redrawLine": row.get("redraw_line_status"),
                       "tags": row.get("pair_tags"), "panels": row.get("pair_panels"), "values": [
                           row["pose_delta_ns"] / 1e6 if row["pose_delta_ns"] is not None else None,
                           row["tag_corner_px"], row["lateral_error_px"], row["line_angle_deg"], row["panel_px"],
                           row["capture_residual_ns"], row["anchor_residual_ns"], *(row.get(k) for k in PAIR_METRICS)]})
    source = {"sitl": "SITL 隔离仿真", "line_archive": "巡线归档", "external": "外部索引"}.get(meta["source"], meta["source"])
    pose = {"truth": "仿真真值" if meta["source"] == "sitl" else "脚本轨迹", "ekf": "EKF 估计",
            "station": "地面站快照", "estimate": "外部估计"}.get(meta.get("pose_stream"), "")
    title = " · ".join(str(k) for k in (source, meta.get("backend"), pose, meta["camera_id"], meta["session_id"]) if k)
    payload = json.dumps({"frames": frames, "title": title,
                          "right": "UE 离屏重绘 · 粉色为检出" if "redraw" in meta else "地面与目标几何投影",
                          "time": "采集单调戳（非曝光）" if archive else "曝光戳"},
                         ensure_ascii=False, allow_nan=False).replace("<", "\\u003c")
    path.write_text(_HTML.replace("__VIDEO__", payload), encoding="utf-8")


_HTML = """<!doctype html><html lang="zh"><meta charset="utf-8"><title>联合回放</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
body{background:#13181e;color:#dce5ea;font:16px system-ui;margin:2vw auto;max-width:1450px;padding:0 2vw}
header,nav{display:flex;align-items:center;gap:15px;margin:10px 0}strong{flex:1}
img,canvas{display:block;width:100%}input{flex:1;min-width:80px}button{background:#26435b;border:0;padding:8px 12px;color:white}
nav{flex-wrap:wrap;gap:8px}button:disabled{opacity:.42}a{color:#65e2d2}
#title,#status{overflow-wrap:anywhere}#status{color:#ffcf7a;margin:12px 0;font-variant-numeric:tabular-nums}
canvas{height:95px;cursor:crosshair;border-top:1px solid #2a3843}
</style>
<h3 id="title"></h3><header><strong>录制帧 · 黄色为实际检出</strong><strong id="right"></strong></header>
<img id="pair" alt="同步并排画面"><nav><button id="play">播放</button><button id="back">上一帧</button>
<input id="seek" aria-label="选择帧" type="range" min="0" value="0"><button id="next">下一帧</button>
<a id="raw" target="_blank" rel="noopener" hidden>UE 原始 JPEG</a></nav>
<div id="status"></div><section id="charts"></section>
<script>
const data=__VIDEO__, rows=data.frames, el=id=>document.getElementById(id)
const reasons={missing_exposure:'缺曝光',no_bracket:'缺相邻位姿',missing_clock_fit:'无校时依据',pose_break:'定位段中断',
  missing_gimbal:'缺云台实测角',registration_expired:'配准已失效',missing_registration:'未配准',unavailable_image:'缺原片或校验未通过',
  calibration_mismatch:'标定不匹配',missing_calibration:'缺标定',outside_clock_fit:'超出校时区间',exposure_rollback:'曝光回拨'}
el('title').textContent=data.title+' · 离线对照，仅供相对展示'
el('right').textContent=data.right+' · 青色为预测'
const seek=el('seek'), play=el('play'), names=['邻点与曝光差 ms','Tag 角点与预测差 px','巡线与预测横移 px','巡线与预测偏角 °','面板与预测差 px',
  '采集校时残差 ns','曝光校时残差 ns','两图 Tag 角点差 px','两图面板中心差 px','两图巡线横移 px','两图巡线偏角 °']
let timer=null
seek.max=rows.length-1
const charts=names.map((name,j)=>{
  const values=rows.map(r=>r.values[j]).filter(Number.isFinite)
  if(!values.length) return
  const canvas=document.createElement('canvas')
  canvas.title='点击曲线定位到对应帧'
  canvas.setAttribute('aria-label',name)
  el('charts').append(canvas)
  const low=Math.min(0,...values), high=Math.max(0,...values)
  const left=166
  canvas.onclick=event=>{
    if(event.offsetX<left)return
    const progress=Math.min(1,(event.offsetX-left)/Math.max(1,canvas.clientWidth-left-10))
    show(Math.round(progress*(rows.length-1)))
  }
  return i=>{
    const width=canvas.clientWidth, scale=window.devicePixelRatio||1
    if(canvas.width!==Math.round(width*scale)||canvas.height!==Math.round(95*scale)){
      canvas.width=Math.round(width*scale)
      canvas.height=Math.round(95*scale)
    }
    const ctx=canvas.getContext('2d'), x=k=>left+(width-left-10)*k/Math.max(1,rows.length-1)
    ctx.setTransform(scale,0,0,scale,0,0)
    ctx.clearRect(0,0,width,95)
    ctx.font='15px sans-serif'
    ctx.fillStyle='#dce5ea'
    ctx.fillText(name,3,24,left-8)
    ctx.fillText(rows[i].values[j]?.toFixed(3)??'—',3,50,left-8)
    ctx.font='12px sans-serif'
    ctx.fillStyle='#97b2c5'
    ctx.fillText('范围 '+low.toFixed(3)+' … '+high.toFixed(3),3,76,left-8)
    ctx.fillStyle='#486171'
    ctx.fillRect(left,85+75*low/(high-low||1),width-left-10,1)
    ctx.fillRect(x(i),6,2,83)
    ctx.beginPath()
    ctx.strokeStyle='#65e2d2'
    ctx.fillStyle='#65e2d2'
    rows.forEach((r,k)=>{
      const v=r.values[j]
      if(!Number.isFinite(v))return
      const y=85-75*(v-low)/(high-low||1)
      if(k&&r.ms&&r.join&&Number.isFinite(rows[k-1].values[j]))ctx.lineTo(x(k),y)
      else ctx.moveTo(x(k),y)
      ctx.fillRect(x(k)-2,y-2,4,4)
    })
    ctx.stroke()
  }
}).filter(Boolean)
function stop(){clearTimeout(timer);timer=null;play.textContent='播放'}
function show(i,running=false){
  const row=rows[i]
  seek.value=i
  el('pair').src=row.image
  el('raw').hidden=!row.original
  el('raw').href=row.original||''
  el('back').disabled=i===0
  el('next').disabled=i===rows.length-1
  const missing=i<rows.length-1&&!rows[i+1].ms
  play.disabled=missing||rows.length===1
  const status=reasons[row.reason]||row.reason||'已配对'
  const line=value=>({observed:'检出',no_line:'未检出',unreliable:'不可靠'}[value]||value)
  const common=row.tags===null?'':' · 同号 Tag '+row.tags+' 个，面板 '+row.panels+' 个'
  el('status').textContent='#'+row.seq+' · '+data.time+' '+row.stamp+' ns · '+status+
    (row.line?' · 原片巡线 '+line(row.line):'')+(row.redrawLine?' · UE 巡线 '+line(row.redrawLine):'')+
    common+(missing?' · 时间不连续，请逐帧查看':'')
  charts.forEach(render=>render(i))
  if(!running||!rows[i+1]?.ms){stop();return}
  timer=setTimeout(()=>show(i+1,true),rows[i+1].ms)
}
seek.oninput=()=>show(+seek.value)
el('back').onclick=()=>show(Math.max(0,+seek.value-1))
el('next').onclick=()=>show(Math.min(rows.length-1,+seek.value+1))
play.onclick=()=>{if(timer!==null){stop();return}play.textContent='暂停';show(+seek.value===rows.length-1?0:+seek.value,true)}
window.addEventListener('resize',()=>charts.forEach(render=>render(+seek.value)))
show(0)
</script></html>"""


def analyze(source, output, *, camera="down", pose="ekf", start=0, count=8, step_ns=STEP_NS, ue=False):
    """Export a bounded selection into a new directory, never updating the source recording."""
    if pose not in ("ekf", "truth") or not nanoseconds(start) or not nanoseconds(count) or not count:
        raise ValueError("位姿源、帧范围无效")
    source, output = Path(source).expanduser().resolve(), Path(output).expanduser().resolve()
    if not output.is_relative_to(LOCAL.resolve()) or any((p / "manifest.json").exists() for p in output.parents):
        raise ValueError("结果请放在 visual_simulation/local 下、原记录目录之外")
    if output.exists():
        raise FileExistsError("对照结果目录已存在，请指定新目录")
    if ue:
        from .video_ue import isolated

        return isolated(source, output, camera=camera, pose=pose, start=start, count=count, step_ns=step_ns)
    return _analyze(source, output, camera=camera, pose=pose, start=start, count=count, step_ns=step_ns)


def _analyze(source, output, *, camera, pose, start, count, step_ns, renderer=None):
    """Use identical sensor validation, interpolation and annotations for either image backend."""
    root = source if source.is_dir() else source.parent
    if source.is_dir():
        bundle = _native(root, camera, pose, start, count)
    elif source.suffix == ".csv":
        bundle = _mjpeg(source, camera, start, count, step_ns)
    else:
        bundle = _external(source, camera, step_ns)
    meta, images, poses, scene, rig, lens, alignment = bundle
    if not images or len({row["seq"] for row in images}) != len(images):
        raise ValueError("没有所选帧或存在重复序号")
    archive = meta["source"] == "line_archive"
    clocks = meta["clocks"]
    origin = (meta.get("registration") or {}).get("binding", {}).get("origin_id", "")
    same = not archive and clocks["exposure_ns"] == clocks["pose_ns"]
    matches = synchronize(images, poses, same_clock=same, fits=meta.get("fits", []))
    if meta["source"] == "external":
        # Seeking must not hide a rollback before the selected exposure range.
        pairs = zip(images, matches, strict=True)
        selected = list(islice((p for p in pairs if p[0]["seq"] >= start), count))
        if not selected:
            raise ValueError("没有所选帧")
        images, matches = zip(*selected, strict=True)
    optics = Optics(meta, scene, rig, lens)
    summary = []
    # Raw preview bounds plus per-frame geometry, summary tables and the embedded playback index.
    estimate = 4 * len(json.dumps(meta)) + 1_000_000 + len(images) * (1600 * 500 * 3 + 256_000)
    if renderer:
        estimate += renderer.budget(len(images))
    with reserve([(output, estimate)]):
        output.mkdir(parents=True, exist_ok=False)
        with (output / "details.jsonl").open("w", encoding="utf-8") as details, ExitStack() as stack:
            redraw = renderer(source, output, scene, rig, meta) if renderer else None
            if redraw:
                stack.callback(redraw.close)
            for i, (row, match) in enumerate(zip(images, matches, strict=True)):
                if "pose" in match and meta["source"] == "external":
                    if alignment is None or match["pose_epoch"] or row.get("origin_id", origin) != origin:
                        match["reason"] = "missing_registration" if alignment is None else "registration_expired"
                    else:
                        match["pose"] = alignment.pose(match["pose"])
                image = virtual = None
                try:
                    image = _decode(root, row, archive)
                    row["offline_decode_mono_ns"] = time.monotonic_ns()
                except (OSError, ValueError, cv.error) as exc:
                    result = {"reason": "unavailable_image", "error": str(exc)}
                else:
                    result, virtual = optics.compare(image, row, match, redraw)
                preview = f"pair-{i:06d}.jpg"
                _preview(output / preview, image, virtual)
                summary.append(dict(_summary(meta, row, match, result), preview=preview))
                details.write(json.dumps({"image": row, "match": match, "result": result, "preview": preview},
                                         allow_nan=False, ensure_ascii=False) + "\n")
        if redraw:
            redraw.verify(summary)
        _anchors(output / "anchors.csv", meta, summary)
        with (output / "pairs.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(summary[0]))
            writer.writeheader()
            writer.writerows(summary)
        _page(output / "index.html", meta, summary)
        meta["clocks"]["offline_decode_mono_ns"] = "offline_host_monotonic"
        metrics = ("pose_delta_ns", "tag_corner_px", "lateral_error_px", "line_angle_deg", "panel_px")
        if redraw:
            metrics += PAIR_METRICS
        meta.update(details_sha256=sha256(output / "details.jsonl"),
                    frames=len(summary), matched=sum(not r["reason"] for r in summary),
                    rejected=dict(Counter(r["reason"] for r in summary if r["reason"])),
                    metrics={k: stats(r[k] for r in summary) for k in metrics})
        write_json(output / "summary.json", meta)
    return meta


def main(argv=None):
    parser = argparse.ArgumentParser(description="短段视频与虚拟镜头离线对照，输出到新目录")
    parser.add_argument("source", type=Path, help="录制目录、实机索引 JSON 或巡线 frames.csv")
    parser.add_argument("--camera", default="down")
    parser.add_argument("--ue", action="store_true", help="用已安装的 UE 离屏重绘有效曝光，默认只做 CPU 几何预测")
    parser.add_argument("--pose", choices=("ekf", "truth"), default="ekf", help="仅仿真记录有效")
    parser.add_argument("--start", type=int, default=0, help="起始原始序号（含）")
    parser.add_argument("--count", type=int, default=8)
    parser.add_argument("--step-ns", type=int, default=STEP_NS, help="时钟偏移跳变切段阈值")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        report = analyze(**vars(args))
    except (OSError, KeyError, ValueError, TypeError, RuntimeError, cv.error) as exc:
        parser.error(str(exc))
    verified = f" · UE 已核验 {report['redraw']['verified']}" if args.ue else ""
    print(f"已配对 {report['matched']}/{report['frames']}{verified} · {report['rejected']} · {args.output / 'index.html'}")


if __name__ == "__main__":
    main()
