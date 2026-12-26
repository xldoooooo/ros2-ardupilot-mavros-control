"""Read the exact source states and original camera files for offline scoring.

Delivery order, filenames and per-camera sequence numbers are independent of
the simulation's source frame. Keep missing exposures in the source index.
"""

import hashlib
import json
import re

import cv2 as cv
import numpy as np

from ..camera_rig import CameraRig, ExposureClock
from ..cameras.schema import transform
from ..recording import sha256
from .bridge import bind_geometry

# Legacy UE archives use the source number. EGL archives use seven-digit seq.
_IMAGE = re.compile(r"(.+)_(\d{6,})\.(png|jpe?g)", re.IGNORECASE)


def _identity(row, layout_hash, rig_hash, geometry):
    bind_geometry(geometry, row)
    for key, value in (("layout_hash", layout_hash), ("rig_hash", rig_hash)):
        if row.get(key, value) != value:
            raise ValueError(f"{key} 与本次评分的布局或装配不一致")


def _camera(row):
    return row.get("camera_id", row.get("sensor"))


def _index(folder, cameras, rig, layout_hash, source_hash, geometry):
    """Index an entire delivery ledger before reading pixels, including failures."""
    if not folder.is_dir():
        raise ValueError(f"缺少原图目录 {folder}")
    ledger = folder / "delivery.jsonl"
    info = {"folder": str(folder), "ledger": ledger.exists()}
    sessions = set()
    snapshot = folder / "camera_rig.json"
    if snapshot.is_file() and CameraRig(snapshot, list(cameras)).rig_hash != rig.rig_hash:
        raise ValueError(f"{folder} 的 rig_hash 与本次装配不一致")
    for filename in ("bench.json", "delivery.json", "native.json"):
        if (path := folder / filename).exists():
            data = json.loads(path.read_text(encoding="utf-8"))
            _identity(data, layout_hash, rig.rig_hash, geometry)
            if "recorded_source" in data:
                bind_geometry(geometry, data["recorded_source"])
            if "session_id" in data:
                sessions.add(data["session_id"])
            if source_hash and data.get("source_sha256", source_hash) != source_hash:
                raise ValueError(f"{path} 的源记录摘要不一致")
    files = {}
    enabled = {c["camera_id"] for c in rig.snapshot["resolved"] if c["enabled"]}
    for path in folder.iterdir():
        match = _IMAGE.fullmatch(path.name)
        if match and match[1] not in enabled:
            raise ValueError(f"{path} 的相机不在装配中，请检查 --camera-rig")
        if match and match[1] in cameras:
            key = match[1], int(match[2])
            if not ledger.exists() and match[2] != f"{key[1]:06d}":
                raise ValueError(f"{path} 使用曝光序号命名，需要 delivery.jsonl 联接源帧")
            if key in files:
                raise ValueError(f"同镜头同号原图重复 {files[key]} 和 {path}")
            files[key] = path
    if not ledger.exists():
        return {key: {"file": path} for key, path in files.items()}, info

    records, used = {}, set()
    info["ledger_sha256"] = sha256(ledger)
    with ledger.open(encoding="utf-8") as stream:
        for row in map(json.loads, stream):
            name, frame = _camera(row), row["frame"]
            _identity(row, layout_hash, rig.rig_hash, geometry)
            if name not in enabled:
                raise ValueError(f"{ledger} 中的相机 {name} 未启用或不在装配中")
            if name not in cameras:
                continue
            key = name, frame
            if type(frame) is not int or frame < 0 or key in records:
                raise ValueError(f"{ledger} 的相机和帧号无效或重复 {key}")
            if "session_id" in row:
                sessions.add(row["session_id"])
            lens = cameras[name]
            for field in ("width", "height", "output_mode"):
                if row.get(field, lens[field]) != lens[field]:
                    raise ValueError(f"{key} 的 {field} 与标定不一致")
            if "rectified" in row and row["rectified"] != (lens["output_mode"] == "rectified"):
                raise ValueError(f"{key} 的 rectified 与标定不一致")
            if ("source_ns" in row and "exposure_ns" in row and "sample_delta_ns" in row
                    and row["source_ns"] - row["exposure_ns"] != row["sample_delta_ns"]):
                raise ValueError(f"{key} 的源时刻、曝光时刻与采样差不一致")
            path = files.get(key, folder / f"{name}_{frame:06d}.jpg")
            if "path" in row:
                path = folder / row["path"]
                if not path.resolve().is_relative_to(folder.resolve()):
                    raise ValueError(f"{key} 的图像路径越过采集目录")
                match = _IMAGE.fullmatch(path.name)
                if not match or match[1] != name or match[2] not in {
                    f"{frame:06d}", f"{row.get('seq', frame):07d}"
                }:
                    raise ValueError(f"{key} 的文件名与源帧或曝光序号不一致 {path}")
            if path in used:
                raise ValueError(f"跨帧复用原图 {path}")
            used.add(path)
            records[key] = dict(row, file=path)
    if len(sessions) > 1:
        raise ValueError(f"{ledger} 混入不同 session_id")
    previous = {}
    for (name, frame), row in sorted(records.items()):
        if "seq" in row:
            if type(row["seq"]) is not int or row["seq"] <= previous.get(name, -1):
                raise ValueError(f"{name} 源帧 {frame} 曝光序号无效、重复或倒退")
            previous[name] = row["seq"]
    info["session_id"] = next(iter(sessions), None)
    if extra := set(files.values()) - used:
        raise ValueError(f"存在无交付记录的原图 {min(extra)}")
    return records, info


def _check_record(key, state, event, record):
    """Validate the join independently for each run, without comparing wall clocks."""
    if ("t" in record and not np.isclose(record["t"], state["t"], rtol=0, atol=1e-9)
            or "pose" in record and not np.allclose(record["pose"], state["pose"], rtol=0, atol=1e-7)):
        raise ValueError(f"{key} 的交付时刻或位姿与源记录不一致")
    for field in ("seq", "exposure_ns", "source_ns"):
        if field in record and field in event and record[field] != event[field]:
            raise ValueError(f"{key} 的 {field} 与曝光记录不一致")
    if "T_world_camera" in record and not np.allclose(
        record["T_world_camera"], event["T_world_camera"], atol=1e-6, rtol=0
    ):
        raise ValueError(f"{key} 的光心或光轴与源记录不一致")


def _source_rows(samples, delivery):
    """A static checkpoint ledger has repeated poses, one per camera at each stop."""
    rows, previous = {}, -1
    with samples.open(encoding="utf-8") as stream:
        for row in map(json.loads, stream):
            frame = row["frame"]
            if type(frame) is not int or frame < 0:
                raise ValueError("回放帧号应为非负整数")
            if "pose" not in row or "t" not in row:
                raise ValueError(f"{samples} 源帧 {frame} 无位姿或时间，请另提供原始回放 JSONL")
            if delivery:
                state = rows.setdefault(frame, dict(row, captures=[]))
                if row["pose"] != state["pose"] or row["t"] != state["t"]:
                    raise ValueError(f"同号相机状态分歧 {frame}")
                state["captures"].append(row)
            else:
                if frame <= previous:
                    raise ValueError(f"回放帧号重复或倒退 {frame}")
                previous = frame
                yield row
    for frame in sorted(rows):
        yield rows[frame]


def capture_index(samples, folders, rig_source, sensors, layout_hash, farm, start, count, stride, *, geometry=None):
    """Rebuild the causal camera poses and select the actual scheduled exposures."""
    if start < 0 or (count is not None and count < 1) or stride < 1:
        raise ValueError("回放范围无效")
    snapshots = (d / "camera_rig.json" for d in folders.values())
    snapshot = rig_source or next((p for p in snapshots if p.exists()), None)
    rig = CameraRig(snapshot or "03", sensors)
    cameras = rig.cameras
    digest = sha256(samples)
    delivery = samples.name == "delivery.jsonl"
    records, archives = {}, {}
    known = {}
    if geometry is not None:
        bind_geometry(known, geometry)
    for mode, folder in folders.items():
        records[mode], archives[mode] = _index(folder, cameras, rig, layout_hash, None if delivery else digest, known)
    requested = set().union(*records.values())
    explicit = bool(start or count is not None or stride != 1)
    # V1 requested every selected state. V2 advances a separate rational clock for each lens.
    clock = ExposureClock(cameras) if snapshot and explicit else None
    origin, chosen = None, 0
    states = {name: {} for name in cameras}
    observed = {name: set() for name in cameras}
    for name, frame in requested:
        observed[name].add(frame)
    basis = "archive_union"
    for index, state in enumerate(_source_rows(samples, delivery)):
        if count is not None and chosen >= count:
            break
        frame, t = state["frame"], state["t"]
        if state.get("scene", farm) != farm:
            raise ValueError(f"源帧 {frame} 场地不一致")
        _identity(state, layout_hash, rig.rig_hash, known)
        # Pre-roll every state, including states where no file was saved.
        poses = {} if delivery else rig.poses(state["pose"], t, state.get("commands"),
                                              state.get("parents"), allow_missing=True)
        if index < start or (index - start) % stride:
            continue
        chosen += 1
        if "captures" in state:
            events = state["captures"]
            basis = "delivery" if delivery else "source_captures"
        elif explicit:
            basis = "exposure_clock" if clock else "source_range"
            if origin is None:
                origin = t
            if clock:
                state["source_ns"] = round((t - origin) * 1e9)
                events = clock.due(state["source_ns"])
            else:
                events = [{"camera_id": k} for k in cameras]
        else:
            events = [{"camera_id": name} for name in cameras if frame in observed[name]]
        for event in events:
            bind_geometry(known, event)
            name = _camera(event)
            if name not in cameras:
                continue
            key = name, frame
            if frame in states[name]:
                raise ValueError(f"同一源状态收到重复曝光 {key}")
            matrix = transform(event.get("T_world_camera", poses.get(name)), f"{key} 光学位姿")
            slot = {k: event[k] for k in ("seq", "exposure_ns") if k in event}
            slot.update(T_world_camera=matrix, t=t, pose=state["pose"])
            slot.update({k: state[k] for k in ("phase", "source_ns") if k in state})
            for mode in records.values():
                if key in mode:
                    _check_record(key, state, slot, mode[key])
                    requested.discard(key)
            states[name][frame] = slot
    if requested:
        raise ValueError(f"{min(requested)} 缺少同号回放状态或预期曝光，请核对采集范围")
    if not any(states.values()):
        raise ValueError("缺少所选相机的原图或交付记录，请检查原图目录和 --camera-rig")
    if count is not None and chosen != count:
        raise ValueError(f"源记录不足 {count} 行，实际只有 {chosen} 行")
    metadata = {"source_sha256": digest, "rig_hash": rig.rig_hash, "layout_hash": layout_hash,
                "denominator": basis, "archives": archives, "aircraft_id": rig.snapshot.get("aircraft_id")}
    return cameras, states, records, metadata


def decode(record, lens, frame, destination):
    """Decode the original bitstream, optionally preserving its colour pixels as lossless PNG."""
    if record is None:
        return None, {"missing": "无交付记录"}
    path = record["file"]
    trace = {k: record[k] for k in ("seq", "exposure_ns", "source_ns", "received_ns", "saved_ns",
                                    "target_id", "error") if k in record}
    trace["path"] = record.get("path", path.name)
    if not path.is_file():
        return None, dict(trace, missing="无原图")
    data = path.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    if record.get("jpeg_bytes", len(data)) != len(data) or record.get("sha256", digest) != digest:
        raise ValueError(f"{path} 的字节数或 SHA-256 与交付清单不一致")
    jpeg = path.suffix.lower() != ".png"
    if jpeg and not (data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")):
        raise ValueError(f"{path} 的 JPEG 码流不完整")
    if not jpeg and not data.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError(f"{path} 的 PNG 文件头无效")
    buf = np.frombuffer(data, np.uint8)
    image = cv.imdecode(buf, cv.IMREAD_GRAYSCALE) if data else None
    if image is None or image.shape != (lens["height"], lens["width"]):
        raise ValueError(f"{path} 需要可解码的 {lens['width']}×{lens['height']} 原图")
    trace.update(sha256=digest, bytes=len(data), encoding="jpeg" if jpeg else "png")
    if destination is not None:
        output = destination / f"{lens['camera_id']}_{frame:06d}.png"
        ok, lossless = cv.imencode(".png", cv.imdecode(buf, cv.IMREAD_UNCHANGED))
        if not ok:
            raise ValueError(f"无法无损保存 {path}")
        with output.open("xb") as stream:
            stream.write(lossless)
        trace.update(decoded=output.name, decoded_sha256=hashlib.sha256(lossless).hexdigest())
    return image, trace
