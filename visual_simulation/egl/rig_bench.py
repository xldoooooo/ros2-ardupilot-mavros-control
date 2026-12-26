"""Unpaced EGL rig benchmark for synthetic, static and recorded optical states.

The source clock schedules exposures. JPEG workers consume each image once,
independently of the GPU owner. This entry point never initializes ROS or SITL.
"""

import hashlib
import json
import os
import time
import warnings
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, closing
from copy import copy

import cv2
import numpy as np

from ..camera_rig import CameraRig, ExposureClock, readout
from ..factory.evaluate import demonstration
from ..inspection_media.gimbal import PlateReader
from ..inspection_plan import pixels, pose
from ..metrics import stats
from ..recording import sha256, write_json
from ..scene import load_scene, tag_corners
from ..ue.bridge import world_geometry
from ..ue.multicam import legacy_layout, samples
from ..ue.record import Replay
from . import RigCamera

# The archived demo and the observer advance on a 60 Hz source clock.
SOURCE_HZ = 60
# At most one JPEG can be queued behind a writer already encoding that same lens.
PENDING_LIMIT = 2


def _states(scene, rig, args):
    """Yield a drive prefix, a frozen checkpoint, or the exact UE organ payload."""
    world = scene["world"]
    if args.replay:
        site = world["crop"]["site"]
        yield from samples(args.replay, site, rig.snapshot, args.sensors or "all",
                           start=args.start, count=args.count, layout_hash=scene.get("layout_hash", legacy_layout(site)),
                           geometry=world_geometry(world) if "layout" in world else None)
        return
    clock = ExposureClock(rig.cameras)
    if args.checkpoints:
        jobs = (w for w in scene["waypoints"] if w.get("inspection") or w.get("tag_id") is not None)
        for index, waypoint in enumerate(jobs):
            rig.reset()
            position = pose(waypoint)
            cameras = rig.poses(position)
            # No trajectory or flight time is inferred between isolated static checks.
            group = [dict(camera_id=k, seq=index, exposure_ns=0, T_world_camera=v.tolist())
                     for k, v in cameras.items()]
            yield dict(frame=waypoint["index"], pose=position, t=0., source_ns=0, session_id=clock.session_id,
                       waypoint=waypoint, captures=group), []
        return
    drive = []
    for index in range(args.start + (args.count or 120)):
        sample = demonstration(world, index / SOURCE_HZ)
        drive.append(sample)
        cameras = rig.poses(sample["pose"], sample["t"])
        if index < args.start:
            continue
        source_ns = round((index - args.start) * 1e9 / SOURCE_HZ)
        group = clock.due(source_ns)
        if len({e["camera_id"] for e in group}) != len(group):
            raise ValueError("源频率不足，同一状态重复请求了同一路相机")
        for event in group:
            event["T_world_camera"] = cameras[event["camera_id"]].tolist()
        yield dict(sample, frame=index, source_ns=source_ns, session_id=clock.session_id, captures=group), drive
        if group:
            drive = []


def _archive(folder, row, camera, image, rate, tag, check_marker, reader):
    """Save one original JPEG, verify its dimensions and score only the decoded image."""
    row["queue_ms"] = (time.monotonic_ns() - row["received_ns"]) * 1e-6
    frame = readout(image, camera, row["exposure_ns"], rate)
    ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, camera["jpeg_quality"]])
    if not ok:
        raise RuntimeError("EGL JPEG 编码失败")
    encoded = time.monotonic_ns()
    gray = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.shape != (camera["height"], camera["width"]):
        raise ValueError(f"{row['camera_id']} JPEG 尺寸或内容异常")
    name = f"{row['camera_id']}_{row['seq']:07d}.jpg"
    with (folder / name).open("xb") as file:
        file.write(data)
    row.update(path=name, encoded_ns=encoded, saved_ns=time.monotonic_ns(), sha256=hashlib.sha256(data).hexdigest(),
               width=camera["width"], height=camera["height"], jpeg_bytes=data.size)
    if "target_id" in row:
        # The reader sees only encoded pixels and the full catalogue of plate IDs.
        row["detected"] = reader.detect(data)
        if row["target_id"] not in row["detected"]:
            row.setdefault("error", f'原片未读到目标编号 {row["target_id"]}')
    if tag is not None:
        corners = pixels(camera, row["T_world_camera"], tag_corners(tag))
        try:
            row["tag"] = check_marker(gray, dict(id=tag["id"], corners=corners))
        except ValueError as exc:
            row["error"] = str(exc)
    return row


def _summary(rows, wall_s, required, peak):
    """Keep failed slots in the ledger, separate from successfully decoded JPEGs."""
    saved = [row["saved_ns"] for row in rows if "saved_ns" in row]
    return dict(required=required, scheduled=len(rows), decoded=len(saved), unpaced_fps=len(saved)/wall_s,
                failures=sum("error" in row for row in rows), pending_peak=peak,
                plates=sum("target_id" in row for row in rows),
                plates_read=sum(row.get("target_id") in row.get("detected", {}) for row in rows),
                tags=sum("tag" in row for row in rows),
                interval_ms=stats(np.diff(saved)*1e-6),
                received_to_saved_ms=stats((r["saved_ns"] - r["received_ns"])*1e-6
                                           for r in rows if "saved_ns" in r),
                **{key: stats(row.get(key) for row in rows) for key in
                   ("sample_delta_ns", "group_ms", "physics_ms", "gpu_draw_ms", "gpu_read_ms", "lens_ms", "queue_ms")})


def _measure(backend, rig, args, log, check_marker):
    """One bounded FIFO per camera. Offline backpressure is included in wall time."""
    scene = backend.factory.scene
    tags = {t["id"]: t for t in scene["tags"]}
    reader = PlateReader(scene["world"].get("targets", [])) if args.checkpoints else None
    cameras = rig.cameras
    previous, pending = {}, deque()
    records = {name: [] for name in cameras}
    depth = dict.fromkeys(cameras, 0)
    peak = depth.copy()
    failed = {}

    def commit():
        row, job = pending.popleft()
        name = row["camera_id"]
        depth[name] -= 1
        if job is not None:
            try:
                job.result()
            except (ValueError, cv2.error, RuntimeError) as exc:
                if cameras[name]["required"]:
                    raise
                if name not in failed:
                    warnings.warn(f"选配相机 {name} 编码已停用，{exc}", RuntimeWarning)
                row["error"] = failed[name] = str(exc)
        records[name].append(row)
        print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=log)

    count = 0
    started = time.monotonic_ns()
    with ExitStack() as stack:
        writers = {name: stack.enter_context(ThreadPoolExecutor(1)) for name in cameras}
        for header, payload in _states(scene, rig, args):
            count += 1
            if not header["captures"]:
                continue
            before = time.monotonic_ns()
            if args.replay:
                images = backend.replay(header, payload)
            else:
                transforms = {c["camera_id"]: c["T_world_camera"] for c in header["captures"]}
                images = backend.capture(header["pose"], header["t"], payload, transforms)
            received = time.monotonic_ns()
            waypoint = header.get("waypoint", {})
            for event in header["captures"]:
                name = event["camera_id"]
                # Commit the ledger in source order even when another archive finishes first.
                while depth[name] >= PENDING_LIMIT:
                    commit()
                row = {k: header[k] for k in ("frame", "t", "session_id", "source_ns", "pose")}
                row.update(event, received_ns=received, group_ms=(received - before)*1e-6,
                           sample_delta_ns=header["source_ns"] - event["exposure_ns"])
                depth[name] += 1
                peak[name] = max(peak[name], depth[name])
                camera = cameras[name]
                if name in failed or isinstance(images[name], Exception):
                    if camera["required"]:
                        raise images[name]
                    row["error"] = failed.get(name) or str(images[name])
                    pending.append((row, None))
                    continue
                image, metrics = images[name]
                row.update(metrics)
                target = waypoint.get("target_ids", {}).get(name)
                if target is not None:
                    row["target_id"] = target
                    if target not in metrics["visible"]:
                        row["error"] = f"未看到目标中心 {target}"
                tag = tags.get(waypoint.get("tag_id")) if camera["role"] == "navigation" else None
                rate = np.zeros(3)
                if camera["effects"]["rolling_shutter_s"] and not args.checkpoints:
                    rotation = np.asarray(event["T_world_camera"])[:3, :3]
                    if name in previous:
                        old, t = previous[name]
                        rate = cv2.Rodrigues(old.T @ rotation)[0].ravel() / (header["t"] - t)
                    previous[name] = rotation, header["t"]
                job = writers[name].submit(_archive, args.output, row, camera, image, rate, tag, check_marker, reader)
                pending.append((row, job))
        while pending:
            commit()
    wall_s = (time.monotonic_ns() - started)*1e-9
    if not any(records.values()) or (args.count and count != args.count):
        raise ValueError(f"有效状态不足，实际读取 {count} 行")
    summary = {name: _summary(rows, wall_s, cameras[name]["required"], peak[name])
               for name, rows in records.items()}
    return dict(source_rows=count, wall_s=wall_s, sensors=summary)


def run(args, check_marker):
    """Freeze the inputs and distinguish fixed projections from unpaced replay throughput."""
    if os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"):
        raise ValueError("离屏验收须移除 DISPLAY 与 WAYLAND_DISPLAY")
    cv2.setNumThreads(1)
    scene = load_scene(args.scene or "strawberry_fuyang")
    if not scene.get("world", {}).get("crop"):
        raise ValueError("多实例离线对照需要原生种植场景")
    version = args.mesh_version
    if args.replay and args.replay.is_dir():
        args = copy(args)
        args.replay = Replay(args.replay, scene["world"]["crop"]["site"])
        if version is None:
            version = args.replay.summary.get("mesh_version")
    if version is not None:
        from ..layout import layout_scene

        if "layout" not in scene["world"]:
            raise ValueError("--mesh-version 仅用于多廊布局")
        if scene["world"]["crop"]["mesh_version"] != version:
            scene = layout_scene(scene["world"]["layout"], mesh_version=version)
    world = scene["world"]
    if world.get("layout"):
        from ..factory.multihall import prepare

        prepare(world)
    rig = CameraRig(args.camera_rig, args.sensors or "all")
    hall_sha256 = sha256(world["asset"])
    if isinstance(args.replay, Replay):
        if (args.replay.summary["rig_hash"] != rig.rig_hash
                or args.replay.summary["layout_hash"] != scene.get("layout_hash")
                or args.replay.summary["hall_sha256"] != hall_sha256):
            raise ValueError("分卷回放的装配、布局或场地 GLB 与当前场景不符")
    args.output.mkdir(parents=True, exist_ok=False)
    write_json(args.output / "camera_rig.json", rig.snapshot)
    mode = "static_checkpoints" if args.checkpoints else "replay" if args.replay else "synthetic_60hz"
    with closing(RigCamera(scene, rig.cameras, args.device)) as backend:
        backend.warmup()
        with (args.output / "delivery.jsonl").open("x", encoding="utf-8", buffering=1) as log:
            result = _measure(backend, rig, args, log, check_marker)
        result.update(mode=mode, scene=scene["name"], renderer=backend.renderer, rig_hash=rig.rig_hash,
                      layout_hash=scene.get("layout_hash", legacy_layout(world["crop"]["site"])),
                      hall_sha256=hall_sha256, start=args.start, transport_simulated=False)
    if "layout" in world:
        result.update(world_geometry(world))
    if isinstance(args.replay, Replay):
        result.update(recorded_source=args.replay.provenance())
    elif args.replay:
        result.update(source_sha256=sha256(args.replay), payload_sha256=sha256(args.replay.with_suffix(".bin")))
    write_json(args.output / "bench.json", result)
    print(f"{backend.renderer} · {mode} · {result['source_rows']} 行 · {result['wall_s']:.3f}s · {args.output}")
    statuses = result["sensors"].values()
    if not any(s["decoded"] for s in statuses) or any(s["required"] and s["failures"] for s in statuses):
        raise ValueError("没有有效图像或必需相机核对未通过，请检查 delivery.jsonl 中的 error")
    if any(s["failures"] for s in statuses):
        warnings.warn("选配相机存在未通过项，请检查 delivery.jsonl 中的 error", RuntimeWarning)
