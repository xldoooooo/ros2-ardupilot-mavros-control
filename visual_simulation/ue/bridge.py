"""One-way loopback state feed for the Unreal observer, without a Qt or ROS runtime.
Each message is self-contained so a display cursor can move in either direction.
"""

import argparse
import json
import math
import socket
import struct
import sys
import time
import warnings
from itertools import chain
from pathlib import Path
from uuid import uuid4

import numpy as np

from ..factory import checked_asset, signature
from ..factory.rig import Motion, Rig
from ..scene import load_scene

# Same 20-byte rows as the offline bin files. Keep the ENU displacement and twist in SI units.
ORGAN = np.dtype([("id", "<u4"), ("delta", "<f4", 4)])
SITES = ("fuyang", "jiande")  # Different GLBs and global organ indices.
PORT = 18785  # IPv4 loopback only, never a flight command port.
# Disable unused messaging plugins. Development builds still require a private network.
LOCAL_VIEWER_FLAGS = ("-NoTrace", "-NoMessaging", "-NoLiveCoding",
                      "-DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging")
# Stay within the native receiver's per-header and sparse-table allocation limits.
MAX_HEADER = 65536
MAX_ORGANS = 1_000_000
# Only portable, read-only metadata may leave the workbench. Never send a manifest.
OBSERVER_FIELDS = frozenset(("run_id", "session_id", "source", "paused", "playback_speed", "layout_hash",
                             "layout_id", "layout_revision", "camera_ids", "rig_hash", "gimbals", "gimbal_source_s",
                             "mesh_version", "hall_hash", "binding_hash", "organ_hash", "plan_hash", "source_frame"))
REPLAY_FIELDS = OBSERVER_FIELDS | {"scene", "frame", "t", "pose", "count", "outputs", "rpm", "phase_rad",
                                   "motor_source", "plant_source_s", "max_bend_m", "source_s", "source_ns",
                                   "drive_index", "global_frame", "volume", "observer_frame"}


def world_geometry(world):
    """Two mesh revisions can share every layout digest, including the organ binding."""
    return {"mesh_version": world["crop"].get("mesh_version", 1), "hall_hash": signature(world, "hall")}


def layout_identity(world, digests):
    """Use the same L1 identity for the record, Qt cursor and external observer."""
    layout, crop = world["layout"], world["crop"]
    if crop["site"] != layout["farm"] or crop.get("binding_hash") != digests["binding_hash"]:
        raise ValueError("场地版本或器官绑定不符")
    return dict(world_geometry(world), layout_id=layout["layout_id"], layout_revision=layout["revision"],
                layout_hash=digests["layout_hash"], binding_hash=digests["binding_hash"])


def bind_geometry(known, source):
    """Collect only declared geometry identifiers in a private, per-replay dictionary."""
    if not isinstance(source, dict):
        raise ValueError("原生几何身份需要 JSON 对象")  # noqa: TRY004 - malformed input file
    for key in ("mesh_version", "hall_hash"):
        if key not in source:
            continue
        value = source[key]
        if ((key == "mesh_version" and (type(value) is not int or value < 1))
                or (key == "hall_hash" and (not isinstance(value, str) or not value))
                or known.setdefault(key, value) != value):
            raise ValueError(f"原生几何版本不一致或无效 {key}，请核对回放与场地数据")


def valid_replay_source(summary):
    """Legacy rows may omit these fields. Supplied camera IDs always identify unique lanes."""
    legacy = "run_id" not in summary
    if summary.get("source", "replay" if legacy else None) != "replay":
        return False
    if legacy and "camera_ids" not in summary:
        return True
    ids = summary.get("camera_ids")
    return (isinstance(ids, list) and bool(ids)
            and all(isinstance(name, str) and name for name in ids) and len(ids) == len(set(ids)))


def advance_replay_clock(row, clock, *, legacy=False):
    """Check one source clock across volume boundaries, retaining older optional timestamps."""
    for key in ("t", "source_s", "source_ns", "source_frame"):
        if legacy and key != "t" and key not in row:
            continue
        value = row.get(key)
        if key in ("t", "source_s"):
            valid = type(value) in (int, float) and abs(value) <= sys.float_info.max
        else:
            valid = type(value) is int and value >= 0
        if not valid or (key in clock and value <= clock[key]):
            return False
        clock[key] = value
    if "source_s" in row and "source_ns" in row:
        stamp = row["source_s"] * 1e9
        if not math.isfinite(stamp):
            return False
        origin = round(stamp) - row["source_ns"]
        return clock.setdefault("origin_source_ns", origin) == origin
    return True


def observer_identity(world, asset, recorded=None):
    """Bind the observer to the same hall and capture without exposing local paths."""
    from ..layout import layout_digests
    from ..recording import sha256

    recorded = recorded or {}
    if recorded.get("hall_sha256") and sha256(asset) != recorded["hall_sha256"]:
        raise ValueError("重绘场馆 GLB 与航次摘要不符")
    fields = {k: recorded[k] for k in ("run_id", "session_id", "rig_hash", "organ_hash", "plan_hash")
              if recorded.get(k)}
    if layout := world.get("layout"):
        fields.update(layout_identity(world, layout_digests(layout)))
        if any(fields[k] != recorded[k] for k in fields.keys() & recorded.keys()):
            raise ValueError("重绘布局、网格版本或器官绑定与航次不符")
    return fields


def observed_pose(record, drive, cursor, metadata):
    """Off-tick exposures reuse the last plant state, but keep their own FDM pose and joints."""
    joint = record.at("rig", cursor, max_age=None)
    row = drive
    if joint:
        truth = record.at("truth", joint["t"], max_age=0)
        source = joint.get("source_s")
        if truth and "seq" in truth and "source_s" in truth:
            if truth["seq"] != joint.get("frame") or (source is not None and source != truth["source_s"]):
                raise ValueError("云台源帧或时刻与真值不符")
            source = truth["source_s"]
            if joint["t"] > drive["t"]:
                row = dict(drive, t=joint["t"], pose=truth["pose"], source_s=source)
        elif joint["t"] > drive["t"]:
            raise ValueError("两次物理驱动间的曝光缺少同源位姿")
        if joint.get("gimbals"):
            metadata["gimbals"] = joint["gimbals"]
            if source is not None:
                metadata["gimbal_source_s"] = source
    truth = record.at("truth", row["t"], max_age=0)
    if truth and "seq" in truth and "source_s" in truth:
        if row.get("source_s", truth["source_s"]) != truth["source_s"] or truth["pose"] != row["pose"]:
            raise ValueError("观察姿态或源时刻与真值不符")
        metadata["source_frame"] = truth["seq"]
    return row


def _packet(site, header, payload, sensor):
    """Replace file offsets with inline data. TCP readers must handle partial reads."""
    if site not in SITES or header.get("scene", site) != site:
        raise ValueError("场景与植株绑定不一致")
    if not 0 <= header["count"] <= MAX_ORGANS or len(payload) != header["count"] * ORGAN.itemsize:
        raise ValueError("植株状态数据不完整")
    header = dict(header, scene=site, offset_bytes=0)
    if sensor is not None:
        if {"protocol_version", "captures", "rig_hash"} & header.keys():
            raise ValueError("多实例记录需使用 --camera-rig 和明确的实例选择")
        header["sensor"] = sensor
    data = json.dumps(header, allow_nan=False, separators=(",", ":")).encode()
    if len(data) > MAX_HEADER:
        raise ValueError("UE 状态头超过 64 KiB，请减少同一时刻的实例或附加字段")
    return struct.pack("<I", len(data)) + data + payload


def state_parts(frame, row, motion):
    """Pair the drive pose with its exact physics state, never with a newer observer pose."""
    if isinstance(motion, Motion) and np.little_endian:
        changes = motion.pack(sparse=True)
    else:
        table = motion.pack()
        active = motion.active_indices if hasattr(motion, "active_indices") else np.flatnonzero(table.any(axis=1))
        changes = np.empty(len(active), dtype=ORGAN)
        changes["id"], changes["delta"] = active, table.take(active, axis=0)
    header = dict(frame=frame, t=row["t"], pose=row["pose"], count=len(changes), **motion.diagnostics())
    if row.get("outputs") is not None:
        header["outputs"] = row["outputs"]
    return header, changes.tobytes()


def state_packet(site, frame, row, motion, *, sensor=None, observer=None):
    """Keep observer metadata separate from physical state and camera requests."""
    header, changes = state_parts(frame, row, motion)
    if observer:
        if sensor or observer.keys() - OBSERVER_FIELDS:
            raise ValueError("观察字段不能覆盖物理状态或发送相机请求")
        header.update(observer)
        if "source_s" in row:
            header["source_s"] = row["source_s"]
    return _packet(site, header, changes, sensor)


def display_packet(site, frame, row, motion, observer, twin):
    """Pack one read-only station snapshot, including sources without motor telemetry."""
    if observer.keys() - OBSERVER_FIELDS:
        raise ValueError("观察字段不能覆盖物理状态或发送相机请求")
    if motion is not None:
        header, changes = state_parts(frame, row, motion)
    else:
        # Unknown rotors are stationary. No inferred thrust is sent to a plant model.
        header = {"frame": frame, "t": row["t"], "pose": row["pose"], "count": 0, "motor_source": "unknown",
                      "rpm": [0.] * 4, "phase_rad": [0.] * 4, "plant_source_s": 0.}
        changes = b""
    if "source_s" in row:
        header["source_s"] = row["source_s"]
    header.update(observer, twin=twin)
    return _packet(site, header, changes, None)


def replay_states(path, site, *, geometry=None):
    """Read one legacy file pair or the chronological states of a verified export."""
    path = Path(path)
    if path.is_dir():
        from .record import Replay

        for row, payload, _ in Replay(path, site).states(geometry=geometry):
            yield row, payload
        return
    geometry = {} if geometry is None else geometry
    with path.open(encoding="utf-8") as lines, path.with_suffix(".bin").open("rb") as data:
        for line in lines:
            row = json.loads(line)
            if row.get("scene", "fuyang") != site:
                raise ValueError("不能跨场景使用器官编号，无场景字段的资料包仅适用于富阳")
            bind_geometry(geometry, row)
            for event in row.get("captures", ()):
                bind_geometry(geometry, event)
            offset, count = row["offset_bytes"], row["count"]
            if (type(count) is not int or type(offset) is not int or not 0 <= count <= MAX_ORGANS
                    or offset < 0 or offset % ORGAN.itemsize):
                raise ValueError("无效植株状态索引")
            data.seek(offset)
            payload = data.read(count * ORGAN.itemsize)
            if len(payload) != count * ORGAN.itemsize:
                raise ValueError("植株状态数据不完整")
            yield row, payload


def replay_packets(path, site, *, sensor=None):
    """Keep the old single-lens request and one-way observer wire formats."""
    if sensor is not None and Path(path).is_dir():
        raise ValueError("分卷回放的科研相机需要 --camera-rig，不能使用旧双路协议")
    for row, payload in replay_states(path, site):
        if sensor is None:
            # Strip camera requests and local paths even when reading a legacy single file.
            row = {key: value for key, value in row.items() if key in REPLAY_FIELDS}
        yield row["t"], _packet(site, row, payload, sensor)


def drive_packets(world, rows, *, record=None, speed=1.0):
    """Run every input in sequence, including pre-roll and invalidation of missing samples."""
    site = world["crop"]["site"]
    identity = {}
    if record is not None:
        from ..replay import check_recording

        identity = check_recording(record.path, record.manifest)
        for message in identity["warnings"]:
            warnings.warn(message, RuntimeWarning)
    asset = checked_asset(world, "hall")
    observer = observer_identity(world, asset, identity)
    observer.setdefault("session_id", uuid4().hex)
    observer.update(source="replay" if record is not None else "demo", paused=False, playback_speed=speed)
    if record is not None:
        observer["camera_ids"] = list(record.manifest.get("rig_pipeline", {}).get("cameras", {}))
    motion = Motion(world, Rig(asset, world.get("origin", [0, 0, 0])))
    for index, row in enumerate(rows):
        motion.advance(row)
        if row.get("valid", True) and row.get("pose") is not None:
            context = observer.copy()
            if record is not None:
                row = observed_pose(record, row, row["t"], context)
            yield row["t"], state_packet(site, index, row, motion, observer=context)


def serve(packets, port, speed):
    """Pace a single display from the first recorded time. Backpressure never skips physics."""
    packets = iter(packets)
    first = next(packets, None)
    if first is None:
        raise ValueError("没有可播放的状态")
    with socket.create_server(("127.0.0.1", port), backlog=1) as server:
        print(f"等候 UE 连接 127.0.0.1:{server.getsockname()[1]}", flush=True)
        connection, _ = server.accept()
        with connection:
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            started = time.monotonic()
            for count, (t, packet) in enumerate(chain((first,), packets), 1):
                delay = (t - first[0]) / speed - (time.monotonic() - started)
                if delay > 0:
                    time.sleep(delay)
                connection.sendall(packet)
            print(f"已发送 {count} 帧状态")


def main():
    """Play a packaged sample, an existing local recording, or the synthetic 11 s demo."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=SITES, default="fuyang")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--speed", type=float, default=1.0)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--replay", type=Path, help="离线 .jsonl 与同名 .bin，或 ue.record 导出的分卷目录")
    source.add_argument("--record", type=Path, help="已有工作台记录目录，按 drive 流复算")
    args = parser.parse_args()
    if not 0 < args.port <= 65535 or not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("需要有效 TCP 端口和正的播放倍速")
    try:
        if args.replay:
            packets = replay_packets(args.replay, args.scene)
        elif args.record:
            from ..recording import Recording

            record = Recording(args.record)
            world = load_scene(record.manifest["scene"])["world"]
            if world["crop"]["site"] != args.scene:
                parser.error("记录场景与 --scene 不符")
            rows = record.streams.get("drive") or record.streams[record.pose_stream]
            packets = drive_packets(world, rows, record=record, speed=args.speed)
        else:
            from ..factory.evaluate import demonstration

            world = load_scene("strawberry_" + args.scene)["world"]
            packets = drive_packets(world, (demonstration(world, i / 60) for i in range(661)), speed=args.speed)
        serve(packets, args.port, args.speed)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        parser.error(f"状态发送失败  {exc}")


if __name__ == "__main__":
    main()
