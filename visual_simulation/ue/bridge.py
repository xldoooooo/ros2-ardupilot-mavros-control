"""One-way loopback state feed for the Unreal observer, without a Qt or ROS runtime.
Each message is self-contained so a display cursor can move in either direction.
"""

import argparse
import json
import math
import socket
import struct
import time
from itertools import chain
from pathlib import Path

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
OBSERVER_FIELDS = frozenset(("session_id", "source", "paused", "playback_speed", "layout_hash",
                             "layout_id", "layout_revision", "camera_ids", "rig_hash", "gimbals", "gimbal_source_s"))


def world_geometry(world):
    """Two mesh revisions can share every layout digest, including the organ binding."""
    return {"mesh_version": world["crop"].get("mesh_version", 1), "hall_hash": signature(world, "hall")}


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
    table = motion.pack()
    active = motion.active_indices if hasattr(motion, "active_indices") else np.flatnonzero(table.any(axis=1))
    changes = np.empty(len(active), dtype=ORGAN)
    changes["id"], changes["delta"] = active, table[active]
    header = dict(frame=frame, t=row["t"], pose=row["pose"], count=len(active), **motion.diagnostics())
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
    return _packet(site, header, changes, sensor)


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
        if sensor is None and row.get("protocol_version") == 2:
            row.pop("protocol_version")
            row.pop("captures", None)
        yield row["t"], _packet(site, row, payload, sensor)


def drive_packets(world, rows):
    """Run every input in sequence, including pre-roll and invalidation of missing samples."""
    site = world["crop"]["site"]
    motion = Motion(world, Rig(checked_asset(world, "hall"), world.get("origin", [0, 0, 0])))
    observer = {}
    if "layout" in world:
        from ..layout import layout_hash

        observer["layout_hash"] = layout_hash(world["layout"])
    for index, row in enumerate(rows):
        motion.advance(row)
        if row.get("valid", True) and row.get("pose") is not None:
            yield row["t"], state_packet(site, index, row, motion, observer=observer)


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
            packets = drive_packets(world, record.streams.get("drive") or record.streams[record.pose_stream])
        else:
            from ..factory.evaluate import demonstration

            world = load_scene("strawberry_" + args.scene)["world"]
            packets = drive_packets(world, (demonstration(world, i / 60) for i in range(661)))
        serve(packets, args.port, args.speed)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        parser.error(f"状态发送失败  {exc}")


if __name__ == "__main__":
    main()
