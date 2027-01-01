"""Native per-instance UE capture, shared by source-file replay and isolated SITL.

A source state advances the plant solver once. Lenses consume immutable world
transforms. The image transport owns no flight or mission commands.
"""

import hashlib
import json
import math
import os
import re
import time
import warnings
from contextlib import ExitStack, contextmanager
from itertools import chain, islice
from pathlib import Path

from ..camera_rig import CameraRig, ExposureClock
from ..cameras.schema import load_rig, save_rig, select, transform
from ..recording import sha256, write_json
from .bridge import bind_geometry, replay_states, state_parts, world_geometry
from .record import Replay
from .transport import Multiplexer, check_delivery

# Each capture includes the optical settings actually requested from the renderer.
SETTINGS = ("exposure_us", "gain", "white_balance_k", "aperture", "focus_m", "jpeg_quality")


def legacy_layout(site):
    """Only the unmodified single-aisle exports lack a layout digest."""
    return f"legacy-{site}-v1"


def request(row, site, layout_hash, rig_hash, session_id, captures, lenses):
    """Attach V2 identity without duplicating calibration or physical state per lens."""
    if row.get("scene", site) != site or "sensor" in row:
        raise ValueError("旧镜头请求或场地不匹配，不能用于多路采集")
    if row.get("layout_hash", layout_hash) != layout_hash or row.get("rig_hash", rig_hash) != rig_hash:
        raise ValueError("回放的布局版本或装配摘要与科研输入不一致")
    group = []
    ids = set()
    for event in captures:
        name = event["camera_id"]
        if name not in lenses or name in ids:
            raise ValueError(f"同帧相机 {name} 未启用或重复，检查源频率和步长")
        ids.add(name)
        values = {k: lenses[name][k] for k in SETTINGS}
        group.append(dict(event, **values))
    return dict(row, scene=site, layout_hash=layout_hash, protocol_version=2, session_id=session_id,
                rig_hash=rig_hash, captures=group, camera_ids=list(lenses), offset_bytes=0)


def _recorded(row, device, lenses, clock):
    """A captured V2 schedule is authoritative, including gaps and off-tick poses."""
    if row.get("rig_hash") != device.rig_hash or not row.get("session_id"):
        raise ValueError("实录曝光缺少会话或与冻结装配不符")
    if type(row.get("source_ns")) is not int or row["source_ns"] < 0:
        raise ValueError("实录曝光缺少有效的相对源时刻")
    group = []
    for event in row["captures"]:
        name, seq = event["camera_id"], event["seq"]
        if name not in lenses:
            if name not in clock.periods:
                raise ValueError(f"实录出现未知镜头 {name}")
            continue
        if (type(seq) is not int or seq < 0 or event["exposure_ns"] != clock.time_ns(name, seq)
                or event["exposure_ns"] > row["source_ns"]):
            raise ValueError(f"实录 {name}/{seq} 曝光时间不符")
        if any(event.get(k, lenses[name][k]) != lenses[name][k] for k in SETTINGS):
            raise ValueError(f"实录 {name}/{seq} 光学设置与装配不符")
        transform(event["T_world_camera"], f"{name}/{seq} 实录光心")
        group.append(event)
    return group


def _indexed(source, site, device, lenses, clock, layout_hash, session_id, start, count, stride, geometry):
    """Only the separate exposure index authorizes a camera request for a recorded flight."""
    info = source.summary
    if site != info["scene"] or (layout_hash is not None and layout_hash != info["layout_hash"]):
        raise ValueError("分卷回放与目标场地或布局不符")
    recorded = set(info["camera_ids"])
    if (info["rig_hash"] != device.rig_hash or recorded - clock.periods.keys()
            or lenses.keys() - recorded):
        raise ValueError("分卷回放与冻结装配或所选镜头不符")
    for name in lenses:
        if missing := info["cameras"][name]["dropped"]:
            warnings.warn(f"原航次 {name} 有 {missing} 次丢帧，离线回放不会补图", RuntimeWarning)
    for row, payload, group in source.states(start=start, count=count, stride=stride, geometry=geometry):
        captures = []
        for name, event in group.items():
            if name not in lenses:
                continue
            lens = lenses[name]
            if (event["width"] != lens["width"] or event["height"] != lens["height"]
                    or event["rectified"] != (lens["output_mode"] == "rectified")):
                raise ValueError(f"分卷曝光 {name} 尺寸或校正模式不符")
            # Never copy the original delivery status, JPEG path or digest into a new reply.
            capture = {k: event[k] for k in ("camera_id", "seq", "exposure_ns", "T_world_camera")}
            capture.update(source_frame=row["source_frame"], volume=row["volume"], observer_frame=row["observer_frame"])
            captures.append(capture)
        events = _recorded(dict(row, captures=captures), device, lenses, clock)
        yield request(row, site, info["layout_hash"], device.rig_hash, session_id, events, lenses), payload


def samples(path, site, rig, sensors="all", *, start=0, count=None, stride=1,
            layout_hash=None, session_id=None, geometry=None):
    """Replay an indexed directory or one file pair. Ranges always count source states.
    Recorded requests keep their original indices and times. Only unlabelled
    trajectories require causal pose integration and a new exposure epoch.
    """
    if start < 0 or stride < 1 or (count is not None and count <= 0):
        raise ValueError("无效的回放范围")
    device = CameraRig(rig, sensors)
    lenses = device.cameras
    clock = ExposureClock(lenses)
    recorded_clock = ExposureClock({c["camera_id"]: c for c in device.snapshot["resolved"] if c["enabled"]})
    session_id = session_id or clock.session_id
    if isinstance(path, Replay) or Path(path).is_dir():
        source = path if isinstance(path, Replay) else Replay(path, site)
        yield from _indexed(source, site, device, lenses, recorded_clock, layout_hash, session_id,
                            start, count, stride, geometry)
        return
    stop = None if count is None else start + count * stride
    origin = previous = None
    recorded = source_session = None
    for i, (row, payload) in enumerate(islice(replay_states(Path(path), site, geometry=geometry), stop)):
        if (row.get("protocol_version", 2) != 2 or "sensor" in row
                or ("protocol_version" in row) != ("captures" in row)):
            raise ValueError("不能把旧镜头请求当作协议 2 状态")
        if i == 0:
            recorded, source_session = "captures" in row, row.get("session_id")
            if not recorded and "global_frame" in row and "rig_hash" in row:
                raise ValueError("单卷观察状态不含原始曝光，请将 --replay 指向含 frames.jsonl 的导出目录")
        if ("captures" in row) != recorded or row.get("session_id") != source_session:
            raise ValueError("回放混合了不同协议或会话")
        if row.get("layout_hash", legacy_layout(site)) != (layout_hash or legacy_layout(site)):
            raise ValueError(f"记录与数据布局不一致，源帧 {row['frame']}")
        if previous is not None and row["frame"] <= previous:
            raise ValueError("回放帧号重复或倒退，跳转需重开会话")
        previous = row["frame"]
        if recorded:
            if i >= start and not (i - start) % stride:
                events = _recorded(row, device, lenses, recorded_clock)
                yield request(row, site, layout_hash or legacy_layout(site), device.rig_hash,
                              session_id, events, lenses), payload
            continue
        poses = device.poses(row["pose"], row["t"], row.get("commands"), row.get("parents"))
        if i < start or (i - start) % stride:
            continue
        if origin is None:
            origin = row["t"]
        source_ns = round((row["t"] - origin) * 1e9)
        events = clock.due(source_ns)
        for event in events:
            event["T_world_camera"] = poses[event["camera_id"]].tolist()
        row.update(source_ns=source_ns, gimbals=device.gimbals)
        yield request(row, site, layout_hash or legacy_layout(site), device.rig_hash,
                      session_id, events, lenses), payload


def check_native_geometry(folder, meta, *, world=None, recorded=None):
    """Verify the L1 mesh and physical organ table for a viewer or a research camera."""
    expected = {}
    bind_geometry(expected, meta)
    expected.setdefault("mesh_version", 1)  # Native revision 1 predates the mesh_version key.
    if "hall_hash" not in expected:
        raise ValueError("原生场地缺少 hall_hash")
    if world:
        bind_geometry(expected, world_geometry(world))
        layout = world["layout"]
        if (meta.get("layout_id") != layout["layout_id"] or meta.get("revision") != layout["revision"]
                or meta.get("binding_hash") != world["crop"]["binding_hash"]):
            raise ValueError("原生层布局修订或器官绑定与场地不匹配")
    if recorded is not None:
        bind_geometry(expected, recorded)
        if expected.keys() - recorded.keys():
            warnings.warn("旧回放缺少部分原生几何信息，请另核对原航次的 GLB 摘要", RuntimeWarning)
        for key in ("layout_hash", "layout_id", "binding_hash", "geometry_sha256", "organ_hash", "revision"):
            source = "layout_revision" if key == "revision" else key
            if source in recorded and key in meta and meta[key] != recorded[source]:
                raise ValueError(f"原生层 {key} 与实录不符")
    for name, key in (("geometry.bin", "geometry_sha256"), ("organs.bin", "organ_hash")):
        if sha256(folder / name) != meta[key]:
            raise ValueError(f"原生层 {name} 摘要错误")


def check_data(site, layout_hash, world=None, *, recorded=None, data=None):
    """Also require the light bake to match the verified scientific geometry."""
    data = data or os.getenv("VISUAL_SIM_UE_DATA")
    if not data:
        raise ValueError("请指定 VISUAL_SIM_UE_DATA 原生数据目录")
    folder = Path(data).expanduser() / site
    meta = json.loads((folder / "scene.json").read_text(encoding="utf-8"))
    if (meta.get("farm", site) != site or meta.get("layout_hash", legacy_layout(site)) != layout_hash):
        raise ValueError(f"{site} 原生层布局不匹配，请按本次冻结布局重新导出并烘焙")
    if "layout_hash" in meta:
        check_native_geometry(folder, meta, world=world, recorded=recorded)
        bake = json.loads((folder / "bake.json").read_text(encoding="utf-8"))
        if (bake["scene_sha256"] != sha256(folder / "scene.json")
                or bake["geometry_sha256"] != meta["geometry_sha256"]
                or bake["sha256"] != sha256(folder / "static.bin")):
            raise ValueError("UE 光照与当前几何版本不匹配")
        return dict(scene_sha256=bake["scene_sha256"], static_sha256=bake["sha256"],
                    mesh_version=meta.get("mesh_version", 1),
                    **{k: meta[k] for k in ("layout_hash", "hall_hash", "geometry_sha256", "organ_hash")},
                    **{k: meta[k] for k in ("layout_id", "revision", "binding_hash") if k in meta})


def _bounce_digest(site, native):
    """Check the same reflector fields UE consumes before it can silently fall back to direct light."""
    from .bounce import INNER_THROW, OUTER_THROW, ROOF, SURFACES

    layout = (native or {}).get("layout_hash")
    if not isinstance(layout, str) or not re.fullmatch("[0-9a-f]{64}", layout):
        raise ValueError("--bounce 需要已声明布局摘要的 L1 原生数据")
    path = Path(os.environ["VISUAL_SIM_UE_DATA"]).expanduser() / site / "bounce.json"
    raw = path.read_bytes()
    bake = json.loads(raw)
    if not isinstance(bake, dict) or any(bake.get(k) != native[k] for k in (
            "scene_sha256", "geometry_sha256", "layout_hash")):
        raise ValueError("bounce.json 与当前场景、几何或多廊布局不匹配")
    if bake.get("throw") != OUTER_THROW or bake.get("inner_throw") != INNER_THROW:
        raise ValueError("bounce.json 照射半径与科研默认值不匹配")

    def number(value):
        return type(value) in (int, float) and math.isfinite(value)

    def vector(value):
        return isinstance(value, list) and len(value) == 3 and all(map(number, value))

    lights = bake.get("lights")
    if not isinstance(lights, list) or not lights:
        raise ValueError("bounce.json 缺少反射面列表")
    for i, light in enumerate(lights):
        if (not isinstance(light, dict) or light.get("surface") not in SURFACES
                or not vector(light.get("center")) or not vector(light.get("normal")) or not any(light["normal"])
                or not all(number(light.get(k)) and light[k] > 0 for k in ("width", "height", "radius"))):
            raise ValueError(f"bounce.json 反射面 {i} 无效")
        inputs = light.get("contributors")
        if (not isinstance(inputs, list) or not inputs
                or any(not isinstance(item, dict) or type(item.get("group")) is not int
                       or not 0 <= item["group"] <= ROOF or not vector(item.get("rgb")) or min(item["rgb"]) < 0
                       for item in inputs)):
            raise ValueError(f"bounce.json 反射面 {i} 的灯组或反射系数无效")
    return hashlib.sha256(raw).hexdigest()


@contextmanager
def session(site, layout_hash, rig, sensors, output, session_id, *, port=None, observer=False, mega=None,
            world=None, recorded=None, bounce=False, opaque=False, wpo_cm=None, world_shadows=False,
            no_ssao=False, core_limit=None, direct=False):
    """Open one verified channel. A replay shares a private geometry binding with its reader."""
    from .sensor import capture_settings, viewer

    if bounce and (port is not None or observer or world is not None or recorded is None):
        raise ValueError("--bounce 仅用于本机 L1 装配回放")
    if port is None:
        native = check_data(site, layout_hash, world, recorded=recorded)
        if bounce:
            digest = _bounce_digest(site, native)
            native["bounce_sha256"] = digest
        if native:
            if settings := capture_settings(opaque, wpo_cm, no_ssao):
                native["requested_system_settings"] = settings
            if world_shadows:
                native["requested_world_shadows"] = True
            if core_limit is not None:
                native["requested_core_limit"] = core_limit
            if direct:
                native["requested_gpu_video"] = "nvenc-v1"
            if recorded is not None:
                # The streaming reader may encounter its first declaration in a later row.
                bind_geometry(recorded, native)
            write_json(output / "native.json", dict(native, mega=mega, observer=observer,
                                                     session_id=session_id, rig_hash=rig["rig_hash"]))
    lenses = select(rig, sensors)
    for key, camera in lenses.items():
        if any(camera["effects"][k] for k in ("noise_std", "rolling_shutter_s")):
            raise ValueError(f"UE 原片不支持 {key} 的噪声或滚动快门设置，请用 EGL 进行读出实验")
    snapshot = output / "camera_rig.json"
    if snapshot.exists():
        if load_rig(snapshot)["rig_hash"] != rig["rig_hash"]:
            raise ValueError("当前会话已冻结其他装配")
    else:
        save_rig(rig, snapshot)
    names = "all" if sensors == "all" else ",".join(lenses)
    with viewer(site, names, output, port, camera_rig=snapshot, observer=observer, mega=mega,
                bounce=bounce, opaque=opaque, wpo_cm=wpo_cm, world_shadows=world_shadows,
                no_ssao=no_ssao, core_limit=core_limit, direct=direct) as channel:
        mux = Multiplexer(channel.connection, site, layout_hash, rig["rig_hash"], lenses, session_id, direct=direct)
        try:
            yield mux
        finally:
            mux.close()
            write_json(output / "transport.json", mux.statistics())


class Backend:
    """SITL capture worker. The socket receiver completes each camera's own future."""

    def __init__(self, scene, rig, sensors, output, session_id, *, mega=None, opaque=False, wpo_cm=None,
                 world_shadows=False, no_ssao=False, core_limit=None, direct=False):
        self.scene, self.rig, self.sensors = scene, load_rig(rig), sensors
        self.output, self.session_id = Path(output).resolve(), session_id
        self.mega = mega
        self.opaque, self.wpo_cm = opaque, wpo_cm
        self.world_shadows = world_shadows
        self.no_ssao = no_ssao
        self.core_limit = core_limit
        self.direct = direct
        self.stack = ExitStack()

    def prepare(self):
        """Bind the scene and assembly before any exposure or mission start."""
        from ..layout import layout_hash
        from ..scene import load_scene
        from .sensor import Exposure

        world = self.scene["world"]
        self.site = site = world["crop"]["site"]
        if "layout" in world:
            self.layout = layout_hash(world["layout"])
            if self.scene["layout_hash"] != self.layout:
                raise ValueError("装配期间场地已更改，请重新导出")
        else:
            stock = load_scene("strawberry_" + site)
            if any(self.scene[k] != stock[k] for k in ("lines", "tags", "ground_z", "occluders", "background")):
                raise ValueError("单廊科研原生层与当前标记不匹配")
            self.layout = legacy_layout(site)
        self.motion = Exposure(self.scene).motion
        self.mux = self.stack.enter_context(session(site, self.layout, self.rig, self.sensors, self.output,
                                                    self.session_id, mega=self.mega, world=world,
                                                    opaque=self.opaque, wpo_cm=self.wpo_cm,
                                                    world_shadows=self.world_shadows, no_ssao=self.no_ssao,
                                                    core_limit=self.core_limit, direct=self.direct))
        return "UE Vulkan V2 NVENC" if self.direct else "UE Vulkan V2"

    def submit(self, frame, pose, t, drive, captures, gyro, *, gimbals=None):
        """Advance the entire drive prefix once, including intervals without an exposure."""
        started = time.perf_counter()
        cpu = time.thread_time()
        drive_count = 0
        for drive_count, sample in enumerate(drive, 1):
            self.motion.advance(sample)
        solved = time.perf_counter()
        solved_cpu = time.thread_time()
        row, payload = state_parts(frame, {"pose": pose, "t": t}, self.motion)
        if gimbals is not None:
            row["gimbals"] = gimbals
        packet = request(row, self.site, self.layout, self.rig["rig_hash"], self.session_id,
                         captures, self.mux.cameras)
        timing = {k: row[k] for k in ("rpm", "phase_rad", "motor_source", "plant_source_s", "max_bend_m")}
        # A dropped group can leave multiple drives to integrate. Separate actual work from time waiting for CPU.
        timing.update(drive_count=drive_count, physics_ms=(solved - started) * 1000,
                      physics_cpu_ms=(solved_cpu - cpu) * 1000, ue_pack_ms=(time.perf_counter() - solved) * 1000,
                      ue_pack_cpu_ms=(time.thread_time() - solved_cpu) * 1000)
        return self.mux.submit(packet, payload, timing)

    def close(self):
        self.stack.close()


def replay_rig(args, output):
    """Validate source identity before starting a local renderer or accepting an offline peer."""
    from uuid import uuid4

    from .replay_delivery import deliver

    rig = load_rig(args.camera_rig)
    for key, camera in select(rig, args.sensors).items():
        if any(camera["effects"][k] for k in ("delay_s", "jitter_s", "drop")):
            raise ValueError(f"离线 UE 原片采集不模拟 {key} 的链路故障，请在隔离 SITL 中设置")
    if args.replay.is_dir():
        source = Replay(args.replay, args.farm)
        layout = source.summary["layout_hash"]
    else:
        source = args.replay
        with source.open(encoding="utf-8") as file:
            layout = json.loads(next(file, "{}")).get("layout_hash", legacy_layout(args.farm))
    session_id = str(uuid4())
    # Keep validation state separate from the immutable source summary and wire packets.
    geometry = {}
    if isinstance(source, Replay):
        for key in ("layout_id", "layout_revision", "binding_hash", "geometry_sha256", "organ_hash"):
            if key in source.summary:
                geometry[key] = source.summary[key]
    # Static landmark pairs predate geometry fields in replay rows. Their hash-bound
    # plan still declares the Qt mesh revision and must agree before any render.
    if args.replay.name == "fixed.jsonl" and (plan := args.replay.with_name("plan.json")).is_file():
        metadata = json.loads(plan.read_bytes())
        if "source_sha256" in metadata and metadata["source_sha256"] != sha256(args.replay):
            raise ValueError("固定姿态记录与 plan.json 摘要不符")
        bind_geometry(geometry, metadata)
    states = samples(source, args.farm, rig, args.sensors, start=args.start, count=args.count,
                     stride=args.stride, layout_hash=layout, session_id=session_id, geometry=geometry)
    first = next(states, None)
    if first is None:
        raise ValueError("所选范围没有回放状态")
    with session(args.farm, layout, rig, args.sensors, output, session_id, port=args.port,
                 observer=args.observer, mega=args.mega, opaque=getattr(args, "opaque", False),
                 wpo_cm=getattr(args, "wpo_cm", None), world_shadows=getattr(args, "world_shadows", False),
                 no_ssao=getattr(args, "no_ssao", False),
                 core_limit=getattr(args, "core_limit", None),
                 recorded=geometry, bounce=getattr(args, "bounce", False)) as mux:
        report = deliver(mux, chain((first,), states), output)
    if isinstance(source, Replay):
        report["recorded_source"] = source.provenance()
    # Finish the reader before certifying the report. Extra replies can arrive
    # after the last expected JPEG, including while the archive drains.
    report["transport"] = mux.statistics()
    write_json(output / "delivery.json", report)
    check_delivery(report["transport"])
    return report
