"""Loopback UE sensor requests for offline replay and the isolated SITL worker.
A single viewer owns all projections. The command and odometry paths never
wait on this transport. The shared navigation feed can also use pre-encode mono8.
"""

import argparse
import json
import os
import socket
import struct
import subprocess
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from itertools import islice
from pathlib import Path

import cv2
import numpy as np

from ..camera import Renderer, load_camera
from ..factory import checked_asset
from ..factory.rig import Motion, Rig
from ..inspection_media.gimbal import Gimbal, PlateReader
from ..scene import load_scene
from .bridge import LOCAL_VIEWER_FLAGS, SITES, replay_packets, state_packet
from .StrawberrySim.Source import storage_guard

# One complete JPEG per request. A corrupt length must not trigger a multi-GB allocation.
REPLY = struct.Struct("<II")  # exposure number, JPEG byte count
MAX_JPEG = 16 * 1024 * 1024
SIZES = {"down": (1920, 1200), "gimbal": (1920, 1080)}  # Native width and height.
# Cold Vulkan teardown took 27 s on the RTX 3080, after the last JPEG was delivered.
VIEWER_EXIT_GRACE_S = 60


def _header(packet):
    size, = struct.unpack_from("<I", packet)
    return json.loads(packet[4:4 + size])


def _read_reply(stream, frame):
    """Exact-length buffered reads handle TCP segmentation, including the header."""
    header = stream.read(REPLY.size)
    if len(header) != REPLY.size:
        raise ConnectionError("UE 在回传图像头前断开")
    number, size = REPLY.unpack(header)
    if number != frame or not 0 < size <= MAX_JPEG:
        raise ValueError(f"UE 回包异常，期望帧 {frame}，收到 {number}，长度 {size}")
    data = stream.read(size)
    if len(data) != size or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        raise ValueError(f"UE 第 {frame} 帧 JPEG 不完整")
    return data


def _decode(data, sensor):
    gray = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.shape[::-1] != SIZES[sensor]:
        raise ValueError(f"UE {sensor} 图像解码失败或分辨率错误")
    return gray


class Channel:
    """Serialize each round trip so independently clocked sensors can share a viewer."""

    def __init__(self, connection):
        self.connection = connection
        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        connection.settimeout(30)
        self.stream = connection.makefile("rb")
        self.lock = threading.Lock()

    def request(self, packet):
        with self.lock:
            try:
                self.connection.sendall(packet)
                return _read_reply(self.stream, _header(packet)["frame"])
            except (OSError, ValueError):
                # A lost reply invalidates stream framing. Do not consume it as another exposure.
                self.stream.close()
                self.connection.close()
                raise

    def forward(self, pipe):
        """Serve only binary gimbal samples over a private inherited local pipe."""
        with pipe:
            try:
                while True:
                    packet = pipe.recv_bytes()
                    if _header(packet)["sensor"] != "gimbal":
                        raise ValueError("云台管道镜头不符")
                    pipe.send_bytes(self.request(packet))
            except EOFError:
                return


def capture_settings(opaque, wpo_cm, no_ssao=False):
    """Only allow explicit local capture overrides. Never forward arbitrary INI text."""
    if type(opaque) is not bool or (wpo_cm is not None and (type(wpo_cm) is not int or wpo_cm <= 0)):
        raise ValueError("需要布尔值 --opaque 和正整数 --wpo-cm")
    # Native room, crop and print surfaces are opaque or masked. The rig hides the aircraft glass.
    settings = {"r.TranslucentLightingVolume": 0} if opaque else {}
    if wpo_cm is not None:
        # Restrict ray-traced geometry updates only. Raster motion still uses the full plant state.
        settings["r.RayTracing.Geometry.StaticMeshes.WPO.CullingRadius"] = wpo_cm
    if type(no_ssao) is not bool:
        raise ValueError("--no-ssao 必须为布尔值")
    if no_ssao:
        # Leave the ray-traced direct shadows and the complete deformation table intact.
        settings["r.AmbientOcclusionLevels"] = 0
    return settings


def _capture_user_dir(output, overrides):
    """UE rewrites Engine.ini on exit. Isolate it and keep the original request with the recording."""
    user = output.resolve() / "ue-user"
    user.mkdir()
    config = user / "Saved/Config/Linux"
    config.mkdir(parents=True)
    settings = "[SystemSettings]\n" + "".join(f"{key}={value}\n" for key, value in overrides.items())
    # Legacy single-aisle runs do not write native.json. Keep the request for those runs too.
    (user / "requested-Engine.ini").write_text(settings, encoding="utf-8")
    (config / "Engine.ini").write_text(settings, encoding="utf-8")
    return f"-UserDir={user}"


@contextmanager
def viewer(site, sensors, output, port=None, *, camera_rig=None, observer=False, mega=None, bounce=False,
           opaque=False, wpo_cm=None, world_shadows=False, no_ssao=False, core_limit=None, direct=False):
    """Launch Linux Vulkan or wait for an explicitly requested loopback replay peer."""
    overrides = capture_settings(opaque, wpo_cm, no_ssao)
    if direct:
        if port is not None or observer or not camera_rig:
            raise ValueError("UE 直通录像仅支持本机科研装配")
        encoder = Path(__file__).resolve().parents[1] / "local/ue-nvenc/libFarmNvenc.so"
        if not encoder.is_file():
            raise FileNotFoundError("缺少 UE 直通库，请运行 bash visual_simulation/ue/nvenc/build.sh")
    if core_limit is not None and (type(core_limit) is not int or core_limit <= 0
                                   or port is not None or observer or not camera_rig):
        raise ValueError("--core-limit 仅用于本机装配科研成像，须为正整数")
    if type(world_shadows) is not bool:
        raise ValueError("--world-shadows 必须为布尔值")
    if (overrides or world_shadows) and (port is not None or observer or not camera_rig or mega is None):
        raise ValueError("--opaque、--wpo-cm、--world-shadows 和 --no-ssao 仅适用于本机 --camera-rig 和 --mega，不能同时观察")
    with socket.create_server(("127.0.0.1", port or 0), backlog=1) as server:
        address = server.getsockname()[1]
        isolated = port is None and os.getuid() == 0
        process = connection = None
        failure = None
        try:
            if port is None:
                if not os.getenv("VISUAL_SIM_UE") or not os.getenv("VISUAL_SIM_UE_DATA"):
                    raise ValueError("需要本机 VISUAL_SIM_UE 和 VISUAL_SIM_UE_DATA")
                executable = Path(os.environ["VISUAL_SIM_UE"]).expanduser().resolve(strict=True)
                data = Path(os.environ["VISUAL_SIM_UE_DATA"]).expanduser().resolve(strict=True)
                if not (data / site / "scene.json").is_file():
                    raise FileNotFoundError(f"请先导出 {site} 到 {data}")
                args = [str(executable), "-vulkan", "-RenderOffscreen", "-unattended", "-nosound",
                        "-NoSplash", *LOCAL_VIEWER_FLAGS, f"-Farm={site}", f"-Sensors={sensors}",
                        f"-FarmData={data}", f"-StatePort={address}", f"-FarmOutput={output}",
                        f"-abslog={output / 'ue.log'}"]
                if not observer:
                    args.append("-Research")
                if direct:
                    args.extend(("-FarmNvenc", f"-FarmNvencLib={encoder}"))
                if mega is not None:
                    args.extend(("-Mega", f"-LightDownsample={mega}"))
                if world_shadows:
                    args.append("-WorldShadows")
                if core_limit is not None:
                    # Size UE's worker pool only. Do not pin CPUs or alter SITL/ROS scheduling.
                    args.append(f"-corelimit={core_limit}")
                if overrides:
                    args.append(_capture_user_dir(output, overrides))
                if bounce:
                    args.extend(("-Bounce", "-BedOcclusion", "-FloorOcclusion"))
                if camera_rig:
                    args.append(f"-CameraRig={camera_rig}")
                (output / "options.txt").write_text("\n".join(args[1:]) + "\n", encoding="utf-8")
                if isolated:
                    # SITL is PID 1 as mapped root. Keep its private network and drop
                    # namespace privileges for Unreal, restoring the host user's UID.
                    from ..sitl.isolation import check_namespace, check_stop

                    check_namespace()
                    check_stop()
                    uid = Path("/proc/self/uid_map").read_text().split()[1]
                    gid = Path("/proc/self/gid_map").read_text().split()[1]
                    args = ["unshare", f"--map-user={uid}", f"--map-group={gid}", "--", *args]
                with (output / "ue-stdout.log").open("xb") as log:
                    process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                               stdin=subprocess.DEVNULL)
                server.settimeout(1)
            print(f"等待 UE {sensors} 连接 127.0.0.1:{address}", flush=True)
            while True:
                try:
                    connection, _ = server.accept()
                    break
                except TimeoutError:
                    if process.poll() is not None:
                        raise RuntimeError(f"UE 在连接前退出，见 {output / 'ue-stdout.log'}")
                    if isolated:
                        # Mission.wait cannot observe a stop until the sensor is ready.
                        check_stop()
            with connection:
                server.close()
                channel = Channel(connection)
                with channel.stream:
                    yield channel
        finally:
            if process:
                if isolated and connection is None and process.poll() is None:
                    # No accepted channel exists yet to signal EOF to this child.
                    server.close()
                    process.terminate()
                try:
                    code = process.wait(timeout=VIEWER_EXIT_GRACE_S)
                except subprocess.TimeoutExpired:
                    print(f"警告 · UE 关闭超过 {VIEWER_EXIT_GRACE_S} 秒，将终止该渲染进程", flush=True)
                    process.kill()
                    code = process.wait()
                (output / "ue.rc").write_text(f"{code}\n")
                if code:
                    # Linux Shipping can disable -abslog. Always retain the actual child's stdout.
                    log = "ue.log" if (output / "ue.log").is_file() else "ue-stdout.log"
                    failure = f"UE 进程退出码 {code}，请检查 {output / log}"
                    print(f"警告 · {failure}", flush=True)
        # Do not replace the original connection error or an explicit stop during startup.
        if failure:
            raise RuntimeError(failure)
        if bounce:
            # Some builds log a failed bake but still return success and direct-only images.
            for path in (output / "ue.log", output / "ue-stdout.log"):
                if path.is_file():
                    with path.open("rb") as log:
                        if any(b"Using direct light only" in line for line in log):
                            raise RuntimeError(f"UE 未使用反射烘焙，回放仅有直射光，请检查 {path}")


class Exposure:
    """Consume the complete causal drive prefix, including samples between exposures."""

    def __init__(self, scene):
        world = scene["world"]
        self.site = world["crop"]["site"]
        rig = Rig(checked_asset(world, "hall"), world["origin"])
        self.motion = Motion(world, rig)
        self.inputs = []
        self.renderer = "UE Vulkan"

    def capture(self, name, number, pose, t, request):
        """Bind the exposure pose to the last available plant state on the source clock."""
        start = time.perf_counter()
        for sample in self.inputs:
            self.motion.advance(sample)
        self.inputs = []
        solved = time.perf_counter()
        packet = state_packet(self.site, number, {"pose": pose, "t": t}, self.motion, sensor=name)
        sent = time.perf_counter()
        data = request(packet)
        received = time.perf_counter()
        # Reuse the exact values packed for UE, including the pre-exposure solver time.
        header = _header(packet)
        metrics = {key: header[key] for key in ("rpm", "phase_rad", "motor_source", "plant_source_s", "max_bend_m")}
        metrics.update(physics_ms=(solved-start)*1000, ue_pack_ms=(sent-solved)*1000,
                       ue_roundtrip_ms=(received-sent)*1000)
        return data, metrics


class Downcam(Renderer):
    """The isolated feed owns the UE process and preserves existing geometric annotations."""

    def __init__(self, scene, lens, output, dual, *, mega=None):
        super().__init__(scene, lens)
        self.output = output
        self.dual = dual
        self.mega = mega
        self.hide = False
        self.stack = ExitStack()

    def prepare(self):
        """Do not project a changed camera or physical map using the stock exported model."""
        lens = load_camera("refresh")
        if (np.any(self.camera["D"]) or (self.camera["width"], self.camera["height"]) != SIZES["down"]
                or any(not np.allclose(self.camera[k], lens[k]) for k in ("K", "T_fcu_camera"))):
            raise ValueError("UE 下视需要 refresh 原生分辨率、内外参与零残余畸变")
        site = self.scene["world"].get("crop", {}).get("site")
        if site not in SITES:
            raise ValueError("UE 传感器需要富阳或建德草莓场景")
        stock = load_scene("strawberry_" + site)
        if (any(self.scene[k] != stock[k] for k in ("lines", "tags", "ground_z", "occluders", "background"))
                or any(self.scene["world"].get(k) != stock["world"].get(k)
                       for k in ("boxes", "crop", "targets", "cameras", "stabilization", "quality"))):
            raise ValueError("UE 场景与导出的厂房或印刷层不匹配")
        self.factory = Exposure(self.scene)
        self.channel = self.stack.enter_context(viewer(site, "both" if self.dual else "down", self.output,
                                                       mega=self.mega))
        return self.factory.renderer

    def gimbal_pipe(self, context):
        pipe, child = context.Pipe()
        threading.Thread(target=self.channel.forward, args=(pipe,), name="ue-gimbal", daemon=True).start()
        return child

    def expose(self, number, pose, t):
        if self.hide:
            raise ValueError("UE 暂不支持隐藏 Tag")
        data, self.gpu_times = self.factory.capture("down", number, pose, t, self.channel.request)
        return data

    def jpeg(self, pose, *, effects, seed, t, timing, frame):
        """Validate on the existing asynchronous worker and retain the exact wire bytes."""
        start = time.perf_counter()
        _decode(frame, "down")
        timing.update(image_s=time.perf_counter() - start, jpeg_s=0.0)
        return frame

    def close(self):
        self.stack.close()


class SideCamera(Gimbal):
    """Send independent exposure poses to the same renderer through the media pipe."""

    def __init__(self, scene, channel):
        super().__init__(scene["world"])
        self.factory = Exposure(scene)
        self.channel = channel
        self.reader = PlateReader(scene["world"]["targets"])

    def _request(self, packet):
        self.channel.send_bytes(packet)
        return self.channel.recv_bytes(MAX_JPEG)

    def expose(self, number, pose, t):
        data, self.gpu_times = self.factory.capture("gimbal", number, pose, t, self._request)
        gray = cv2.resize(_decode(data, "gimbal"), None, fx=.25, fy=.25, interpolation=cv2.INTER_AREA)
        self.gpu_times["visible_method"] = "image_template"
        return np.frombuffer(data, np.uint8), self.visible(gray)

    def visible(self, gray):
        return self.reader.visible(gray)


def _summary(rows):
    """Separate delivery cadence, request time and lag against the original playback clock."""
    def distribution(samples):
        if not len(samples):
            return None
        return dict(zip(("median", "p95", "p99", "max"), np.percentile(samples, [50, 95, 99, 100])))

    intervals = np.diff([r["received_ns"] for r in rows]) * 1e-6
    return dict(frames=len(rows), effective_hz=1000 / intervals.mean() if intervals.size else None,
                interval_ms=distribution(intervals),
                **{key: distribution([r[key] for r in rows])
                   for key in ("roundtrip_ms", "latency_ms", "queue_ms", "validate_ms", "write_ms")})


def _archive(output, row, jpeg):
    """Validate in parallel with the next request, without re-encoding the JPEG."""
    started = time.monotonic_ns()
    _decode(jpeg, row["sensor"])
    validated = time.monotonic_ns()
    with (output / f"{row['sensor']}_{row['frame']:06d}.jpg").open("xb") as out:
        out.write(jpeg)
    saved = time.monotonic_ns()
    row.update(saved_ns=saved, queue_ms=(started-row["received_ns"])*1e-6,
               validate_ms=(validated-started)*1e-6, write_ms=(saved-validated)*1e-6)
    return row


def replay(channel, source, site, sensors, output, *, start=0, count=None, stride=1):
    """Pace offline image requests without deleting late samples or filling gaps."""
    names = tuple(SIZES) if sensors == "both" else (sensors,)
    streams = [replay_packets(source, site, sensor=name) for name in names]
    records = {name: [] for name in names}
    stop = None if count is None else start + count * stride
    first = None
    pending = deque()

    def record():
        row = pending.popleft().result()
        records[row["sensor"]].append(row)
        log.write(json.dumps(row) + "\n")

    with (output / "delivery.jsonl").open("x", buffering=1) as log, ThreadPoolExecutor(len(names)) as pool:
        for pair in islice(zip(*streams, strict=True), start, stop, stride):
            if first is None:
                first, epoch = pair[0][0], time.monotonic_ns()
            due = epoch + round((pair[0][0] - first) * 1e9)
            delay = due - time.monotonic_ns()
            if delay > 0:
                time.sleep(delay * 1e-9)
            for name, (t, packet) in zip(names, pair, strict=True):
                frame = _header(packet)["frame"]
                sent = time.monotonic_ns()
                jpeg = channel.request(packet)
                received = time.monotonic_ns()
                row = {"sensor": name, "frame": frame, "t": t, "due_ns": due, "sent_ns": sent,
                       "received_ns": received, "jpeg_bytes": len(jpeg),
                       "roundtrip_ms": (received-sent)*1e-6, "latency_ms": (received-due)*1e-6}
                pending.append(pool.submit(_archive, output, row, jpeg))
                if len(pending) >= 2 * len(names):  # One outstanding and one arriving batch.
                    record()
        while pending:
            record()
    if first is None:
        raise ValueError("选择范围没有可用状态")
    summary = {name: _summary(rows) for name, rows in records.items()}
    (output / "delivery.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def _replay_size(args):
    """Budget one JPEG per selected camera and state before starting the renderer."""
    from ..cameras.schema import load_rig, select
    from ..capacity import _JPEG_BPP

    if args.count:
        count = args.count
    else:
        if args.replay.is_dir():
            rows = json.loads((args.replay / "summary.json").read_bytes())["state_count"]
        else:
            with args.replay.open("rb") as source:
                rows = sum(1 for _ in source)
        count = len(range(args.start, rows, args.stride))
    if args.camera_rig:
        cameras = select(load_rig(args.camera_rig), args.sensors)
        pixels = sum(c["width"] * c["height"] for c in cameras.values())
    else:
        pixels = sum(w * h for name, (w, h) in SIZES.items() if args.sensors in (name, "both"))
    return count * (pixels * _JPEG_BPP["ue"] + 4096) + 64 * 2**20


def main():
    """Exercise a sample stream independently of Qt, SITL, the mission stack and ROS."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, required=True,
                        help="配对的 jsonl 路径，或 ue.record 导出的分卷目录（需 --camera-rig）")
    parser.add_argument("--farm", choices=SITES, default="fuyang")
    parser.add_argument("--camera-rig", help="协议 2 的装配文件或预设，例如 04")
    parser.add_argument("--sensors", help="旧版 down/gimbal/both，装配模式 all 或逗号分隔的实例 ID")
    parser.add_argument("--observer", action="store_true", help="同时绘制主视角，单独统计并发负载")
    parser.add_argument("--opaque", action="store_true",
                        help="本机无半透明受光物的装配回放，跳过半透明光照体积更新")
    parser.add_argument("--wpo-cm", type=int, help="本机装配回放的光追形变半径，范围外动态阴影可能变化")
    parser.add_argument("--world-shadows", action="store_true",
                        help="本机 MegaLights 直接追踪场景几何，跳过屏幕空间追踪")
    parser.add_argument("--no-ssao", action="store_true", help="本机装配回放关闭屏幕空间环境光遮蔽")
    parser.add_argument("--core-limit", type=int, help="本机装配科研成像，按指定核数分配 UE 工作线程")
    parser.add_argument("--bounce", action="store_true", help="仅本机 L1 装配回放，检查并启用旁置反射烘焙和遮挡")
    parser.add_argument("--mega", nargs="?", const=0, type=int, choices=(0, 1, 2),
                        help="本机 MegaLights 光照网格，0 原网格，1 横向二分，2 双向二分。相机分辨率不变")
    parser.add_argument("--start", type=int, default=0, help="起始源行，从 0 计")
    parser.add_argument("--stride", type=int, default=1, help="每 N 个源状态取一个，实录保持原始时隙")
    parser.add_argument("--count", type=int, help="按步长选取的源行数，跨卷连续计数")
    parser.add_argument("--port", type=int, help="手动连接至回环端口，省略则启动本机 UE")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.core_limit is not None and (args.core_limit <= 0 or not args.camera_rig or args.port is not None or args.observer):
        parser.error("--core-limit 需要本机 --camera-rig 和正整数，不能同时观察")
    if args.wpo_cm is not None and args.wpo_cm <= 0:
        parser.error("--wpo-cm 必须为正整数，单位 cm")
    if args.opaque or args.wpo_cm is not None or args.world_shadows or args.no_ssao:
        if not args.camera_rig or args.mega is None or args.port is not None or args.observer:
            parser.error("--opaque、--wpo-cm、--world-shadows 和 --no-ssao 需要本机 --camera-rig 和 --mega，不能同时观察")
    if args.bounce and (not args.camera_rig or args.port is not None or args.observer):
        parser.error("--bounce 仅用于本机 --camera-rig 回放，不支持 --port 或 --observer")
    args.sensors = args.sensors or ("all" if args.camera_rig else "both")
    if not args.camera_rig and args.sensors not in (*SIZES, "both"):
        parser.error("多实例 ID 或 all 需要 --camera-rig")
    if args.start < 0 or args.stride < 1 or (args.count is not None and args.count < 1):
        parser.error("无效的源行或曝光范围")
    if args.port is not None and not 0 < args.port <= 65535:
        parser.error("端口须为 1 至 65535")
    if args.port is not None and (args.mega is not None or args.observer):
        parser.error("手动接收端需在 UE 启动参数中配置光照和观察窗")
    try:
        if args.replay.is_dir():
            if not args.camera_rig:
                raise ValueError("分卷回放需要 --camera-rig，不能使用旧双路协议")
        elif not args.replay.is_file() or not args.replay.with_suffix(".bin").is_file():
            raise FileNotFoundError("回放文件不全")
        elif not args.camera_rig:
            with args.replay.open(encoding="utf-8") as source:
                if {"captures", "protocol_version", "rig_hash"} & json.loads(next(source, "{}")).keys():
                    raise ValueError("多实例记录需要 --camera-rig，不能使用旧双路协议")
        output = args.output.resolve()
        with storage_guard.reserve([(output, _replay_size(args))]):
            output.mkdir(parents=True, exist_ok=True)
            if any(output.iterdir()):
                raise FileExistsError(f"输出目录非空 {output}")
            if args.camera_rig:
                from .multicam import replay_rig

                summary = replay_rig(args, output)
            else:
                with viewer(args.farm, args.sensors, output, args.port, observer=args.observer, mega=args.mega) as channel:
                    summary = replay(channel, args.replay, args.farm, args.sensors, output,
                                     start=args.start, count=args.count, stride=args.stride)
        print(json.dumps(summary, indent=2))
    except (ValueError, TypeError, OSError, RuntimeError, KeyError) as exc:
        parser.error(f"UE 图像回读失败  {exc}")


if __name__ == "__main__":
    main()
