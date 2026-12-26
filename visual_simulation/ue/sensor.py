"""Loopback UE sensor requests for offline replay and the isolated SITL worker.
A single viewer owns both projections. The command and odometry paths never
wait on this transport. Only original JPEGs cross into the vision pipeline.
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
from ..inspection_media.gimbal import Gimbal, _plate
from ..scene import load_scene
from .bridge import SITES, replay_packets, state_packet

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


@contextmanager
def viewer(site, sensors, output, port=None):
    """Launch Linux Vulkan or wait for an explicitly requested loopback replay peer."""
    with socket.create_server(("127.0.0.1", port or 0), backlog=1) as server:
        address = server.getsockname()[1]
        process = None
        try:
            if port is None:
                if not os.getenv("VISUAL_SIM_UE") or not os.getenv("VISUAL_SIM_UE_DATA"):
                    raise ValueError("需要本机 VISUAL_SIM_UE 和 VISUAL_SIM_UE_DATA")
                executable = Path(os.environ["VISUAL_SIM_UE"]).expanduser().resolve(strict=True)
                data = Path(os.environ["VISUAL_SIM_UE_DATA"]).expanduser().resolve(strict=True)
                if not (data / site / "scene.json").is_file():
                    raise FileNotFoundError(f"请先导出 {site} 到 {data}")
                args = [str(executable), "-vulkan", "-RenderOffscreen", "-unattended", "-nosound",
                        "-NoSplash", "-Research", f"-Farm={site}", f"-Sensors={sensors}",
                        f"-FarmData={data}", f"-StatePort={address}", f"-FarmOutput={output}",
                        f"-abslog={output / 'ue.log'}"]
                if os.getuid() == 0:
                    # SITL is PID 1 as mapped root. Keep its private network and drop
                    # namespace privileges for Unreal, restoring the host user's UID.
                    from ..sitl.isolation import check_namespace

                    check_namespace()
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
            with connection:
                server.close()
                channel = Channel(connection)
                with channel.stream:
                    yield channel
        finally:
            if process:
                try:
                    code = process.wait(timeout=VIEWER_EXIT_GRACE_S)
                except subprocess.TimeoutExpired:
                    print(f"警告 · UE 关闭超过 {VIEWER_EXIT_GRACE_S} 秒，将终止该渲染进程", flush=True)
                    process.kill()
                    code = process.wait()
                (output / "ue.rc").write_text(f"{code}\n")
                if code:
                    print(f"警告 · UE 进程退出码 {code}，请检查 {output / 'ue.log'}", flush=True)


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

    def __init__(self, scene, lens, output, dual):
        super().__init__(scene, lens)
        self.output = output
        self.dual = dual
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
        self.channel = self.stack.enter_context(viewer(site, "both" if self.dual else "down", self.output))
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
        # White number panel inside each physical print, excluding the blue banner.
        self.templates = {item["id"]: cv2.resize(cv2.cvtColor(_plate(item["id"])[84:283, 12:338],
                                                              cv2.COLOR_BGR2GRAY), (50, 31))
                          for item in scene["world"]["targets"]}

    def _request(self, packet):
        self.channel.send_bytes(packet)
        return self.channel.recv_bytes(MAX_JPEG)

    def expose(self, number, pose, t):
        data, self.gpu_times = self.factory.capture("gimbal", number, pose, t, self._request)
        gray = cv2.resize(_decode(data, "gimbal"), None, fx=.25, fy=.25, interpolation=cv2.INTER_AREA)
        self.gpu_times["visible_method"] = "image_template"
        return np.frombuffer(data, np.uint8), self.visible(gray)

    def visible(self, gray):
        """Score actual printed digits in the image, without projected target truth."""
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_OTSU)
        found = self._plates(gray, mask)
        if not found:
            # Specular wash can put the whole panel above Otsu's split. The
            # LED-facing panel retained its border at levels 229..251 in JPEG.
            found = self._plates(gray, cv2.inRange(gray, 235, 255))
        return found

    def _plates(self, gray, mask):
        """Rectify convex panels and check the actual ink against the same templates."""
        found = {}
        dst = np.float32([[0, 0], [49, 0], [49, 30], [0, 30]])
        for contour in cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]:
            if cv2.contourArea(contour) < 50 * 31 / 4:
                continue  # Less than half of the reference's linear resolution.
            quad = cv2.approxPolyDP(contour, cv2.arcLength(contour, True) * 0.025, True).reshape(-1, 2)
            if len(quad) != 4 or not cv2.isContourConvex(quad):
                continue
            center = quad.mean(axis=0)
            x, y = (quad - center).T
            pixels = np.float32(quad[np.argsort(np.arctan2(y, x))])
            patch = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(pixels, dst), (50, 31))
            scores = {n: cv2.matchTemplate(patch, ref, cv2.TM_CCOEFF_NORMED)[0, 0]
                      for n, ref in self.templates.items()}
            best = max(scores, key=scores.get)
            # The ten baseline prints scored 0.65..0.90, unrelated quads at most 0.03.
            if scores[best] > 0.5:
                found[best] = (center * 4).tolist()
        return found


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


def main():
    """Exercise a sample stream independently of Qt, SITL, the mission stack and ROS."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, required=True, help="配对 jsonl 与 bin，输入 jsonl 路径")
    parser.add_argument("--farm", choices=SITES, default="fuyang")
    parser.add_argument("--sensors", choices=(*SIZES, "both"), default="both")
    parser.add_argument("--start", type=int, default=0, help="起始源行，从 0 计")
    parser.add_argument("--stride", type=int, default=1, help="相机按 N 个源状态曝光一次")
    parser.add_argument("--count", type=int, help="每相机最多回传张数，默认到文件末尾")
    parser.add_argument("--port", type=int, help="手动连接至回环端口，省略则启动本机 UE")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.start < 0 or args.stride < 1 or (args.count is not None and args.count < 1):
        parser.error("无效的源行或曝光范围")
    if args.port is not None and not 0 < args.port <= 65535:
        parser.error("端口须为 1 至 65535")
    try:
        if not args.replay.is_file() or not args.replay.with_suffix(".bin").is_file():
            raise FileNotFoundError("回放文件不全")
        output = args.output.resolve()
        output.mkdir(parents=True, exist_ok=True)
        if any(output.iterdir()):
            raise FileExistsError(f"输出目录非空 {output}")
        with viewer(args.farm, args.sensors, output, args.port) as channel:
            summary = replay(channel, args.replay, args.farm, args.sensors, output,
                             start=args.start, count=args.count, stride=args.stride)
        print(json.dumps(summary, indent=2))
    except (ValueError, OSError, RuntimeError, KeyError) as exc:
        parser.error(f"UE 图像回读失败  {exc}")


if __name__ == "__main__":
    main()
