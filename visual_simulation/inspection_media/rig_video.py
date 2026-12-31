"""Record each rig exposure once, or remux an H.264 access unit from the renderer."""

import hashlib
import io
import json
import os
import queue
import re
import threading
import time
from contextlib import closing
from fractions import Fraction
from pathlib import Path

import av
import numpy as np

from ..recording import AsyncFile, AsyncLines
from .handoff import ARCHIVE_BUFFER_S, archive_capacity, video_receipt
from .storage import _AIRCRAFT, RejectedTransfer, Storage, _decode_video

# Milliseconds are exactly representable in both the MJPEG and H.264 containers.
_TIMEBASE = Fraction(1, 1000)
# Annex B permits both three- and four-byte start codes in one access unit.
_START_CODE = re.compile(rb"\x00\x00\x00?\x01")
# These diagnostics already live in exposures.jsonl. Preserve unrecognized fields in the video index.
_EXPOSURE_DIAGNOSTICS = (
    "queued", "archive_depth", "archive_wait_s", "write_s", "render_wait_s", "render_s", "image_s", "jpeg_s",
    "physics_ms", "gpu_draw_ms", "gpu_read_ms", "shadow_ms", "lens_ms",
    "physics_cpu_ms", "ue_pack_ms", "ue_pack_cpu_ms", "ue_roundtrip_ms",
    "rpm", "phase_rad", "motor_source", "plant_source_s", "max_bend_m", "drive_count",
)


def frame_path(camera, seq):
    """Use the Feed archive convention even when adjacent cameras have equal dimensions."""
    folder = "frames" if camera["role"] == "navigation" else "rig_frames/" + camera["camera_id"]
    return f"{folder}/{seq + 1:07d}.jpeg"


def original(record, row, *, capture=False):
    """Validate one private descriptor copy. Only captures persist a transient JPEG."""
    name = Path(row["path"])
    if name.is_absolute() or ".." in name.parts:
        raise ValueError(f"曝光原片路径越界 {row['path']}")
    transient = row.get("retention") in ("events", "checkpoints")
    memory = "_jpeg" in row
    save = capture and (transient or row.get("packed"))
    # The frame path is already bound to this camera and seq in submit(). Do no
    # filesystem lookups on the hot video path, including symlink resolution.
    if not memory or save:
        path = (record / name).resolve()
        if not path.is_relative_to(record.resolve()):
            raise ValueError(f"曝光原片路径越界 {name}")
    if not memory and (transient or row.get("packed")):
        raise ValueError(f"缺少曝光原片载荷 {name}")
    payload = row.pop("_jpeg") if memory else path.read_bytes()
    check_size = memory and (row.get("retention") != "events" or "jpeg_bytes" in row)
    if (not payload.startswith(b"\xff\xd8") or not payload.endswith(b"\xff\xd9")
            or (check_size and row.get("jpeg_bytes") != len(payload))
            or hashlib.sha256(payload).hexdigest() != row["sha256"]):
        raise ValueError(f"损坏的曝光原片 {row['path']}")
    if save:
        with path.open("xb") as stream:
            stream.write(payload)
        row["saved_ns"] = time.time_ns()
    return payload


def _movie(path, camera, encoder):
    """Open the actual encoder during preflight. Never switch codecs mid-recording."""
    container = av.open(path, mode="w")
    try:
        rate = Fraction(str(camera["fps"]))
        stream = container.add_stream(encoder, rate=rate)
        stream.width, stream.height = camera["width"], camera["height"]
        stream.time_base = stream.codec_context.time_base = _TIMEBASE
        if encoder == "mjpeg":
            stream.pix_fmt = "yuvj420p"
        else:
            stream.pix_fmt = "yuv420p"
            stream.bit_rate = camera["outputs"]["bitrate_bps"]
            stream.codec_context.max_b_frames = 0
            stream.codec_context.gop_size = max(1, round(rate))
            if encoder == "h264_nvenc":
                stream.options = {"preset": "p4", "tune": "ll", "rc": "vbr", "zerolatency": "1"}
            else:
                stream.options = {"preset": "veryfast", "tune": "zerolatency"}
        stream.codec_context.open()
        return container, stream
    except BaseException:
        container.close()
        raise


def _quantiles(values):
    if not len(values):
        return None
    return dict(zip(("median", "p95", "p99", "max"), np.percentile(values, [50, 95, 99, 100]).tolist()))


def _parameter_sets(payload, keyframe):
    """Require one Annex B picture, with in-band SPS and PPS before each IDR."""
    prefix, *units = _START_CODE.split(payload)
    if prefix.strip(b"\x00") or not units or any(not n or n[0] & 0x80 for n in units):
        raise ValueError("H.264 Annex B 格式错误")
    types = [n[0] & 31 for n in units]
    slices = [i for i, kind in enumerate(types) if kind in (1, 5)]
    if not slices or any(len(units[i]) < 2 or bool(units[i][1] & 0x80) != (i == slices[0]) for i in slices):
        raise ValueError("H.264 包须包含一帧完整图像")
    if any((types[i] == 5) is not keyframe for i in slices):
        raise ValueError("H.264 关键帧标记与 IDR 不符")
    # The first slice starts at macroblock 0 (one bit). The next unsigned Exp-Golomb
    # value is slice_type, at most seven bits. Only I and P support our PTS == DTS.
    bits = units[slices[0]][1] & 0x7f
    zeros = 7 - bits.bit_length()
    if zeros > 3 or (bits >> (6 - 2 * zeros)) - 1 not in (0, 2, 5, 7):
        raise ValueError("H.264 直通只接受 I/P 帧")
    if not keyframe:
        return None
    if not {7, 8}.issubset(types[:slices[0]]):
        raise ValueError("H.264 IDR 缺少 SPS/PPS")
    return b"".join(b"\x00\x00\x00\x01" + n for n, kind in zip(units, types) if kind in (7, 8))


class Track:
    """Keep frame timing, processing and loss local to this one camera."""

    def __init__(self, root, record, session, camera):
        self.name = camera["camera_id"]
        self.camera, self.record, self.base = camera, record, root
        outputs = camera["outputs"]
        self.direct = camera.get("direct_video") is True
        if self.direct and (not outputs["record"] or outputs["codec"] != "h264"):
            raise ValueError(f"{self.name} 显卡直通需要 H.264 录像")
        self.root = (root / "cameras" / outputs["path"]).resolve()
        if not self.root.is_relative_to(root / "cameras") or self.root == root / "cameras":
            raise ValueError(f"媒体目录越界 {self.root}")
        self.root.mkdir(parents=True)
        self.archive = Storage(self.root, session, None, fps=camera["fps"], camera=camera)
        self.pts = self.archive.pts
        self.interval, self.receipts, self.latency = [], [], []
        self.monotonic_arrivals = []
        self.start_ns = self.last_seq = None
        self.movie = self.stream = self.decoder = self.error = None
        self.video = self.output = None
        self.frames = self.root / "frames.jsonl"
        self.stats = {"frames_path": self.relative(self.frames), "written": 0, "decoded": 0, "jpeg_bytes": 0,
                      "video_path": None, "video_sha256": None, "output_mode": camera["output_mode"],
                      "encoder": None, "codec": outputs["codec"], "fps": camera["fps"],
                      "width": camera["width"], "height": camera["height"],
                      "queue_capacity": archive_capacity(camera), "queue_peak": 0, "overload": 0}
        if outputs["record"]:
            try:
                self._prepare(outputs)
            except BaseException:
                if self.output:
                    self.output.close()
                self.archive.close()
                raise
        self.queue = queue.Queue(maxsize=self.stats["queue_capacity"])
        self.worker = threading.Thread(target=self._run, name=f"record-{self.name}", daemon=True)
        self.worker.start()

    def _prepare(self, outputs):
        """The direct path only needs an MP4 sink. Its first IDR supplies the stream header."""
        if outputs["codec"] == "mjpeg":
            self.video = self.root / "processing.mkv"
            self.movie, self.stream = _movie(self.video, self.camera, "mjpeg")
        else:
            self.video = self.root / "processing.mp4"
            self.stats["bitrate_bps"] = outputs["bitrate_bps"]
            # Keep only compressed output here. Muxer seeks drain the prefix before patching MP4.
            capacity = max(1024 * 1024, outputs["bitrate_bps"] * ARCHIVE_BUFFER_S // 8)
            self.output = AsyncFile(self.video, capacity=capacity)
            if self.direct:
                self.movie = av.open(self.output, mode="w", format="mp4")
                self.stats.update(encoder="h264_nvenc", direct_video=True, h264_bytes=0)
                return
            self.decoder = av.CodecContext.create("mjpeg", "r")
            try:
                self.movie, self.stream = _movie(self.output, self.camera, "h264_nvenc")
            except (ValueError, RuntimeError, av.error.FFmpegError) as exc:
                message = f"{self.name} NVENC 不可用，改用同分辨率 H.264 软件编码，CPU 占用可能升高 · {exc}"
                print(message, flush=True)
                self.stats["encoder_warning"] = message
                self.movie, self.stream = _movie(self.output, self.camera, "libx264")
        self.stats["encoder"] = self.stream.codec_context.name

    def relative(self, path):
        return str(Path(path).relative_to(self.base))

    def submit(self, row):
        if row["path"] != frame_path(self.camera, row["seq"]):
            raise ValueError(f"{self.name} 原片路径与曝光不符 {row['path']}")
        if self.error:
            return
        try:
            self.queue.put_nowait(row)
            self.stats["queue_peak"] = max(self.stats["queue_peak"], self.queue.qsize())
        except queue.Full:
            self.stats["overload"] += 1

    def _run(self):
        try:
            with closing(AsyncLines(self.frames)) as index:
                if self.decoder and self.camera["role"] == "navigation" and self.camera["fps"] >= 60:
                    self._pipeline(index)
                else:
                    while (row := self.queue.get()) is not None:
                        self._append(row, index)
                if self.decoder:
                    for packet in self.stream.encode(None):
                        self.movie.mux(packet)
        except Exception as exc:  # noqa: BLE001 - report at landing without stopping other cameras.
            self.error = exc
        finally:
            if self.movie:
                try:
                    self.movie.close()
                except Exception as exc:  # noqa: BLE001 - retain the first encoder error.
                    self.error = self.error or exc
            if self.output:
                try:
                    self.output.close()
                except (RuntimeError, OSError) as exc:
                    self.error = self.error or exc
                self.stats["mux_writer"] = self.output.stats()
            self.movie = self.stream = self.decoder = None

    def _pipeline(self, index):
        """Overlap two JPEG decodes during bursts. Only this thread owns the encoder and index."""
        from collections import deque
        from concurrent.futures import ThreadPoolExecutor

        decoders = iter((self.decoder, av.CodecContext.create("mjpeg", "r")))
        local = threading.local()

        def prepare(row):
            if not hasattr(local, "decoder"):
                local.decoder = next(decoders)
                local.converter = av.video.reformatter.VideoReformatter()
            return self._read(row, local.decoder, local.converter)

        pending = deque()
        with ThreadPoolExecutor(max_workers=2, thread_name_prefix=f"jpeg-{self.name}") as pool:
            while True:
                row = self.queue.get()
                if row is not None:
                    pending.append((row, pool.submit(prepare, row)))
                # Bound decoded pixels independently of the archive backlog. Never wait for a partner frame.
                while pending and (len(pending) == 2 or row is None or self.queue.empty()):
                    sample, job = pending.popleft()
                    self._append(sample, index, job)
                    del sample, job  # A completed future owns its full YUV frame until released.
                if row is None:
                    return

    def _read(self, row, decoder, converter=None):
        """Verify original bytes and dimensions before any pixel conversion."""
        row = dict(row)  # Capture and video can consume this exposure in parallel.
        payload = original(self.record, row)
        frame = None
        if decoder is not None:
            frame, = decoder.decode(av.Packet(payload))
            if (frame.width, frame.height) != self.archive.size:
                raise ValueError(f"{self.name} JPEG 分辨率不符")
            if converter is not None:
                # Match the implicit PyAV H.264 conversion, including the source JPEG range.
                frame = converter.reformat(frame, format="yuv420p")
        return row, payload, frame

    def _mux_h264(self, row, pts):
        """Keep compressed bytes intact. Only the final independent verifier decodes pictures."""
        row = dict(row)
        payload = row.pop("_h264", None)
        if (not video_receipt(row) or not isinstance(payload, bytes)
                or row["h264_bytes"] != len(payload) or hashlib.sha256(payload).hexdigest() != row["h264_sha256"]):
            raise ValueError(f"{self.name} H.264 曝光载荷或摘要不符")
        if "_jpeg" in row:
            original(self.record, row)
        elif row["jpeg_bytes"]:
            raise ValueError(f"{self.name} 无原片的曝光仍声明 JPEG")
        header = _parameter_sets(payload, row["keyframe"])
        if self.stream is None:
            if not header:
                raise ValueError(f"{self.name} H.264 录像首帧必须是 IDR")
            # Only parameter sets enter the template. Disable picture probing and supply
            # the frozen geometry. opaque=True copies the descriptor without an encoder.
            width, height = self.archive.size
            options = {"framerate": str(self.camera["fps"]), "video_size": f"{width}x{height}",
                       "pixel_format": "yuv420p", "fflags": "+noparse+nofillin", "skip_frame": "all", "threads": "1"}
            with av.open(io.BytesIO(header), format="h264", options=options) as source:
                template, = source.streams.video
                if not template.codec_context.extradata:
                    raise ValueError(f"{self.name} 无法读取 H.264 参数集")
                self.stream = self.movie.add_stream_from_template(template, opaque=True)
            self.stream.time_base = _TIMEBASE
            self.header = header
        elif header and header != self.header:
            raise ValueError(f"{self.name} H.264 录像中途修改 SPS/PPS")
        packet = av.Packet(payload)
        packet.stream = self.stream
        packet.pts = packet.dts = pts
        packet.duration = max(1, round(1000 / self.camera["fps"]))
        packet.time_base = _TIMEBASE
        packet.is_keyframe = row["keyframe"]
        self.movie.mux(packet)
        self.stats["h264_bytes"] += len(payload)
        return row

    def _append(self, row, index, job=None):
        """Reorder before this boundary. Preserve source gaps in the actual video."""
        seq, exposure = row["seq"], row["exposure_ns"]
        if (row["camera_id"] != self.name or (row["width"], row["height"]) != self.archive.size
                or (self.last_seq is not None and seq <= self.last_seq)):
            raise ValueError(f"{self.name} 曝光编号、通道或像素尺寸不符")
        if self.start_ns is None:
            self.start_ns = exposure
        pts = round((exposure - self.start_ns) / 1_000_000)
        if self.pts and pts <= self.pts[-1]:
            raise ValueError(f"{self.name} 曝光时间倒退或重复")
        if self.direct:
            row = self._mux_h264(row, pts)
        else:
            row, payload, frame = job.result() if job is not None else self._read(row, self.decoder)
            row["jpeg_bytes"] = len(payload)
            if self.decoder:
                frame.pts, frame.time_base = pts, _TIMEBASE
                for encoded in self.stream.encode(frame):
                    self.movie.mux(encoded)
            elif self.movie:
                packet = av.Packet(payload)
                packet.stream = self.stream
                packet.pts = packet.dts = pts
                packet.time_base = _TIMEBASE
                self.movie.mux(packet)
        self.pts.append(pts)
        self.last_seq = seq
        self.interval.append(exposure)
        self.receipts.append(row["arrival_ns"])
        if "arrival_mono_ns" in row:
            self.monotonic_arrivals.append(row["arrival_mono_ns"])
        # Current camera lanes measure this across monotonic samples. Older inputs use Unix time.
        latency = row["latency_s"] * 1e3 if "latency_s" in row else (row["arrival_ns"] - row["sample_ns"]) / 1e6
        self.latency.append(latency)
        self.stats["written"] += 1
        self.stats["jpeg_bytes"] += row["jpeg_bytes"]
        row.update(pts_ms=pts, video_submit_ns=time.time_ns())
        for key in _EXPOSURE_DIAGNOSTICS:
            row.pop(key, None)
        index.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")

    def stop(self):
        """Drain once, retaining the original timing across finish and close."""
        started = time.monotonic()
        while self.worker.is_alive():
            try:
                self.queue.put(None, timeout=0.2)
                break
            except queue.Full:
                continue
        self.worker.join()
        self.stats.setdefault("drain_ms", (time.monotonic() - started) * 1000)

    def finish(self, metadata, counts, *, lanes=1, corrupt=False):
        """Decode before ingestion. A missing required slot cannot yield a successful round."""
        self.stop()
        s = self.stats
        s.update(counts, missing=counts["expected"] - s["written"], latency_ms=_quantiles(self.latency))
        if self.pts:
            s.update(first_exposure_ns=self.start_ns, last_exposure_ns=self.interval[-1],
                     first_arrival_ns=min(self.receipts), last_arrival_ns=max(self.receipts),
                     first_pts_ms=self.pts[0], last_pts_ms=self.pts[-1])
        if len(self.pts) >= 2:
            intervals = np.diff(self.interval) / 1e6
            arrivals = self.monotonic_arrivals
            if len(arrivals) != len(self.receipts):
                arrivals = self.receipts
            wall_ms = np.diff(np.sort(arrivals)) / 1e6
            s.update(source_interval_ms=_quantiles(intervals), max_gap_ms=float(intervals.max()),
                     arrival_interval_ms=_quantiles(wall_ms),
                     source_hz=1000 / float(intervals.mean()),
                     effective_hz=1000 / float(wall_ms.mean()) if wall_ms.mean() > 0 else None)
        if self.error:
            raise RuntimeError(str(self.error)) from self.error
        if not self.pts:
            raise ValueError("未收到本轮曝光")
        if self.video:
            started = time.monotonic()
            with self.video.open("rb") as stream:
                os.fsync(stream.fileno())
            synced = time.monotonic()
            s["fsync_ms"] = (synced - started) * 1000
            s["decoded"] = _decode_video(self.video, self.pts, self.archive.size, s["codec"], lanes)
            decoded = time.monotonic()
            s["decode_ms"] = (decoded - synced) * 1000
            if corrupt:
                from ..recording import sha256

                s["original_sha256"] = sha256(self.video)
                fragment = self.root / ("received" + self.video.suffix)
                with self.video.open("rb") as src, fragment.open("xb") as dst:
                    dst.write(src.read(32))
                try:
                    _decode_video(fragment, self.pts, self.archive.size, s["codec"])
                except av.error.InvalidDataError as exc:
                    raise RejectedTransfer("云台录像接收残片不可解码") from exc
                raise ValueError("未能复现录像残片拒收")
            meta = dict(metadata, camera_id=self.name, output_mode=s["output_mode"])
            if s["missing"]:
                meta.update(state="incomplete", error=f"{self.name} 缺失 {s['missing']} 帧")
            archive = self.archive
            key = archive.store.register_processed(self.video, _AIRCRAFT, archive.session, meta)
            item = archive._publish(key)
            s.update(video_path=self.relative(item["path"]), video_sha256=item["processed_sha256"],
                     video_bytes=item["processed_size"], video_ready_ns=time.time_ns(),
                     ingest_ms=(time.monotonic() - decoded) * 1000)
        if s["missing"] or s["duplicates"] or s["wrong_route"]:
            raise ValueError(f"缺失 {s['missing']}，重复 {s['duplicates']}，误路 {s['wrong_route']}")

    def close(self):
        self.stop()
        self.archive.close()
