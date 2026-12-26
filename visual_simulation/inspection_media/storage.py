"""Private camera feed, production rectification, ingestion and file verification."""

import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.parse import quote

import av
import cv2
import yaml

from video_service.media_store import MediaStore, atomic_json, file_hash

from .gimbal import FPS, HEIGHT, WIDTH, Gimbal
from .pipe import PACKET_CAPACITY, PacketWriter

_AIRCRAFT = "sitl"


class RejectedTransfer(RuntimeError):
    """The verifier rejected a deliberately truncated transfer."""


def _verify_rejected_video(root, summary, track=None):
    """Check sender hash and length, then reproduce the receiver's decode failure."""
    suffix = ".mkv" if track and track["codec"] == "mjpeg" else ".mp4"
    original, fragment = root / ("processing" + suffix), root / ("received" + suffix)
    expected = (track or summary["timings"])["original_sha256"]
    with original.open("rb") as stream:
        if not (fragment.stat().st_size == 32 < original.stat().st_size
                and fragment.read_bytes() == stream.read(32) and file_hash(original) == expected
                and "接收残片不可解码" in summary["error"] and summary["rejected_transfer_only"]):
            raise ValueError("录像残片、原片摘要或拒绝原因不符")
    try:
        with av.open(str(fragment)) as stream:
            next(stream.decode(video=0), None)
    except av.error.InvalidDataError:
        return original
    raise ValueError("未复现录像接收残片解码失败")


def _verify_rejected_photo(root, summary, point):
    """Check the actual rejected inbox and its link to the last capture."""
    bad, = (root / "inbox" / _AIRCRAFT).glob("*.json")
    transfer = json.loads(bad.read_text())
    if not ("Payload size or SHA-256 mismatch" in summary["error"]
            and transfer["metadata"]["command_id"] == summary["command_id"]
            and str(transfer["metadata"]["point_no"]) == str(point)
            and transfer["size"] > bad.with_suffix(".jpg").stat().st_size):
        raise ValueError("缺少末图入库失败及实际残片证据")


def _decode_video(video, timestamps, size=(WIDTH, HEIGHT), codec=None, lanes=1):
    """Check the actual file before registration, including all decoded PTS."""
    with av.open(str(video)) as source:
        stream, = source.streams.video
        if codec == "h264":
            # NVENC produces single-slice frames. Share frame-level decoding
            # across the simultaneous post-flight verification jobs.
            stream.thread_type = "AUTO"
            cpus = len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else os.cpu_count() or 1
            stream.codec_context.thread_count = max(1, cpus // lanes)
        if codec and stream.codec_context.name != codec:
            raise RuntimeError(f"录像编码不符 {stream.codec_context.name}，应为 {codec}")
        count = 0
        for frame, pts in zip(source.decode(stream), timestamps, strict=True):
            if (frame.width, frame.height) != size or frame.pts is None:
                raise RuntimeError("云台录像尺寸或时间轴与曝光记录不符")
            actual = frame.pts * frame.time_base * 1000
            if (actual if codec else round(actual)) != pts:
                raise RuntimeError("云台录像尺寸或时间轴与曝光记录不符")
            count += 1
        if not count:
            raise RuntimeError("云台录像没有可解码帧")
    return count


class Storage:
    """Own a unique media root, with no network publication or saved camera profile."""

    def __init__(self, root, session, world, sensor=None, fps=FPS, *, camera=None):
        self.fps = fps
        self.root, self.session = root, session
        self.camera = camera
        lens = root / "intrinsics.yaml"
        if camera is None:
            self.sensor = sensor or Gimbal(world)
            intrinsics = self.sensor.intrinsics()
        else:
            # The rig supplies actual output pixels and their effective calibration.
            intrinsics = {"image_width": camera["width"], "image_height": camera["height"],
                          "distortion_model": "plumb_bob", "output_mode": camera["output_mode"],
                          "camera_matrix": {"data": [x for row in camera["K"] for x in row]},
                          "distortion_coefficients": {"data": camera["D"]}}
        self.size = (intrinsics["image_width"], intrinsics["image_height"])
        lens.write_text(yaml.safe_dump(intrinsics), encoding="utf8")
        self.store = MediaStore(root, 0, lens)
        self.timeline = None if camera else (root / "gimbal.jsonl").open("x", encoding="utf8", buffering=1)
        self.inbox = root / "inbox" / _AIRCRAFT
        self.inbox.mkdir()
        self.encoder = self.writer = None
        self.pts = []
        self.start = None
        self.inventory = []
        self.timings = {"packet_capacity": PACKET_CAPACITY, "packet_high_water": 0}
        self.photos = ThreadPoolExecutor(max_workers=1, thread_name_prefix="gimbal-photo")
        if sensor is not None:
            self._start()

    def _start(self):
        """Keep the camera stream on an inherited pipe into the CPU relay."""
        with (self.root / "relay.log").open("xb") as log:
            self.encoder = subprocess.Popen(
                [sys.executable, "-m", "visual_simulation.inspection_media.relay", str(self.root), str(self.fps)],
                stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
            )

    def frame(self, sample):
        """Use the same MJPEG packet as the original photo and video source."""
        if self.encoder is None:
            self._start()
        if self.writer is None:
            self.writer = PacketWriter(self.root, self.encoder.stdin, self.fps)
        started = time.perf_counter()
        if hasattr(self.sensor, "factory"):
            self.sensor.factory.inputs = sample.pop("drive", [])
        if hasattr(self.sensor, "expose"):
            # UE returns a JPEG. The video and photo must retain exactly these bytes.
            jpeg, visible = self.sensor.expose(sample["frame"], sample["pose"], sample["t"])
            rendered = time.perf_counter()
        else:
            image, visible = self.sensor.render(sample["pose"], sample.get("t", 0.0))
            rendered = time.perf_counter()
            ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not ok:
                raise RuntimeError("云台 JPEG 编码失败")
        if self.start is None:
            self.start = sample["source_s"]
        pts = round((sample["source_s"] - self.start) * 1000)
        if self.pts and pts <= self.pts[-1]:
            raise ValueError("云台原始时间倒退")
        encoded = time.perf_counter()
        encoded_ns = time.time_ns()
        size = self.writer.send(sample["frame"], pts, jpeg, encoded_ns)
        self.pts.append(pts)
        sample.update(pts_ms=pts, visible=visible, render_ms=(rendered-started)*1000,
                      jpeg_ms=(encoded-rendered)*1000, jpeg_bytes=jpeg.nbytes,
                      packet_queue=size, queue_put_ms=(time.perf_counter()-encoded)*1000,
                      encoded_ns=encoded_ns, total_ms=(time.perf_counter()-started)*1000)
        if hasattr(self.sensor, "gpu_times"):
            sample.update(self.sensor.gpu_times)
            self.timings["renderer"] = self.sensor.factory.renderer
        self.timeline.write(json.dumps(sample) + "\n")
        return jpeg

    def photo(self, metadata, jpeg, *, defer=False, corrupt=False):
        """Verify the original via the real inbox, then process and verify the output."""
        key = f"photo-{metadata['sequence']}"
        path = self.inbox / (key + ".jpg")
        started = time.perf_counter()
        path.write_bytes(jpeg)
        filename = key + "-" + quote(metadata["photo_no"], safe="") + ".jpg"
        atomic_json(path.with_suffix(".json"), {"id": key, "aircraft_id": _AIRCRAFT,
                    "session_id": self.session, "kind": "photo", "metadata": metadata,
                    "original_filename": filename, "filename": path.name, "size": path.stat().st_size,
                    "sha256": file_hash(path)})
        if corrupt:
            # A truncated transfer must be rejected by the actual inbox verifier.
            with path.open("r+b") as original:
                original.truncate(memoryview(jpeg).nbytes // 2)
        result = self.store.ingest_pending()
        if result != [{"id": key, "state": "ingested"}]:
            if (corrupt and len(result) == 1 and result[0].get("state") == "error"
                    and result[0].get("error") == "Payload size or SHA-256 mismatch"):
                raise RejectedTransfer(f"云台照片入库失败 {key}: {result[0]['error']}")
            raise RuntimeError(f"云台照片入库失败 {key}: {result}")
        timing = {"ingest_ms": (time.perf_counter()-started)*1000}
        self.timings.setdefault("photos", {})[key] = timing
        if defer:
            return self.store.get(key)
        return self.process_photo(key)

    def process_photo(self, key):
        """Publish a verified original after the requested processing delay."""
        started = time.perf_counter()
        if self.camera:
            # Preserve the requested raw or rectified projection. Running the
            # legacy alpha-zero rectifier here would change even a zero-D K.
            original = Path(self.store.get(key)["original_path"])
            staged = self.root / "staging" / original.name
            shutil.copyfile(original, staged)
            self.store.register_processed(staged, _AIRCRAFT, self.session, {"variant": "experiment"},
                                          kind="image", record_id=key)
        else:
            self.store.process_pending()
        result = self._publish(key)
        self.timings["photos"][key].update(process_ms=(time.perf_counter()-started)*1000,
                                          ready_ns=time.time_ns())
        return result

    def _publish(self, key):
        record = self.store.get(key)
        filename = self.store.public_url(record)
        if not filename or record["state"] not in {"ready", "incomplete"}:
            raise RuntimeError(record.get("error") or "无可下载成品")
        path = self.root / "public" / filename
        if record["kind"] == "image":
            image = cv2.imread(str(path))
            if image is None or image.shape[1::-1] != self.size:
                raise RuntimeError("云台照片不可读")
        record.update(ftp_path="/" + filename, processed_sha256=file_hash(path))
        self.inventory.append(record)
        return record

    def finalize(self, metadata, drops, *, corrupt=False):
        """Check every decoded PTS, including missing frames. Never fill a gap."""
        if not self.encoder or not self.pts:
            raise RuntimeError("未收到本轮云台帧")
        started = time.perf_counter()
        self.writer.finish()
        self.timings["packet_high_water"] = self.writer.high_water
        self.encoder.stdin.close()
        if self.encoder.wait(timeout=30):
            raise RuntimeError("云台录像处理失败，见 relay.log")
        video = self.root / "processing.mp4"
        drained = time.perf_counter()
        with video.open("rb") as stream:
            os.fsync(stream.fileno())
        synced = time.perf_counter()
        if corrupt:
            # Preserve and validate the sender copy. Only the new local
            # received file loses its media packets and index.
            _decode_video(video, self.pts)
            self.timings["original_sha256"] = file_hash(video)
            with video.open("rb") as src, (self.root / "received.mp4").open("xb") as dst:
                dst.write(src.read(32))
            video = self.root / "received.mp4"
        try:
            _decode_video(video, self.pts)
        except av.error.InvalidDataError as exc:
            if corrupt:
                raise RejectedTransfer("云台录像接收残片不可解码") from exc
            raise
        if drops:
            metadata.update(state="incomplete", error=f"云台缺失 {drops} 帧")
        decoded = time.perf_counter()
        key = self.store.register_processed(video, _AIRCRAFT, self.session, metadata)
        record = self._publish(key)
        self.timings.update(relay_drain_ms=(drained-started)*1000, video_fsync_ms=(synced-drained)*1000,
                            video_decode_ms=(decoded-synced)*1000, video_ready_ns=time.time_ns(),
                            video_ingest_ms=(time.perf_counter()-decoded)*1000,
                            video_bytes=record["processed_size"])
        return record

    def close(self):
        self.photos.shutdown()
        if self.encoder and self.encoder.poll() is None:
            self.encoder.kill()
            self.encoder.wait()
        if self.encoder:
            self.encoder.stdin.close()
        if self.timeline:
            self.timeline.close()
        self.store.close()
