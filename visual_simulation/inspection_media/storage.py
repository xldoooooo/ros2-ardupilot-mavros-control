"""Private camera feed, production rectification, ingestion and file verification."""

import json
import subprocess
import sys
import time
from fractions import Fraction
from urllib.parse import quote

import av
import cv2
import yaml

from video_service.media_store import MediaStore, atomic_json, file_hash

from .gimbal import FPS, HEIGHT, WIDTH, Gimbal

# Matroska timestamps preserve gaps at millisecond precision.
_TIMEBASE = Fraction(1, 1000)
_AIRCRAFT = "sitl"


class Storage:
    """Own a unique media root, with no network publication or saved camera profile."""

    def __init__(self, root, session, world):
        self.root, self.session = root, session
        self.sensor = Gimbal(world)
        lens = root / "intrinsics.yaml"
        lens.write_text(yaml.safe_dump(self.sensor.intrinsics()), encoding="utf8")
        self.store = MediaStore(root, 0, lens)
        self.timeline = (root / "gimbal.jsonl").open("x", encoding="utf8", buffering=1)
        self.inbox = root / "inbox" / _AIRCRAFT
        self.inbox.mkdir()
        self.encoder = self.muxer = None
        self.pts = []
        self.start = None
        self.inventory = []

    def _start(self):
        """Keep the camera stream on an inherited pipe into the CPU relay."""
        with (self.root / "relay.log").open("xb") as log:
            self.encoder = subprocess.Popen(
                [sys.executable, "-m", "visual_simulation.inspection_media.relay", str(self.root)],
                stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
            )
        self.muxer = av.open(self.encoder.stdin, mode="w", format="matroska")
        self.stream = self.muxer.add_stream("mjpeg", rate=FPS)
        self.stream.width, self.stream.height = WIDTH, HEIGHT
        self.stream.pix_fmt = "yuvj420p"
        self.stream.time_base = _TIMEBASE

    def frame(self, sample):
        """Use the same MJPEG packet as the original photo and video source."""
        if self.encoder is None:
            self._start()
        started = time.perf_counter()
        image, visible = self.sensor.render(sample["pose"])
        rendered = time.perf_counter()
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
        if not ok:
            raise RuntimeError("云台 JPEG 编码失败")
        if self.start is None:
            self.start = sample["source_s"]
        pts = round((sample["source_s"] - self.start) * 1000)
        if self.pts and pts <= self.pts[-1]:
            raise ValueError("云台原始时间倒退")
        packet = av.Packet(jpeg)
        packet.stream = self.stream
        packet.pts = packet.dts = pts
        packet.time_base = _TIMEBASE
        self.muxer.mux(packet)
        self.pts.append(pts)
        sample.update(pts_ms=pts, visible=visible, render_ms=(rendered-started)*1000,
                      encoded_ns=time.time_ns(), total_ms=(time.perf_counter()-started)*1000)
        self.timeline.write(json.dumps(sample) + "\n")
        return jpeg

    def photo(self, metadata, jpeg):
        """Verify the original via the real inbox, then process and verify the output."""
        key = f"photo-{metadata['sequence']}"
        path = self.inbox / (key + ".jpg")
        path.write_bytes(jpeg)
        filename = key + "-" + quote(metadata["photo_no"], safe="") + ".jpg"
        atomic_json(path.with_suffix(".json"), {"id": key, "aircraft_id": _AIRCRAFT,
                    "session_id": self.session, "kind": "photo", "metadata": metadata,
                    "original_filename": filename, "filename": path.name, "size": path.stat().st_size,
                    "sha256": file_hash(path)})
        if self.store.ingest_pending() != [{"id": key, "state": "ingested"}]:
            raise RuntimeError(f"云台照片入库失败 {key}")
        self.store.process_pending()
        return self._publish(key)

    def _publish(self, key):
        record = self.store.get(key)
        filename = self.store.public_url(record)
        if not filename or record["state"] not in {"ready", "incomplete"}:
            raise RuntimeError(record.get("error") or "无可下载成品")
        path = self.root / "public" / filename
        if record["kind"] == "image":
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (HEIGHT, WIDTH):
                raise RuntimeError("云台照片不可读")
        record.update(ftp_path="/" + filename, processed_sha256=file_hash(path))
        self.inventory.append(record)
        return record

    def finalize(self, metadata, drops):
        """Check every decoded PTS, including missing frames. Never fill a gap."""
        if not self.encoder or not self.pts:
            raise RuntimeError("未收到本轮云台帧")
        self.muxer.close()
        self.muxer = None
        self.encoder.stdin.close()
        if self.encoder.wait(timeout=30):
            raise RuntimeError("云台录像处理失败，见 relay.log")
        video = self.root / "processing.mp4"
        with av.open(str(video)) as source:
            count = 0
            for frame, pts in zip(source.decode(video=0), self.pts, strict=True):
                if ((frame.width, frame.height) != (WIDTH, HEIGHT)
                        or round(frame.pts * frame.time_base * 1000) != pts):
                    raise RuntimeError("云台录像尺寸或时间轴与曝光记录不符")
                count += 1
            if count == 0:
                raise RuntimeError("云台录像没有可解码帧")
        if drops:
            metadata.update(state="incomplete", error=f"云台缺失 {drops} 帧")
        key = self.store.register_processed(video, _AIRCRAFT, self.session, metadata)
        return self._publish(key)

    def close(self):
        try:
            if self.muxer:
                self.muxer.close()
        finally:
            if self.encoder and self.encoder.poll() is None:
                self.encoder.kill()
                self.encoder.wait()
            if self.encoder:
                self.encoder.stdin.close()
            self.timeline.close()
            self.store.close()
