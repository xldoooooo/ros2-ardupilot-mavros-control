"""Bounded JPEG handoff to the production relay, preserving source timestamps."""

import json
import queue
import threading
import time
from fractions import Fraction

import av

from .gimbal import FPS, HEIGHT, WIDTH

# Cover a measured 89-frame transport burst plus the previous 30-frame backlog.
# Only JPEG packets are queued here, never 1080p RGB buffers.
PACKET_CAPACITY = 5 * FPS
_TIMEBASE = Fraction(1, 1000)  # Matroska timestamps preserve gaps to the millisecond.


class PacketWriter:
    """Own the potentially blocking Matroska muxer on a single thread."""

    def __init__(self, root, channel, fps=FPS):
        self.fps = fps
        self.root = root
        self.channel = channel
        self.packets = queue.Queue(maxsize=PACKET_CAPACITY)
        self.error = None
        self.high_water = 0
        self.thread = threading.Thread(target=self._write, name="gimbal-mux", daemon=True)
        self.thread.start()

    def _put(self, item):
        deadline = time.monotonic() + 30
        while self.thread.is_alive() and not self.error:
            try:
                self.packets.put(item, timeout=0.25)
                return
            except queue.Full:
                # Backpressure goes to the media worker only. The physics thread
                # still drops overdue exposures explicitly at its own bounded queue.
                if time.monotonic() >= deadline:
                    self.error = TimeoutError("写入队列持续阻塞")
        raise RuntimeError(f"录像管道已中断 {self.error}")

    def send(self, number, pts, jpeg, encoded_ns):
        self._put((number, pts, jpeg, encoded_ns))
        size = self.packets.qsize()
        self.high_water = max(size, self.high_water)
        return size

    def finish(self):
        self._put(None)
        self.thread.join(timeout=30)
        if self.thread.is_alive() or self.error:
            raise RuntimeError(f"录像管道写入异常 {self.error or '超时'}")

    def _write(self):
        try:
            target = self.root / "processing.mp4"
            with (self.root / "pipe.jsonl").open("x", buffering=1) as progress, \
                    av.open(self.channel, mode="w", format="matroska") as muxer:
                stream = muxer.add_stream("mjpeg", rate=self.fps)
                stream.width, stream.height = WIDTH, HEIGHT
                stream.pix_fmt = "yuvj420p"
                stream.time_base = _TIMEBASE
                while (item := self.packets.get()) is not None:
                    number, pts, jpeg, encoded_ns = item
                    start = time.time_ns()
                    packet = av.Packet(jpeg)
                    packet.stream = stream
                    packet.pts = packet.dts = pts
                    packet.time_base = _TIMEBASE
                    muxer.mux(packet)
                    end = time.time_ns()
                    # This is visible file size, not a claim about the H.264
                    # frame currently committed by the downstream encoder.
                    size = target.stat().st_size if target.exists() else 0
                    progress.write(json.dumps({
                        "frame": number, "pts_ms": pts, "muxed_ns": end, "queue_ms": (start-encoded_ns)/1e6,
                        "write_ms": (end-start)/1e6, "mp4_bytes": size,
                    }) + "\n")
        except Exception as exc:  # noqa: BLE001 - the owner converts it to a failed delivery.
            self.error = exc
