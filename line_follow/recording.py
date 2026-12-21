"""Opt-in copy of the selected UVC JPEG packets. No second camera or codec."""
import csv
import logging
import os
from pathlib import Path
from queue import Empty, Full, Queue
import shutil
from threading import Event, Thread
import time

_LOG = logging.getLogger(__name__)
_RESERVE = 5 * 1024**3  # Keep room for telemetry, system logs and temporary files.


class Recording:
    """Bound memory and shed video before slowing down line observations."""

    def __init__(self, root, until):
        self.root = root
        self.until = until
        self.pending = Queue(maxsize=8)
        self.done = Event()
        self.lost = 0
        self.thread = Thread(target=self._write, daemon=True, name="line-record")
        self.thread.start()

    def offer(self, jpeg, stamp, mono, sequence, sent):
        if self.done.is_set():
            return
        if time.time() >= self.until:
            self.done.set()
            return
        try:
            self.pending.put_nowait((jpeg, stamp, mono, sequence, sent, self.lost))
        except Full:
            self.lost += 1

    def close(self):
        self.done.set()
        self.thread.join(timeout=.12)  # Parent retires the worker after 300 ms.

    def _write(self):
        """Index only fully written frames so an abrupt shutdown leaves a usable prefix."""
        try:
            folder = self.root / f"line-{time.time_ns()}-{os.getpid()}"
            folder.mkdir()
            with (folder / "flight.mjpeg").open("xb", buffering=0) as video, (
                folder / "frames.csv"
            ).open("x", newline="", buffering=1) as index:
                rows = csv.writer(index, lineterminator="\n")
                rows.writerow(("stamp_ns", "mono_ns", "sequence", "offset", "bytes", "sent", "lost"))
                _LOG.warning("巡线同流录像已启动 %s", folder)
                count = 0
                while not self.done.is_set() or not self.pending.empty():
                    try:
                        jpeg, stamp, mono, sequence, sent, lost = self.pending.get(timeout=.04)
                    except Empty:
                        continue
                    if count % 30 == 0 and shutil.disk_usage(folder).free < _RESERVE:
                        raise OSError("可用空间不足 5 GiB")
                    offset = video.tell()
                    if video.write(jpeg) != len(jpeg):
                        raise OSError("MJPEG 写入不完整")
                    rows.writerow((stamp, mono, sequence, offset, len(jpeg), int(sent), lost))
                    count += 1
        except Exception as exc:
            _LOG.warning("巡线录像停止，视觉处理继续 (%s)", exc)
        finally:
            self.done.set()
            if self.lost:
                _LOG.warning("巡线录像队列满，丢弃 %d 帧", self.lost)


def requested():
    """Read a local, expiring opt-in once per camera session."""
    try:
        root = Path.home() / "recordings"
        until = int((root / "line-follow.until").read_text().strip())
        if time.time() < until:
            return Recording(root, until)
    except FileNotFoundError:
        pass
    except (OSError, RuntimeError, ValueError) as exc:
        _LOG.warning("无法启动巡线录像，视觉处理继续 (%s)", exc)
    return None
