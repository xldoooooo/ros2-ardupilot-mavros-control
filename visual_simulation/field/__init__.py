"""Timestamped playback of source footage. No ROS or GUI dependencies."""

from __future__ import annotations

import csv
from pathlib import Path
from threading import RLock

import numpy as np

# Use the archived excerpt. Leave the original segments and calibration profiles untouched.
DEFAULT_FLIGHT = Path(
    "~/scq/aircraft-evidence/downcam-20261221-S5x3xb/20261221T034159Z/flight.mkv"
).expanduser()


class FlightReplay:
    """Read source frames in presentation order using CSV or stream timestamps."""

    def __init__(self, path=None, csv_path=None):
        """Index by presentation timestamp. Ignore nominal frame rates even for MJPEG."""
        import av

        self.path = Path(path or DEFAULT_FLIGHT).expanduser()
        sidecar = self.path.with_name(self.path.stem + "-frames.csv")
        self.csv_path = Path(csv_path).expanduser() if csv_path else sidecar
        self._lock = RLock()
        self._next = None
        self._frames = None
        self._rows = []
        self._container = av.open(str(self.path))
        try:
            if not self._container.streams.video:
                raise ValueError(f"{self.path} 没有视频轨道")
            self._stream = self._container.streams.video[0]
            self._base = self._stream.time_base
            if csv_path or self.csv_path.exists():
                with self.csv_path.open(encoding="utf-8-sig", newline="") as source:
                    self._rows = list(csv.DictReader(source))
                try:
                    indices = [int(row["frame_0based"]) for row in self._rows]
                    pts_ms = np.array([int(row["pts_ms"]) for row in self._rows], dtype=np.int64)
                except (KeyError, TypeError, ValueError, OverflowError) as error:
                    raise ValueError(f"{self.csv_path} 需要整数列 frame_0based 和 pts_ms") from error
                if any(index != i for i, index in enumerate(indices)):
                    raise ValueError("CSV frame_0based 必须从 0 连续编号")
                self._pts = np.rint(pts_ms / (1000 * float(self._base))).astype(np.int64)
                self.times = pts_ms / 1000
            else:
                # MP4 B-frames are stored in decode order, which can differ from display order.
                pts = sorted(p.pts for p in self._container.demux(self._stream) if p.pts is not None)
                self._pts = np.array(pts, dtype=np.int64)
                self.times = self._pts * float(self._base)
            if not len(self._pts) or np.any(np.diff(self._pts) <= 0):
                raise ValueError("无可用视频帧或 PTS 重复、倒退")
            self.times -= self.times[0]
        except BaseException:
            self.close()
            raise

    def __len__(self):
        return len(self.times)

    def _check(self, index):
        if not 0 <= index < len(self):
            raise IndexError(index)

    def metadata(self, index):
        """Return the source timestamps and the original CSV columns when present."""
        self._check(index)
        record = self._rows[index].copy() if self._rows else {}
        record.update(
            frame_0based=int(index),
            pts=int(self._pts[index]),
            time_base=str(self._base),
            time_s=float(self.times[index]),
        )
        return record

    def read(self, index):
        """Return this exact frame as BGR, failing visibly on a missing timestamp."""
        self._check(index)
        with self._lock:
            if self._container is None:
                raise ValueError("录像已关闭")
            target = int(self._pts[index])
            if self._next != index:
                self._container.seek(target, stream=self._stream, backward=True)
                self._frames = self._container.decode(self._stream)
            self._next = None
            for frame in self._frames:
                if frame.pts == target:
                    self._next = index + 1
                    return frame.to_ndarray(format="bgr24")
                if frame.pts is not None and frame.pts > target:
                    break
            raise ValueError(f"原片缺少帧 {index}，PTS={target} × {self._base}")

    def close(self):
        with self._lock:
            self._frames = None
            if self._container is not None:
                self._container.close()
                self._container = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
