"""Replay a frozen assembly's JPEGs and movies on the common exposure clock.

The navigation channel stays in the existing algorithm view. A pair of
selectable channels follows it without duplicating either media or detections.
"""

from __future__ import annotations

import json
import os
from bisect import bisect_right, insort_right
from fractions import Fraction
from math import isfinite
from operator import itemgetter
from pathlib import Path
from threading import Lock

from PySide6.QtCore import QSignalBlocker, QTimer, Signal
from PySide6.QtWidgets import QFrame, QVBoxLayout

from ..camera_rig import ExposureClock, cameras
from ..experiment import RIG_RETENTION
from ..field import FlightReplay
from ..inspection_media import handoff
from ..recording import sha256
from ..replay import exposure_time_matches, same_exposure
from ..review_inputs import indexed, rows, shared_video
from .image_view import CameraView
from .ui import button, combo, details, label, panel, row

READ_ERRORS = (ImportError, KeyError, OSError, ValueError, TypeError, IndexError, AttributeError)


def _entries(path, offset=None):
    """Use the batch's frozen offsets, or tail complete lines of the live index."""
    live = offset is not None
    offset = offset or 0
    cached = indexed(path)
    if cached is not None:
        end = path.stat().st_size
        if offset < end:
            for start, row in cached:
                if start >= offset:
                    yield start, end, row
        return
    with path.open("rb") as stream:
        stream.seek(offset)
        for line in stream:
            if live and not line.endswith(b"\n"):
                break
            start, offset = offset, offset + len(line)
            yield start, offset, line


class ExposureMovie:
    """Map the actual camera sequence to its recorded PTS, with no nominal-rate resampling."""

    def __init__(self, folder, stream, inspection, index):
        self.path = index.path(stream["video_path"], folder)
        self.direct = index.direct
        self.digest = stream["video_sha256"]
        self.frames = index.path(stream["frames_path"], folder)
        self.start = inspection.get("start_t", float("-inf"))
        self.end = inspection.get("end_t", float("inf"))
        # Recording starts after the round opens and can stop before landing.
        self.first_seq, self.last_seq = stream.get("first_seq"), stream.get("last_seq")
        if (any(n is not None and (type(n) is not int or n < 0) for n in (self.first_seq, self.last_seq))
                or self.first_seq is not None and self.last_seq is not None and self.first_seq > self.last_seq):
            raise ValueError("录像曝光序号范围无效")
        self.lock = Lock()
        self.video = self.error = None

    def _open(self):
        """Only the camera's decoding worker reads or hashes a full recording."""
        decoded = shared_video(self.path)
        if (decoded.digest if decoded else sha256(self.path)) != self.digest:
            raise ValueError(f"录像摘要不符  {self.path.name}")
        self.offsets = {}
        for start, _, entry in _entries(self.frames):
            sample = json.loads(entry) if isinstance(entry, bytes) else entry
            seq = sample["seq"]
            if not self.offsets:
                self.first_ns = sample["exposure_ns"]
            if seq in self.offsets:
                raise ValueError(f"录像索引重复曝光 #{seq}")
            self.offsets[seq] = start
        self.video = FlightReplay(self.path)
        self.pts = {}
        for i in range(len(self.video)):
            meta = self.video.metadata(i)
            stamp = round(meta["pts"] * Fraction(meta["time_base"]) * 1000)
            if stamp in self.pts:
                raise ValueError(f"录像 PTS 重复 {stamp} ms")
            self.pts[stamp] = i

    def read(self, frame):
        with self.lock:
            if not self.video and not self.error:
                try:
                    self._open()
                except READ_ERRORS as exc:
                    self.error = str(exc)
            if self.error:
                raise ValueError(self.error)
            if frame["seq"] not in self.offsets:
                raise ValueError(f'录像缺少曝光 #{frame["seq"]}')
            with self.frames.open("rb") as stream:
                stream.seek(self.offsets[frame["seq"]])
                sample = json.loads(stream.readline())
            if (not same_exposure(sample, frame) or handoff.video_packet(sample, self.direct) is None
                    or self.direct and sample["jpeg_bytes"] != frame["jpeg_bytes"]):
                raise ValueError("录像索引与原曝光身份不符")
            pts = sample["pts_ms"]
            if pts not in self.pts or pts != round((sample["exposure_ns"] - self.first_ns) / 1e6):
                raise ValueError(f"录像缺少 PTS {pts} ms")
            pixels = self.video.read(self.pts[pts])
            if pixels.shape[1::-1] != (frame["width"], frame["height"]):
                raise ValueError("录像像素尺寸与装配不符")
            return pixels

    def close(self):
        if self.video:
            self.video.close()


class ExposureIndex:
    """Store cursor keys and byte offsets only. Rows can arrive out of time order."""

    def __init__(self, record):
        self.record = record
        self.root = record.path.resolve()
        options = record.manifest["experiment"]
        self.rig_hash = options["camera_rig"]["rig_hash"]
        self.plan_hash = record.manifest["scene"].get("inspection_plan", {}).get("plan_hash")
        self.cameras = cameras(options["camera_rig"], options.get("sensors", "all"))
        self.clock = ExposureClock(self.cameras)
        self.retention = options.get("rig_retention", "full")
        # Live previews and comparison records have no loaded round summary.
        self.direct = handoff.direct_video(options, options)
        self.event_only = self.retention in ("events", "checkpoints")
        self.movies = {name: [] for name in self.cameras}
        self.session = record.manifest.get("rig_pipeline", {}).get("session_id")
        self.rows = {name: [] for name in self.cameras}
        self.offsets = {}
        self.events = {}

    def path(self, relative, folder=None):
        result = ((folder or self.root) / relative).resolve()
        if Path(relative).is_absolute() or not result.is_relative_to(self.root):
            raise ValueError(f"多路媒体路径越出当前记录  {relative}")
        return result

    def refresh(self, source="exposures.jsonl", channel=None):
        path = self.path(source)
        if channel is None and not path.exists():
            return
        problem = None
        for start, offset, entry in _entries(path, self.offsets.get(path, 0)):
            self.offsets[path] = offset
            try:
                data = json.loads(entry) if isinstance(entry, bytes) else entry
                name = data["camera_id"]
                if name not in self.rows or channel and channel != name:
                    raise ValueError(f"曝光索引错路  {name}")
                if not isfinite(data["t"]) or type(data["seq"]) is not int or data["seq"] < 0:
                    raise ValueError(f"{name} 曝光时间或序号错误")
                if self.session is None:
                    self.session = data["session_id"]
            except (KeyError, ValueError, TypeError) as exc:
                # An incomplete final row is retried. A broken row cannot hide later channels.
                if problem is None:
                    problem = f"{path.name} +{start}  {exc}"
                continue
            item = (data["t"], data["seq"], path, start)
            rows = self.rows[name]
            if not rows or rows[-1] < item:
                rows.append(item)
            else:
                insort_right(rows, item)
        if problem:
            raise ValueError(problem)

    def _receipt(self, camera, frame):
        """Identify a stored JPEG, a recording packet or a navigation-only sample."""
        mode = frame.get("retention", "full")
        if mode == "navigation":
            name = camera["camera_id"]
            windows = ((movie.first_seq, movie.last_seq) for movie in self.movies[name]
                       if movie.first_seq is not None and movie.last_seq is not None)
            return (self.direct and camera["role"] == "navigation"
                    and handoff.navigation_allowed(frame, (name, windows)))
        if mode != "full":
            if mode != self.retention or not handoff.transient_jpeg(mode, camera):
                return False
            if self.direct:
                return handoff.video_receipt(frame)
        return (handoff.video_packet(frame, False) is not None
                and isinstance(frame["sha256"], str) and len(frame["sha256"]) == 64)

    def validate(self, name, frame):
        """Verify the acquisition clock before using any pixel or PTS."""
        from ..inspection_media.rig_video import frame_path

        manifest = self.record.manifest
        session = manifest.get("rig_pipeline", {}).get("session_id", self.session)
        origin = manifest.get("rig_capture", {}).get("origin_source_ns")
        camera = self.cameras[name]
        if (frame["camera_id"] != name or frame["rig_hash"] != self.rig_hash
                or not session or frame["session_id"] != session
                or frame["exposure_ns"] != self.clock.time_ns(name, frame["seq"])
                or not exposure_time_matches(frame, origin)
                or (frame["width"], frame["height"]) != (camera["width"], camera["height"])
                or frame["path"] != frame_path(camera, frame["seq"])
                or not self._receipt(camera, frame)):
            raise ValueError(f"{name} 原片与装配、曝光或通道不符")
        if origin is not None:
            truth = self.record.at("truth", frame["t"], max_age=0)
            # Navigation uses a delivery frame number in addition to the original FDM index.
            if (not truth or truth["seq"] != frame.get("source_frame", frame["frame"])
                    or truth["source_s"] != frame["source_s"] or truth["stamp_ns"] != frame["sample_ns"]):
                raise ValueError(f"{name} 原片与时间线源帧或时刻不符")
        return self.path(frame["path"])

    def validate_photo(self, image, frame):
        """A direct packet without an accompanying JPEG cannot be a business still."""
        if (not same_exposure(image, frame)
                or self.direct and (not handoff.video_receipt(image) or not handoff.jpeg_receipt(image)
                                    or image["jpeg_bytes"] != frame["jpeg_bytes"])):
            raise ValueError(f"{frame['camera_id']} 抓拍与曝光索引不符")

    def movie_at(self, name, t, seq=None):
        """Skip out-of-window reads. Legacy movies still check exact identities and PTS on decode."""
        return next((movie for movie in self.movies[name] if movie.start <= t <= movie.end
                     and (seq is None or movie.first_seq is None or movie.first_seq <= seq)
                     and (seq is None or movie.last_seq is None or seq <= movie.last_seq)), None)

    def at(self, name, t, photo=None):
        """Resolve one causal exposure. Failed slots break continuity explicitly."""
        rows = self.rows[name]
        i = bisect_right(rows, t, key=itemgetter(0)) - 1
        if i < 0 or t - rows[i][0] > 1.5 / self.cameras[name]["fps"]:
            return None
        _, seq, path, offset = rows[i]
        if i and rows[i-1][:2] == rows[i][:2]:
            raise ValueError(f"{name} 重复曝光 #{seq}")
        with path.open("rb") as stream:
            stream.seek(offset)
            frame = json.loads(stream.readline())
        if frame.get("status", "ok") != "ok":
            raise ValueError(f"{name} 缺帧 #{seq} · {frame.get('reason', '未收到原片')}")
        original = self.validate(name, frame)
        if photo:
            folder, event = photo
            image = event["images"].get(name)
            if not image:
                return None
            self.validate_photo(image, frame)
            original = self.path(image["original_path"], folder)
        return original, frame

    def add_round(self, root, inspection):
        """A business event is one index entry, even if it has several photographs."""
        summary = json.loads(self.path("summary.json", root).read_text(encoding="utf-8"))
        handoff.direct_video(self.record.manifest["experiment"], summary)
        if (summary["rig_hash"] != self.rig_hash or summary.get("plan_hash") != self.plan_hash
                or summary["command_id"] != inspection["command_id"]):
            raise ValueError("多路媒体与本轮装配、布局或业务命令不符")
        for name, stream in summary.get("per_camera", {}).items():
            if stream.get("frames_path") and not (self.root / "exposures.jsonl").exists():
                self.refresh(self.path(stream["frames_path"], root).relative_to(self.root), name)
            if stream.get("video_path"):
                self.movies[name].append(ExposureMovie(root, stream, inspection, self))
        for item in rows(self.path("events.jsonl", root)):
            eid = item["event_id"]
            if (not eid or eid in self.events or item["command_id"] != inspection["command_id"]
                    or item["rig_hash"] != self.rig_hash or item.get("plan_hash") != self.plan_hash):
                raise ValueError(f"抓拍事件重复或来源错误  {eid}")
            stamps = {(f["exposure_ns"], f["sample_ns"], f["t"], f["frame"], f.get("source_s"),
                       f["session_id"]) for f in item["images"].values()}
            if len(stamps) != 1 or next(iter(stamps))[0] != item["exposure_ns"]:
                raise ValueError(f"抓拍来自不同时刻  {eid}")
            self.events[eid] = (root, item)
            yield next(iter(stamps))[2], item


class RigPanel(QFrame):
    """Display two independent channels at a time, including optional fixed observers."""

    warning = Signal(str)

    def __init__(self, transport):
        super().__init__()
        self.transport = transport
        self.setObjectName("panel")
        self.photos = combo([], tip="选择抓拍事件查看同次曝光的原片。拖动时间轴后恢复所选图像来源。")
        self.photos.activated.connect(self._select_photo)
        self.source = combo(["科研原片", "录像"])
        self.preview = button("实时预览", checkable=True, tip="仅订阅当前两路画面，不影响下视算法与计划录像")
        self.preview.clicked.connect(self._toggle_live)
        self.preview_files = set()
        self.heartbeat = QTimer(self, interval=1000)  # The worker expires abandoned subscriptions after 5 s.
        self.heartbeat.timeout.connect(self._subscribe)
        self.transport.realtime.connect(self._subscribe)
        self.slots = row()
        self.views = []
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(3)
        layout.addLayout(row(label("A · 多路曝光", "section"), self.photos, None, self.source, self.preview))
        layout.addLayout(self.slots, 1)
        self.reset()

    def reset(self):
        self.heartbeat.stop()
        self._subscribe()
        self.hide()
        self.photos.clear()
        self.photos.addItem("跟随时间轴")
        for widget, _, view in self.views:
            view.shutdown()
            self.slots.removeWidget(widget)
            widget.deleteLater()
        self.views.clear()
        if getattr(self, "index", None):
            for movies in self.index.movies.values():
                for movie in movies:
                    movie.close()
        self.index = self.event = None

    def load(self, record, *, live=False, owned=False):
        self.reset()
        if not record.manifest["experiment"].get("camera_rig"):
            return
        try:
            self.index = ExposureIndex(record)
            self.index.refresh()
        except READ_ERRORS as exc:
            self.warning.emit(f"多路索引读取受限  {exc}")
        if not self.index:
            return
        options = self.index.cameras
        names = [name for name, c in options.items() if c["role"] != "navigation"
                 and (not live or c["outputs"]["preview"])]
        if live and owned:
            self.heartbeat.start()
        if not names:
            self._subscribe()  # A down-only session still has the navigation view.
            return
        if not live and (inspection := record.manifest.get("inspection")):
            for i, current in enumerate(record.manifest.get("inspections", [inspection]), 1):
                folder = self.index.root / "media"
                title = ""
                if "inspections" in record.manifest:
                    folder /= f"round-{i:02d}"
                    title = f"第 {i} 轮 · "
                try:
                    for t, event in self.index.add_round(folder, current):
                        name = title + f'点 {event["point_no"]} · {event["photo_no"]}'
                        self.photos.addItem(name, (t, event["event_id"]))
                except READ_ERRORS as exc:
                    self.warning.emit(f"{title}抓拍索引受限  {exc}")
        movies = any(self.index.movies.values())
        mode = self.index.retention
        self.source.setToolTip(f"{mode} · {RIG_RETENTION.get(mode, '未知原片策略')}。\n"
                               "各路录像按 PTS 解码。抓拍只显示同次曝光的原片。仅有灰度摘要时不显示画面。")
        self.source.setCurrentIndex(int(movies and self.index.event_only))
        self.source.setVisible(movies)
        self.preview.setChecked(True)
        self.preview.setVisible(live and owned)
        for i in range(min(2, len(names))):
            widget, box = panel(name="channel", padding=0)
            select = combo(names, tip="选择相机 ID，同一实例只显示一次")
            select.setCurrentIndex(i)
            select.activated.connect(lambda _index, item=select: self._switch(item))
            view = CameraView(selector=select)
            view.setMinimumSize(150, 72)
            view.warning.connect(self.warning)
            view.info.clicked.connect(lambda _checked=False, item=select: self._inspect(item.currentText()))
            box.addLayout(view.toolbar)
            box.addWidget(view, 1)
            box.addWidget(view.caption)
            self.slots.addWidget(widget, 1)
            self.views.append((widget, select, view))
        self.show()
        if live and owned:
            self._subscribe()

    def _subscribe(self):
        """Signal demand for this workbench's own live process only. Archives are read-only."""
        wanted = set()
        if self.heartbeat.isActive() and self.transport.freeze.isChecked():
            if self.isVisible() and self.preview.isChecked():
                wanted = {self.index.root / f".preview-{selector.currentText()}" for _, selector, _ in self.views}
            if self.index.retention == "checkpoints":
                wanted.update(self.index.root / f".preview-{name}" for name, c in self.index.cameras.items()
                              if c["role"] == "navigation" and c["outputs"]["preview"])
        for path in self.preview_files - wanted:
            try:
                path.unlink(missing_ok=True)
            except OSError as exc:
                self.warning.emit(f"取消实时预览失败，等待订阅过期  {exc}")
        self.preview_files.intersection_update(wanted)
        for path in wanted:
            try:
                if path in self.preview_files:
                    os.utime(path, follow_symlinks=False)
                else:
                    path.touch(exist_ok=False)
                    self.preview_files.add(path)
            except OSError as exc:
                self.warning.emit(f"实时预览订阅受限  {exc}")

    def _toggle_live(self):
        self._subscribe()
        self.display(self.transport.t)

    def _select_photo(self, index):
        data = self.photos.itemData(index)
        self.transport.seek(data[0] if data else self.transport.t)

    def _switch(self, selected):
        other = [c for _, c, _ in self.views if c is not selected]
        if other and other[0].currentIndex() == selected.currentIndex():
            other[0].setCurrentIndex(next(i for i in range(selected.count()) if i != selected.currentIndex()))
        self._subscribe()
        self.display(self.transport.t)

    def _inspect(self, name):
        self.transport.detach()
        self.transport.pause()
        try:
            value = self.index.at(name, self.transport.t, self.event)
            if value:
                payload = {"exposure": value[1], "event": self.event[1] if self.event else None}
                details(self, name, json.dumps(payload, ensure_ascii=False, indent=2))
        except READ_ERRORS as exc:
            self.warning.emit(str(exc))

    def original_notice(self, frame):
        """Explain a transient exposure without substituting a preview for its JPEG."""
        if self.transport.is_live:
            return "本帧未留原片，录像归档后可回放"
        if self.index.movie_at(frame["camera_id"], frame["t"], frame["seq"]):
            return "本帧未留原片，请切换到录像"
        return "本帧无原片，也没有对应录像"

    def transient(self, view, frame, results=()):
        """Only the owner of a live, subscribed view may query this capture's endpoint."""
        name = frame["camera_id"]
        manifest = self.index.record.manifest
        pipeline = manifest.get("rig_pipeline", {})
        if (frame["sha256"] is None or manifest.get("status") != "running"
                or not self.heartbeat.isActive() or not self.transport.freeze.isChecked()
                or self.index.root / f".preview-{name}" not in self.preview_files):
            view.clear(self.original_notice(frame))
        elif not pipeline.get("preview_socket") or frame["session_id"] != pipeline.get("session_id"):
            view.clear("实时预览不可用 · 录像归档后可回放")
        else:
            view.live_frame(self.index.root, pipeline["preview_socket"], frame, results)

    def display(self, t):
        if not self.index or self.isHidden():
            return
        if self.transport.freeze.isChecked() and not self.preview.isChecked():
            for _, _, view in self.views:
                view.info.setEnabled(False)
                view.clear("实时预览已关闭")
            return
        data = self.photos.currentData()
        self.event = None
        if data and data[0] == t:
            self.event = self.index.events[data[1]]
        elif data:
            with QSignalBlocker(self.photos):
                self.photos.setCurrentIndex(0)
        if self.transport.is_live:
            try:
                self.index.refresh()
            except READ_ERRORS as exc:
                self.warning.emit(f"曝光索引受限  {exc}")
        for _, selector, view in self.views:
            name = selector.currentText()
            view.info.setEnabled(False)
            try:
                current = self.index.at(name, t, self.event)
                if current:
                    view.playing = self.transport.timer.isActive() or self.transport.freeze.isChecked()
                    movie = None
                    if not self.event and self.source.currentIndex():
                        movie = self.index.movie_at(name, current[1]["t"], current[1]["seq"])
                    if movie:
                        view.rig_video(movie, current[1])
                    elif (not self.event and current[1].get("retention") in ("events", "checkpoints")
                          and (current[1]["sha256"] is None or not current[0].is_file())):
                        self.transient(view, current[1])
                        continue
                    else:
                        view.rig_frame(*current, root=self.index.root, photo=self.event is not None)
                    view.info.setEnabled(True)
                else:
                    view.clear(f"{name} 此时刻无曝光")
            except READ_ERRORS as exc:
                view.clear(str(exc))
                self.warning.emit(str(exc))
