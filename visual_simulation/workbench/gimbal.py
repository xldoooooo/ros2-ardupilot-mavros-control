"""Read-only inspection replay using the original exposure and encoded PTS."""

from __future__ import annotations

import itertools
import json
from bisect import bisect_right
from fractions import Fraction
from math import isfinite
from statistics import median

from PySide6.QtCore import QSignalBlocker, Signal
from PySide6.QtWidgets import QFrame, QVBoxLayout

from ..field import FlightReplay
from ..recording import sha256
from .image_view import CameraView
from .ui import combo, details

MEDIA_ERRORS = (ImportError, ValueError, RuntimeError, TypeError, AttributeError, KeyError, IndexError, OSError)


def _product(root, item, inspection):
    """Use only relocated files inside this recording, never stale absolute paths."""
    meta = item["metadata"]
    if (not inspection.get("command_id") or meta["command_id"] != inspection["command_id"]
            or meta["mission_sequence"] != inspection["ticket"]):
        raise ValueError("云台媒体与本轮 03 或任务票据不符")
    path = (root / "public" / item["ftp_path"].lstrip("/")).resolve()
    if not path.is_relative_to(root.resolve()) or path.parent.name != item["session_id"]:
        raise ValueError("云台成品路径不属于当前会话")
    if item["state"] not in ("ready", "incomplete") or sha256(path) != item["processed_sha256"]:
        raise ValueError(f"云台成品状态或摘要不符 {path.name}")
    return path


class GimbalPanel(QFrame):
    """Follow the main cursor, or seek it precisely to the selected photo exposure."""

    warning = Signal(str)

    def __init__(self, transport):
        super().__init__()
        self.setObjectName("panel")
        self.transport = transport
        self.capture = CameraView()
        self.capture.overlay.setCurrentIndex(0)
        self.capture.overlay.hide()
        self.capture.lens.hide()
        self.capture.toolbar.itemAt(0).widget().setText("A · 云台")
        self.products = combo(["跟随录像"], tip="选择照片会跳到曝光时刻，移动时间轴后恢复录像")
        self.products.activated.connect(self.select)
        self.capture.toolbar.insertWidget(1, self.products)
        self.capture.warning.connect(self.warning)
        self.capture.info.clicked.connect(self.inspect)
        self.capture.setToolTip("本轮云台成品。滚轮缩放，拖动画面，双击还原。")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.addLayout(self.capture.toolbar)
        layout.addWidget(self.capture, 1)
        layout.addWidget(self.capture.caption)
        self.videos = []
        self.reset()

    def reset(self):
        self.hide()
        self.capture.clear()
        for video, *_ in self.videos:
            video.close()
        self.videos.clear()
        self.video = self.current = None
        self.products.clear()
        self.products.addItem("跟随录像")
        self.times, self.exposures, self.indices = [], [], {}
        self.starts = []
        self.capture.info.setEnabled(False)

    def load(self, record):
        """Keep valid photos available even when the video is missing or corrupt."""
        self.reset()
        inspection = record.manifest.get("inspection")
        if not inspection:
            return
        rows = record.manifest.get("inspections", [inspection])
        errors = []
        for i, row in enumerate(rows, 1):
            label = ""
            root = record.path / "media"
            if "inspections" in record.manifest:
                label = f'第 {i} 轮 · '
                root /= f"round-{i:02d}"
                if (row.get("directory") != str(root.relative_to(record.path))
                        or not root.resolve().is_relative_to(record.path.resolve())):
                    errors.append(label + "云台目录与轮次不匹配")
                    continue
            try:
                errors.extend(label + message for message in self._round(root, row, label))
            except MEDIA_ERRORS as exc:
                errors.append(label + str(exc))
        if errors:
            self.warning.emit("云台回放受限  " + " · ".join(errors))
        self.setVisible(bool(self.videos) or self.products.count() > 1)

    def _round(self, root, inspection, label):
        """Index each independent PTS sequence on the common exposure clock."""
        before = self.products.count()
        has_video = False
        try:
            items = json.loads((root / "inventory.json").read_text(encoding="utf8"))
            if not isinstance(items, list):
                raise TypeError("云台成品清单格式错误")
        except MEDIA_ERRORS as exc:
            return [f"缺少云台成品清单  {exc}"]
        errors = []
        for item in items:
            try:
                path = _product(root, item, inspection)
                if item["kind"] == "video":
                    if has_video:
                        raise ValueError("同一任务存在多个录像，无法合并时间轴")
                    self._video(root, path, inspection)
                    has_video = True
                    if item["state"] == "incomplete":
                        errors.append("云台录像缺段")
                elif item["kind"] == "image":
                    meta = item["metadata"]
                    if not isfinite(meta["exposure"]["t"]) or not isinstance(meta["exposure"]["frame"], int):
                        raise ValueError("照片曝光时刻缺失")
                    self.products.addItem(label + f'点 {meta["point_no"]} · 照片 {meta["photo_no"]}', (path, meta))
            except MEDIA_ERRORS as exc:
                errors.append(str(exc))
        if not has_video and inspection.get("frames"):
            errors.append("没有可用的本轮云台录像")
        if self.products.count()-before != inspection.get("photos", 0):
            errors.append("可用照片数与本轮交付记录不一致")
        return errors

    def _video(self, root, path, inspection):
        with (root / "gimbal.jsonl").open(encoding="utf8") as stream:
            rows = [json.loads(line) for line in stream]
        if not all(isinstance(r["frame"], int) and isinstance(r["pts_ms"], int) for r in rows):
            raise ValueError("云台原始帧号或 PTS 缺失")
        times = [row["t"] for row in rows]
        if (len(times) < 2 or not all(map(isfinite, times))
                or any(x >= y for x, y in itertools.pairwise(times))):
            raise ValueError("云台曝光记录缺失或时间倒退")
        if self.times and self.times[-1] >= times[0]:
            raise ValueError("多轮云台曝光时间重叠")
        video = FlightReplay(path)
        indices = {}
        try:
            for index in range(len(video)):
                meta = video.metadata(index)
                pts_ms = round(meta["pts"] * Fraction(meta["time_base"]) * 1000)
                if pts_ms in indices:
                    raise ValueError(f"录像 PTS 重复 {pts_ms} ms")
                indices[pts_ms] = index
            if any(b["pts_ms"] <= a["pts_ms"] for a, b in itertools.pairwise(rows)):
                raise ValueError("云台曝光 PTS 重复或倒退")
        except MEDIA_ERRORS:
            video.close()
            raise
        # Same gap rule as the down-facing view, using the measured cadence.
        max_age = 1.5 * median(y-x for x, y in itertools.pairwise(times))
        self.times.extend(times)
        self.exposures.extend(rows)
        self.starts.append(times[0])
        self.videos.append((video, indices, max_age, inspection))

    def select(self, index):
        photo = self.products.itemData(index)
        self.transport.seek(photo[1]["exposure"]["t"] if photo else self.transport.t)

    def display(self, t):
        """Never substitute a neighbouring frame for a missing PTS."""
        if self.isHidden():
            return
        self.current = None
        self.capture.info.setEnabled(False)
        photo = self.products.currentData()
        if photo and photo[1]["exposure"]["t"] == t:
            path, self.current = photo
            # Truth is joined only in the offline inspector. Check the round
            # as frame numbers and PTS both restart on every launch.
            i = bisect_right(self.times, t) - 1
            k = bisect_right(self.starts, t) - 1
            if (i >= 0 and k >= 0 and self.times[i] == t
                    and self.videos[k][3]["command_id"] == self.current["command_id"]
                    and self.exposures[i]["frame"] == self.current["exposure"]["frame"]):
                self.current = dict(self.current, exposure=self.exposures[i])
            self.capture.photo(path, self.current)
        else:
            with QSignalBlocker(self.products):
                self.products.setCurrentIndex(0)
            i = bisect_right(self.times, t) - 1
            inspection = {}
            if self.starts and i >= 0:
                k = bisect_right(self.starts, t) - 1
                self.video, self.indices, self.max_age, inspection = self.videos[k]
            if i < 0 or t - self.times[i] > self.max_age:
                self.capture.clear("此时刻无云台曝光")
                return
            sample = self.exposures[i]
            index = self.indices.get(sample["pts_ms"])
            if index is None:
                self.capture.clear(f'录像缺少 PTS {sample["pts_ms"]} ms')
                return
            self.current = {"exposure": sample, "video": self.video.metadata(index), "age_s": t-self.times[i],
                            "round": inspection.get("round", 1), "command_id": inspection.get("command_id"),
                            "mission_sequence": inspection.get("ticket")}
            self.capture.playing = self.transport.timer.isActive()
            self.capture.video(self.video, index, sample)
        self.capture.info.setEnabled(True)

    def inspect(self):
        self.transport.pause()
        if self.current:
            details(self, "云台成品与曝光", json.dumps(self.current, ensure_ascii=False, indent=2))
