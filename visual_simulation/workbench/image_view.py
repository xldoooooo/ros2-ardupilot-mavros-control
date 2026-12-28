"""Latest-only preview rendering and source-frame overlays, independent of control."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from math import isfinite
from time import perf_counter

import cv2
import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from .ui import AXES, button, combo, image_bgr, label, row


def _line_coordinates(estimate):
    """An optional external result can omit or misformat drawing coordinates."""
    for key, size in (("segments", 4), ("extension", 2)):
        points = estimate.get(key, [])
        if not isinstance(points, list) or any(
            not isinstance(point, (tuple, list)) or len(point) != size
            or not all(isinstance(x, (int, float)) and isfinite(x) for x in point)
            for point in points
        ):
            return False
    return True


def _render(renderer, pose, effects, seed, t=0.0):
    started = perf_counter()
    pixels = renderer.render(pose, effects=effects, seed=seed, t=t)
    return image_bgr(pixels), renderer.annotations(pose, t=t), perf_counter() - started


def _jpeg(path, frame, root, endpoint):
    """Read one exposure in the decoder thread. A selected still has its own file."""
    if endpoint is not None:
        from ..sitl.rig_outputs import preview_jpeg

        try:
            data = preview_jpeg(root, endpoint, frame)
        except OSError:
            return None  # The view may have detached or the camera may already be settling.
        if not data:
            return None
    else:
        try:
            if root is not None and ("volume" in frame or "jpeg_offset" in frame):
                from ..inspection_media.volume_io import read_jpeg

                return read_jpeg(root, frame)  # Checks the TAR member and its digest before decoding.
            data = path.read_bytes()
        except FileNotFoundError as exc:
            source = frame.get("volume", path.name) if root is not None else path.name
            raise ValueError(f"本地缺少原片 {source}，请核对分卷或选择录像") from exc
    if frame.get("encoding") == "h264" and len(data) != frame["jpeg_bytes"]:
        raise ValueError(f"曝光原片 JPEG 长度不符  {path.name}")
    if sha256(data).hexdigest() != frame["sha256"]:
        raise ValueError(f"曝光原片摘要不符  {path.name}")
    return data


def _read(path, frame=None, root=None, endpoint=None):
    if frame is None:
        pixels = cv2.imread(str(path))
    else:
        data = _jpeg(path, frame, root, endpoint)
        if data is None:
            return None
        pixels = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if pixels is None:
        raise OSError(f"无法读取记录帧 {path}")
    if frame is not None and pixels.shape[1::-1] != (frame["width"], frame["height"]):
        raise ValueError(f"曝光像素尺寸不符  {path.name}")
    return image_bgr(pixels), None, None


def _video(replay, index):
    return image_bgr(replay.read(index)), None, None


class CameraView(QWidget):
    """Decode in one worker and keep at most one newer request while it runs."""

    preview_ready = Signal(object, float)
    warning = Signal(str)

    def __init__(self, *, selector=None):
        super().__init__()
        self.setMinimumSize(230, 160)
        self.overlay = combo(["原始画面", "几何投影", "算法结果", "投影 + 结果"])
        self.overlay.setCurrentIndex(1 if selector is None else 0)
        self.overlay.currentIndexChanged.connect(self.redraw)
        self.info = button("帧详情", tip="原始时间戳、有效性、估计与质量")
        if selector is None:
            self.source = combo(["A", "B"], tip="比较时选择时间轴对应的图像来源")
            self.source.hide()
            self.lens = button("镜头")
            self.toolbar = row(label("下视相机", "section"), None, self.source, self.overlay, self.lens, self.info)
        else:
            self.overlay.setParent(self)
            self.overlay.hide()
            self.toolbar = row(selector, None, self.info)
        self.caption = label("等待画面")
        self.caption.setMinimumWidth(1)
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="visual-camera")
        self.timer = QTimer(self)
        self.timer.setInterval(10)
        self.timer.timeout.connect(self._collect)
        self.job = None
        self.next = self.target = self.shown = None
        self.picture = None
        self.note = ""
        self.zoom = 1.
        self.offset = QPointF()
        self.drag = None
        self.playing = False
        self.setToolTip("滚轮缩放，拖动画面，双击还原。投影青、检测黄、拒收红、延长线紫色虚线。X 红、Y 绿、Z 蓝。")

    def shutdown(self):
        self.timer.stop()
        self.executor.shutdown(wait=True, cancel_futures=True)

    def clear(self, note="等待画面"):
        self.next = self.target = self.shown = self.picture = None
        self.note = note
        self.caption.setText(note)
        self.update()

    def preview(self, renderer, pose, effects, seed, t=0.0):
        key = ("preview", id(renderer), *pose, repr(effects), seed, t)
        camera = renderer.camera
        lens = f"去畸变 · {camera['residual_px']:.3g} px" if camera.get("rectified") else "原始镜头"
        self._request(key, _render, (renderer, pose, effects, seed, t), f"预览 · {lens}", {}, [])

    def recorded(self, record, frame, results, *, still=None):
        key = (record.path, frame["frame"], still)
        # A navigation frame's delivery number differs from the camera's exposure sequence.
        title = f"原片 · #{frame['seq']}" if frame.get("rig_hash") and "seq" in frame else f"#{frame['frame']}"
        caption = f"{title}   ·   {frame['t']:.4f} s"
        if record.manifest["mode"] == "flight":
            caption = "虚拟投影 · " + caption
        view = record.manifest.get("image_camera", {})
        caption += f" · 去畸变 {view.get('residual_px', 0):.3g} px" if frame.get("rectified") else " · 原始镜头"
        args = (still or record.path / frame["path"],)
        if frame.get("rig_hash"):
            args = (*args, frame, None if still else record.path)
        self._request(key, _read, args, caption,
                      frame.get("annotations") or {}, results)

    def rig_frame(self, path, frame, *, root, photo=False):
        """Decode a single camera's original JPEG. Do not fall back to a neighbouring channel."""
        title = "抓拍" if photo else "原片"
        caption = f'{title} · #{frame["seq"]} · {frame["t"]:.4f} s'
        key = ("rig", frame["camera_id"], path, frame["sha256"], photo)
        args = (path, frame, None if photo else root)
        self._request(key, _read, args, caption, {}, [])

    def live_frame(self, root, endpoint, frame, results):
        """Use the existing latest-only decoder and keep overlays on the exact exposure."""
        key = ("live", (frame["session_id"], frame["camera_id"]), frame["seq"])
        caption = f'实时预览 · #{frame["seq"]} · {frame["t"]:.4f} s'
        args = (root / frame["path"], frame, root, endpoint)
        self._request(key, _read, args, caption, frame.get("annotations") or {}, results)

    def rig_video(self, movie, frame, results=None):
        """A timestamp belongs to a camera and a single recording round."""
        caption = f'录像 · #{frame["seq"]} · {frame["t"]:.4f} s'
        self._request(("video", id(movie), frame["seq"]), _video, (movie, frame), caption,
                      frame.get("annotations") or {}, results or [])

    def photo(self, path, meta):
        exposure = meta["exposure"]
        caption = f'成品 · #{exposure["frame"]} · {exposure["t"]:.4f} s'
        self._request(("photo", path), _read, (path,), caption, {}, [])

    def video(self, replay, index, exposure=None):
        key = ("video", id(replay), index)
        caption = f"#{index}   ·   {replay.times[index]:.4f} s"
        if exposure:
            caption = f'录像 · #{exposure["frame"]} · {exposure["t"]:.4f} s · PTS {exposure["pts_ms"]} ms'
        self._request(key, _video, (replay, index), caption, {}, [])

    def _request(self, key, fn, args, title, geometry, results):
        self.target = key
        data = [key, fn, args, title, geometry, results]
        if self.shown and self.shown[0] == key:
            # Late results may refer to an already displayed image.
            if self.shown[-1] != results:
                self.shown[-1] = results
                self.redraw()
            self.next = None
            return
        if self.job is not None:
            if self.job[0][0] == key:
                self.job[0][-1] = results
                self.next = None
            else:
                self.next = data
            return
        self.job = data, self.executor.submit(fn, *args)
        self.timer.start()
        self.update()

    def _collect(self):
        data, future = self.job
        if not future.done():
            return
        self.job = None
        self.timer.stop()
        # A long GOP may take several display ticks to decode after a seek.
        # During playback, show completed images from this source with their
        # own timestamps and a catch-up indicator instead of starving the view.
        key = data[0]
        same_source = key[0] in ("video", "preview", "rig", "live") and self.target and key[:2] == self.target[:2]
        if self.target == key or (same_source and self.playing):
            try:
                result = future.result()
                if result is None:
                    if self.next is None:
                        self.clear("等待实时预览 · 允许跳帧")
                else:
                    self.picture, geometry, elapsed = result
                    self.shown = data
                    self.note = ""
                    if geometry is not None:
                        data[-2] = geometry
                        self.preview_ready.emit(geometry, elapsed)
                    self.redraw()
            except (RuntimeError, ValueError, TypeError, OSError, IndexError, KeyError, cv2.error) as exc:
                self.clear(str(exc))
                self.warning.emit(str(exc))
        if self.next is not None:
            request, self.next = self.next, None
            self._request(*request)

    def redraw(self):
        if self.shown is None:
            return
        _, _, _, caption, geometry, results = self.shown
        fields = [caption, f"{self.picture.width()} × {self.picture.height()}"]
        if self.overlay.currentIndex() in (1, 3):
            if geometry:
                tags = geometry.get("tags", [])
                count = sum(bool(tag.get("visible", True)) for tag in tags)
                fields.append(f"{count} Tag" if geometry.get("valid", True) else "视场未与地面相交")
                if count < len(tags):
                    fields.append(f"{len(tags)-count} 个遮挡")
            elif self.shown[0][0] != "video":
                fields.append("缺少投影标注")
        if self.overlay.currentIndex() in (2, 3):
            if not results:
                fields.append("该帧无算法结果")
            for result in results:
                if result.get("kind") == "line":
                    estimate = result.get("estimate", {})
                    fields.append(str(estimate.get("label") or result.get("reason") or "巡线"))
                    if not _line_coordinates(estimate):
                        fields.append("巡线叠加坐标无效")
                    elif estimate.get("extension"):
                        fields.append("紫虚线 · 可信延长")
                    continue
                if not result.get("valid"):
                    fields.append(result.get("reason") or "无效")
                    continue
                if result.get("kind") != "tag":
                    estimate = result.get("estimate", {})
                    fields.append(str(estimate.get("label", result.get("kind", "有效"))))
                    continue
                quality = result.get("quality") or {}
                if isinstance(quality, dict) and quality.get("reprojection_px") is not None:
                    fields.append(f"重投影 {quality['reprojection_px']:.3f} px")
                else:
                    fields.append(result.get("kind", "有效"))
                if isinstance(quality, dict) and quality.get("processing_ms") is not None:
                    fields.append(f"处理 {quality['processing_ms']:.1f} ms")
        self.caption.setText("   ·   ".join(fields))
        self.caption.setToolTip(self.caption.text())
        self.update()

    def wheelEvent(self, event):
        ratio = min(20., max(1., self.zoom * 1.25**(event.angleDelta().y()/120))) / self.zoom
        relative = event.position() - QRectF(self.rect()).center()
        self.offset = relative + (self.offset - relative)*ratio
        self.zoom *= ratio
        if self.zoom <= 1.:
            self.offset = QPointF()
        self.update()

    def mousePressEvent(self, event):
        self.drag = event.position() - self.offset

    def mouseMoveEvent(self, event):
        if self.drag is not None:
            self.offset = event.position() - self.drag
            self.update()

    def mouseReleaseEvent(self, event):
        self.drag = None

    def mouseDoubleClickEvent(self, event):
        self.zoom = 1.
        self.offset = QPointF()
        self.drag = None
        self.update()

    def _draw_tag(self, p, tag, color, name):
        if not isinstance(tag, dict):
            return
        corners = [self.point(*xy) for xy in tag.get("corners") or []]
        p.setPen(QPen(color, 2.1))
        p.setBrush(Qt.BrushStyle.NoBrush)
        if len(corners) == 4:
            outline = QPolygonF(corners)
            p.drawPolygon(outline)
            for vertex in corners:
                p.drawEllipse(vertex, 3, 3)
            box = outline.boundingRect()
            text = f"{name}  T{tag.get('id', '—')}"
            # Keep both labels outside the texture so the orientation remains legible.
            clip = p.clipBoundingRect().intersected(QRectF(self.rect()))
            if box.intersects(clip):
                width = p.fontMetrics().horizontalAdvance(text)
                left = max(clip.left()+4, min(box.left(), clip.right()-width-4))
                y = box.top()-10 if name.startswith("投影") else box.bottom()+23
                y = max(clip.top()+16, min(y, clip.bottom()-6))
                self._text(p, QPointF(left, y), text, color)
        else:
            # Near-ground views may contain only part of a tag. Never join
            # clipped corners into a polygon or extrapolate the missing ones.
            for vertex in tag.get("visible_corners", []):
                point = self.point(*vertex["pixel"])
                clip = p.clipBoundingRect().intersected(QRectF(self.rect()))
                if not clip.contains(point):
                    continue
                p.setPen(QPen(color, 2.1))
                p.drawEllipse(point, 3, 3)
                text = f"{name}  T{tag.get('id', '—')} · {vertex['index']}"
                width = p.fontMetrics().horizontalAdvance(text)
                x = point.x()+6 if point.x()+width+10 < clip.right() else point.x()-width-6
                y = point.y()-8 if point.y()-24 > clip.top() else point.y()+22
                self._text(p, QPointF(x, y), text, color)
        axes = tag.get("axes") or []
        if len(axes) == 4:
            start = self.point(*axes[0])
            for point, pen, axis in zip(axes[1:], AXES, "XYZ"):
                end = self.point(*point)
                p.setPen(QPen(QColor("white"), 4))
                p.drawLine(start, end)
                p.setPen(QPen(QColor(pen), 2))
                p.drawLine(start, end)
                if (end - start).manhattanLength() > 18:
                    self._text(p, end+QPointF(2, 3), axis, QColor("white"))
        for mark in tag.get("reprojection") or []:
            p.setPen(QPen(QColor("#f485ff"), 2))
            p.drawEllipse(self.point(*mark), 5, 5)

    @staticmethod
    def _text(p, point, text, color):
        size = p.fontMetrics().horizontalAdvance(text)
        p.fillRect(QRectF(point.x()-3, point.y()-15, size+6, 20), QColor("#be0e2034"))
        p.setPen(color)
        p.drawText(point, text)

    def point(self, x, y):
        return self.origin + QPointF((x+.5)*self.scale, (y+.5)*self.scale)

    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#101e2d"))
        p.setPen(QColor("#cbd7e8"))
        if not self.picture or not self.shown:
            p.drawText(self.rect().adjusted(12, 10, -12, -10),
                       Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap, self.note or "读取中")
            p.end()
            return
        w, h = self.picture.width(), self.picture.height()
        self.scale = min(self.width()/w, self.height()/h) * self.zoom
        self.origin = QRectF(self.rect()).center() + self.offset - QPointF(w, h)*(self.scale/2)
        area = QRectF(self.origin.x(), self.origin.y(), w*self.scale, h*self.scale)
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        p.drawImage(area, self.picture)
        p.setClipRect(area)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        _, _, _, _, geometry, results = self.shown
        mode = self.overlay.currentIndex()
        if mode in (1, 3):
            for line in geometry.get("lines", []):
                # A wider dashed stroke keeps the truth visible under coincident estimates.
                width = 6.5 if mode == 3 and any(r.get("kind") == "line" for r in results) else 1.6
                p.setPen(QPen(QColor("#42eaca"), width, Qt.PenStyle.DashLine))
                p.drawPolyline(QPolygonF([self.point(*xy) for xy in line["pixels"]]))
            for tag in geometry.get("tags", []):
                title = "投影" if tag.get("visible", True) else "投影·遮挡"
                self._draw_tag(p, tag, QColor("#42eaca"), title)
        if mode in (2, 3):
            for result in results:
                if result.get("kind") == "line":
                    estimate = result.get("estimate", {})
                    if not _line_coordinates(estimate):
                        continue
                    if pixels := estimate.get("extension"):
                        p.setPen(QPen(QColor("#bb6bf0"), 2, Qt.PenStyle.DashLine))
                        p.drawPolyline(QPolygonF([self.point(*xy) for xy in pixels]))
                    # Give actual detections priority where the extension coincides with them.
                    p.setPen(QPen(QColor("#ffd365" if result.get("valid") else "#fc7961"), 3.5))
                    for x, y, u, v in estimate.get("segments", []):
                        p.drawLine(self.point(x, y), self.point(u, v))
                    continue
                if result.get("kind") != "tag":
                    continue
                if result.get("valid"):
                    self._draw_tag(p, result.get("estimate"), QColor("#ffd365"), "估计")
                else:
                    self._draw_tag(p, result.get("estimate"), QColor("#fc7961"), "拒收")
        if self.target != self.shown[0]:
            p.setClipping(False)
            self._text(p, QPointF(10, 20), "读取中", QColor("white"))
        p.end()
