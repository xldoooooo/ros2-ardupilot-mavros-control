"""两版摄像头共用的双路直播。后台只保留最近一帧，Qt 在实际视频矩形内叠图。"""

from __future__ import annotations

import json
import socket
import threading
import time
from contextlib import closing
from http.client import HTTPConnection, HTTPException
from urllib.parse import urlsplit

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, QUrl
from PySide6.QtGui import (
    QColor,
    QFont,
    QIcon,
    QImage,
    QLinearGradient,
    QPainter,
    QPen,
    QPixmap,
    QPolygonF,
)
from PySide6.QtMultimedia import QMediaPlayer
from PySide6.QtMultimediaWidgets import QVideoWidget
from PySide6.QtWidgets import (
    QStackedWidget,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from ground_station_core.qt_ui import theme as active_theme
from video_service.downcam_live import LINE, TAG, read_frame

from .media_status import ElidedLabel
from .relay_status import preview_notice


def media_icon(action: str) -> QIcon:
    """使用主题色绘制等比例图标，避免桌面图标主题造成尺寸和颜色差异。"""
    pixmap = QPixmap(48, 48)
    pixmap.setDevicePixelRatio(3.0)
    pixmap.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pixmap)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    color = QColor(active_theme.COLORS["accent"] if action == "copy" else "#ffffff")
    painter.setPen(Qt.PenStyle.NoPen)
    painter.setBrush(color)
    if action == "play":
        painter.drawPolygon(QPolygonF([QPointF(3, 1.5), QPointF(14, 8), QPointF(3, 14.5)]))
    elif action == "stop":
        painter.drawRoundedRect(2, 2, 12, 12, 2, 2)
    elif action == "pause":
        painter.drawRoundedRect(3, 2, 4, 12, 1, 1)
        painter.drawRoundedRect(9, 2, 4, 12, 1, 1)
    else:
        painter.setPen(QPen(color, 1.4))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRoundedRect(5, 2, 9, 10, 1, 1)
        painter.drawPolyline(QPolygonF([QPointF(3, 5), QPointF(2, 5), QPointF(2, 15), QPointF(11, 15)]))
    painter.end()
    return QIcon(pixmap)


class Stream:
    """每次播放独占一个会话。切页、切机或关闭时旧线程无法更新新画面。"""

    def __init__(self, url, mask):
        self.url = urlsplit(url)
        self.mask = mask
        self.layers_changed = threading.Event()
        self.layers_changed.set()
        self.layer_error = ''
        self.latest = None
        self.error = ''
        self.fps = 0.
        self.closed = threading.Event()
        self.socket = None
        threading.Thread(target=self._run, daemon=True, name='downcam-viewer').start()

    def close(self):
        self.closed.set()
        self.layers_changed.set()
        if self.socket is not None:
            try:
                self.socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def _connect(self):
        if self.url.scheme != 'http' or not self.url.hostname:
            raise ValueError('下视地址无效')
        return HTTPConnection(self.url.hostname, self.url.port, timeout=8)

    def set_mask(self, mask):
        self.mask = mask
        self.layers_changed.set()

    def _sync_layers(self, viewer):
        """串行合并快速点击，图层请求不占用视频读取线程。"""
        applied = 0
        while self.layers_changed.wait():
            self.layers_changed.clear()
            if self.closed.is_set():
                return
            mask = self.mask
            if mask == applied:
                continue
            try:
                self._set_layers(viewer, mask)
                applied = mask
                self.layer_error = ''
            except (HTTPException, OSError, RuntimeError, ValueError):
                self.layer_error = '图层同步失败，正在重试'
                applied = None
                self.layers_changed.wait(1)
                self.layers_changed.set()

    def _set_layers(self, viewer, mask):
        with closing(self._connect()) as conn:
            body = json.dumps(dict(viewer=viewer, mask=mask))
            conn.request('POST', self.url.path + '/api/layers', body, {'Content-Type': 'application/json'})
            with conn.getresponse() as response:
                if response.status != 200 or not json.load(response).get('ok'):
                    raise RuntimeError('图层切换失败，请重新连接')

    def _run(self):
        """解码和网络均在后台。每个压缩帧携带本帧坐标，不从状态轮询猜测位置。"""
        try:
            import av

            decoder = av.CodecContext.create('h264', 'r')
            decoder.thread_count = 1
            with closing(self._connect()) as conn:
                conn.connect()
                self.socket = conn.sock
                if self.closed.is_set():
                    return
                conn.request('GET', self.url.path + '/api/live')
                with conn.getresponse() as response:
                    if response.status == 409:
                        raise RuntimeError('下视预览已占用，请稍后重试')
                    viewer = response.getheader('X-Viewer')
                    if response.status != 200 or not viewer:
                        raise RuntimeError('机载服务不支持下视直播')
                    threading.Thread(target=self._sync_layers, args=(viewer,), daemon=True,
                                     name='downcam-layers').start()
                    frames = 0
                    start = None
                    while not self.closed.is_set():
                        meta, data = read_frame(response)
                        for frame in decoder.decode(av.Packet(data)):
                            if not isinstance(meta, dict):
                                raise ValueError('下视数据格式异常')
                            if frame.is_corrupt:
                                continue
                            rgb = frame.to_ndarray(format='rgb24')
                            image = QImage(rgb.data, frame.width, frame.height, rgb.strides[0],
                                           QImage.Format.Format_RGB888).copy()
                            stamp = time.monotonic()
                            if start is None:
                                start = stamp
                            else:
                                frames += 1
                                if stamp - start >= 1:
                                    self.fps = frames / (stamp - start)
                                    start, frames = stamp, 0
                            self.latest = (stamp, image, meta)
        except Exception as exc:
            self.error = str(exc) or '下视连接中断'
        finally:
            self.closed.set()
            self.layers_changed.set()


class PlayerNotice(ElidedLabel):
    """正常播放不预留提示行。"""

    def __init__(self):
        super().__init__()
        self.setObjectName('mutedLabel')
        self.hide()

    def setText(self, text):
        super().setText(text)
        self.setVisible(bool(text))


def paint_idle(painter, rect):
    """两路共用不透明底与取景框，连接状态由标题栏显示。"""
    background = QLinearGradient(0, 0, 0, max(1, rect.height()))
    background.setColorAt(0, QColor('#f4f8fc'))
    background.setColorAt(1, QColor('#e5eef7'))
    painter.fillRect(rect, background)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    painter.translate(QRectF(rect).center())
    scale = min(1.25, min(rect.width(), rect.height()) / 320)
    if scale <= 0:
        return
    painter.scale(scale, scale)
    painter.setPen(Qt.PenStyle.NoPen)
    painter.setBrush(QColor('#dceaf6'))
    painter.drawEllipse(QPointF(), 46, 46)
    pen = QPen(QColor('#719aba'), 2.5)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    painter.setPen(pen)
    painter.setBrush(Qt.BrushStyle.NoBrush)
    for _ in range(4):
        painter.drawLine(-23, -23, -13, -23)
        painter.drawLine(-23, -23, -23, -13)
        painter.rotate(90)
    painter.drawEllipse(QPointF(), 14, 14)
    painter.setBrush(pen.color())
    painter.drawEllipse(QPointF(), 5, 5)


class IdlePreview(QLabel):
    """完整遮住巡检原生视频窗口，避免断流后残留旧帧。"""

    def __init__(self):
        super().__init__()
        self.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent, True)

    def paintEvent(self, event):
        paint_idle(QPainter(self), self.rect())


class VideoCanvas(QWidget):
    """用归一化坐标绘制可见线段和 Tag 四角，黑边不参与坐标换算。"""

    def __init__(self):
        super().__init__()
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.image = QImage()
        self.meta = {}
        self.mask = 0

    def present(self, image, meta, mask):
        self.image, self.meta, self.mask = image, meta, mask
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        if self.image.isNull():
            paint_idle(painter, self.rect())
            return
        painter.fillRect(self.rect(), Qt.GlobalColor.black)
        size = self.image.size().scaled(self.size(), Qt.AspectRatioMode.KeepAspectRatio)
        area = QRectF(0, 0, size.width(), size.height())
        area.moveCenter(QRectF(self.rect()).center())
        painter.setRenderHints(QPainter.RenderHint.Antialiasing | QPainter.RenderHint.SmoothPixmapTransform)
        painter.drawImage(area, self.image)
        painter.setClipRect(area)

        def point(pair):
            return QPointF(area.left() + pair[0] * area.width(), area.top() + pair[1] * area.height())

        lines = self.meta.get('line')
        if self.mask & LINE and isinstance(lines, list):
            for color, width in (('#153229', 5), ('#49f2a4', 3)):
                painter.setPen(QPen(QColor(color), width))
                for start, end in lines:
                    painter.drawLine(point(start), point(end))
        tags = self.meta.get('tag')
        if self.mask & TAG and isinstance(tags, list):
            font = QFont(self.font())
            font.setBold(True)
            font.setPixelSize(13)
            painter.setFont(font)
            for number, corners in tags:
                polygon = QPolygonF([point(pair) for pair in corners])
                for color, width in (('#112d47', 4), ('#55d7ff', 2)):
                    painter.setPen(QPen(QColor(color), width))
                    painter.drawPolygon(polygon)
                box = polygon.boundingRect()
                text = f'Tag {number}'
                width = painter.fontMetrics().horizontalAdvance(text) + 14
                # 沿侧边标号，避免挡住从标记上下方经过的胶带。
                x = box.right() + 5 if box.right() + 5 + width <= area.right() else box.left() - width - 5
                x = max(area.left(), x)
                y = max(area.top(), min(box.top(), area.bottom() - 22))
                label = QRectF(x, y, width, 22)
                painter.setPen(Qt.PenStyle.NoPen)
                painter.setBrush(QColor('#095577'))
                painter.drawRoundedRect(label, 3, 3)
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.setPen(Qt.GlobalColor.white)
                painter.drawText(label, Qt.AlignmentFlag.AlignCenter, text)


class LiveCard(QFrame):
    """共用直播布局和播放开关。发现只在点击播放后启动。"""

    def __init__(self, name, get_client, surface):
        super().__init__()
        self.name = name
        self.get_client = get_client
        self.identity = None
        self.last = 0.
        self.setObjectName('previewCard')
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)
        header = QHBoxLayout()
        title = QLabel(name + '相机')
        title.setObjectName('cardTitle')
        header.addWidget(title)
        self.state = QLabel('未播放')
        self.state.setObjectName('playbackStatus')
        header.addWidget(self.state)
        header.addStretch()
        self.aircraft = QLabel()
        self.aircraft.setObjectName('mutedLabel')
        header.addWidget(self.aircraft)
        layout.addLayout(header)
        layout.addWidget(surface, 1)
        self.controls = controls = QHBoxLayout()
        self.notice = ElidedLabel()
        self.notice.setObjectName('mutedLabel')
        controls.addWidget(self.notice, 1)
        self.play = QPushButton()
        self.play.setObjectName('liveButton')
        self.play.setToolTip(f'播放{name}直播')
        self.play.setIcon(media_icon('play'))
        self.play.setAccessibleName(f'播放或停止{name}预览')
        self.play.setProperty('role', 'primary')
        self.play.clicked.connect(self._toggle)
        controls.addWidget(self.play)
        layout.addLayout(controls)
        self.poll = QTimer(self, interval=500)
        self.poll.timeout.connect(self._discover)

    def _toggle(self):
        if self.poll.isActive():
            self.shutdown()
        else:
            self.notice.clear()
            self.state.setText('连接中')
            self.play.setIcon(media_icon('stop'))
            self.play.setToolTip(f'停止{self.name}预览')
            self.poll.start()
            self.started = time.monotonic()
            self._discover()

    def hideEvent(self, event):
        self.shutdown()
        super().hideEvent(event)

    def shutdown(self, error=''):
        self.poll.stop()
        self.identity = None
        self.last = 0.
        self.aircraft.clear()
        self.play.setIcon(media_icon('play'))
        self.play.setToolTip(f'播放{self.name}直播')
        self.state.setText('未播放')
        self.notice.setText(error)


class InspectionPreview(LiveCard):
    """只读机载通告。播放期间锁定发布端和地址，不跟随切机。"""

    def __init__(self, get_client):
        stack = QStackedWidget()
        stack.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        stack.addWidget(IdlePreview())
        super().__init__('巡检', get_client, stack)
        self.stack = stack
        self.player = None

    def _discover(self):
        try:
            client = self.get_client()
            data = client.status() if client else {}
            if not data.get('service_available'):
                if self.identity or data.get('last_error') or time.monotonic() - self.started > 6:
                    self.shutdown(data.get('last_error') or '未发现巡检服务')
                return
            if data.get('interface_version') != '3.2':
                return self.shutdown('巡检视频接口版本不兼容')
            if not data.get('running'):
                return self.shutdown('巡检未开流，请在巡检设置中检查真机摄像头')
            url = data.get('rtsp_url', '')
            address = urlsplit(url)
            if address.scheme != 'rtsp' or not address.hostname or address.port == 0:
                return self.shutdown('巡检服务未提供有效播放地址')
            identity = (data.get('publisher'), url)
            if self.identity and self.identity != identity:
                return self.shutdown('巡检来源已变更，请重新播放')
            if not self.identity:
                self.identity = identity
                # VideoStatus 没有飞机编号。仅识别项目的 /uavNNN/rectified 路径。
                parts = address.path.strip('/').split('/')
                self.source = (parts[0] if len(parts) == 2 and parts[1] == 'rectified'
                               and parts[0].startswith('uav') and parts[0][3:].isdigit()
                               else address.hostname)
                self.aircraft.setText(self.source)
                self._start(url)
                return
            now = time.monotonic()
            if not self.last and now - self.since > 10:
                self.shutdown('巡检首帧超时，请检查地面中继')
            elif self.last and now - self.last > 2:
                self.shutdown('巡检图传中断')
            elif self.last and now - self.since >= 1:
                self.aircraft.setText(f'{self.source}    {self.frames / (now - self.since):.1f} fps')
                self.frames, self.since = 0, now
                self.notice.setText(preview_notice(url)[0])
        except Exception as exc:
            self.shutdown(str(exc))

    def _start(self, url):
        """每次播放创建独立的视频输出，旧会话的迟到帧不能覆盖占位图。"""
        self.since, self.frames = time.monotonic(), 0
        self.video = QVideoWidget()
        self.video.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.stack.addWidget(self.video)
        self.player = QMediaPlayer(self.video)
        self.player.setVideoOutput(self.video)
        self.video.videoSink().videoFrameChanged.connect(self._frame)
        self.player.errorOccurred.connect(self._failed)
        self.player.setSource(QUrl(url))
        self.player.play()

    def _failed(self, error, detail):
        if self.player and self.sender() == self.player:
            self.shutdown(detail or '巡检播放失败')

    def _frame(self, frame):
        if not self.player or self.sender() != self.video.videoSink() or not frame.isValid():
            return
        if not self.last:
            self.stack.setCurrentWidget(self.video)
            self.state.setText('直播中')
            self.since = time.monotonic()
        self.frames += 1
        self.last = time.monotonic()

    def shutdown(self, error=''):
        super().shutdown(error)
        if self.player:
            player, self.player = self.player, None
            self.stack.setCurrentIndex(0)
            player.stop()
            player.setVideoOutput(None)
            self.stack.removeWidget(self.video)
            self.video.deleteLater()


class DowncamPreview(LiveCard):
    """停止预览不修改录像开关。"""

    def __init__(self, get_client):
        canvas = VideoCanvas()
        super().__init__('下视', get_client, canvas)
        self.canvas = canvas
        self.stream = None
        self.line = QPushButton('巡线')
        self.line.setObjectName('trackLayer')
        self.tag = QPushButton('Tag')
        for button in (self.line, self.tag):
            button.setCheckable(True)
            button.setProperty('layer', True)
            button.setAccessibleName(button.text() + "独立观测")
            button.setToolTip('独立检测，仅供观察，不参与飞行控制')
            button.toggled.connect(self._layers)
            self.controls.insertWidget(self.controls.count() - 2, button)
        self.paint_timer = QTimer(self, interval=16)
        self.paint_timer.timeout.connect(self._refresh)
        self._layers()

    def _layers(self):
        self.mask = (LINE if self.line.isChecked() else 0) | (TAG if self.tag.isChecked() else 0)
        if self.stream:
            self.stream.set_mask(self.mask)
            self.canvas.mask = self.mask
            self.canvas.update()
            self._describe(self.canvas.meta)

    def _discover(self):
        """播放期间核对航机与服务实例，不跟随重启、失联或跨机切换。"""
        try:
            client = self.get_client()
            data = client.downcam_status() if client else {}
            identity = (data.get('aircraft_id'), data.get('api_url'))
            if self.identity and self.identity != identity:
                self.shutdown(data.get('error') or '机载连接已变更，请重新播放')
            elif not all(identity):
                if data.get('error') or time.monotonic() - self.started > 6:
                    self.shutdown(data.get('error') or '未发现下视服务')
            elif data.get('live_version') != 1:
                self.shutdown('请更新机载下视服务')
            elif not self.stream:
                self.identity = identity
                self.aircraft.setText(identity[0])
                self.stream = Stream(identity[1], self.mask)
                self.paint_timer.start()
        except Exception as exc:
            self.shutdown(str(exc))

    def _describe(self, meta):
        if self.stream and self.stream.layer_error:
            self.notice.setText(self.stream.layer_error)
            return
        notes = []
        for bit, name, label in ((LINE, 'line', '巡线'), (TAG, 'tag', 'Tag')):
            if self.mask & bit:
                result = meta.get(name)
                if isinstance(result, dict):
                    notes.append(label + '异常')
                elif result is None:
                    notes.append(label + '等待中')
                elif not result:
                    notes.append('未见黑线' if name == 'line' else '未见 Tag')
        if meta.get('hardware') is False:
            notes.append('软件编码')
        text = '   ·   '.join(notes)
        if text != self.notice.text():
            self.notice.setText(text)

    def _refresh(self):
        stream = self.stream
        if not stream:
            return
        if stream.error:
            self.shutdown(stream.error)
            return
        latest = stream.latest
        if not latest:
            return
        stamp, image, meta = latest
        if stamp == self.last:
            if time.monotonic() - stamp > 1.5:
                self.shutdown('下视图传中断')
            return
        if not self.last:
            self.state.setText('直播中')
        if stream.fps:
            self.aircraft.setText(f'{self.identity[0]}    {stream.fps:.1f} fps')
        self.last = stamp
        self.canvas.present(image, meta, self.mask)
        self._describe(meta)

    def shutdown(self, error=''):
        super().shutdown(error)
        self.paint_timer.stop()
        if self.stream:
            self.stream.close()
        self.stream = None
        self.canvas.present(QImage(), {}, 0)
