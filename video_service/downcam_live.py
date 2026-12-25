"""On-demand downcam preview worker. No ROS, flight state or calibration jobs.

Input is the shared camera's JPEG stream. Output is a sequence of length-prefixed
JSON observations and H.264 access units, paired before leaving the aircraft.
"""

import json
import os
import queue
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from contextlib import closing
from pathlib import Path

# 30 Hz preview, independent observations at 15 Hz and 10 Hz.
FPS = 30
WIDTH, HEIGHT = 960, 600
BITRATE = '1500k'
LINE, TAG = 1, 2
HEADER = struct.Struct('!II')
MAX_METADATA, MAX_PACKET = 65536, 4 << 20


def send_frame(stream, meta, packet=b''):
    """One complete packet per frame, or a terminal error without video."""
    data = json.dumps(meta, separators=(',', ':'), allow_nan=False).encode()
    try:
        stream.write(HEADER.pack(len(data), len(packet)) + data + packet)
    except BrokenPipeError:
        # Closing the viewer intentionally closes the pipe.
        raise SystemExit(0) from None
    stream.flush()


def read_frame(stream):
    """Reject oversized and truncated frames before handing them to the decoder."""
    def read(size):
        data = stream.read(size)
        if len(data) != size:
            raise EOFError('下视视频连接已断开')
        return data

    info, size = HEADER.unpack(read(HEADER.size))
    if not 0 < info <= MAX_METADATA or size > MAX_PACKET:
        raise ValueError('下视视频帧长度异常')
    meta = json.loads(read(info))
    if not size:
        raise RuntimeError(meta.get('error') or '下视视频已停止')
    return meta, read(size)


class EncoderError(RuntimeError):
    """Only encoder failures are eligible for software fallback."""


class Observations:
    """Sample each enabled detector independently, never write to the flight path."""

    def __init__(self):
        self.mask = 0
        self.history = {LINE: deque(maxlen=12), TAG: deque(maxlen=12)}
        self.lock = threading.Lock()
        self.stop = threading.Event()

    def configure(self, mask):
        with self.lock:
            for key, history in self.history.items():
                if (mask ^ self.mask) & key:
                    history.clear()
            self.mask = mask

    def for_frame(self, stamp):
        """Hold only until the next sample period, never show a future observation."""
        with self.lock:
            result = {'mask': self.mask}
            for key, name, period in ((LINE, 'line', 2), (TAG, 'tag', 3)):
                if self.mask & key:
                    for when, value in reversed(self.history[key]):
                        if when <= stamp:
                            # Allow one UVC interval of jitter between independent readers.
                            if isinstance(value, dict) or stamp - when <= (period + .5) * 1e9 / FPS:
                                result[name] = value
                            break
            return result

    def observe(self, profile, key):
        """Consume selected shared grayscale frames only while this layer is enabled."""
        from correction_service.shared_camera import Reader

        while not self.stop.is_set():
            if not self.mask & key:
                self.stop.wait(.05)
                continue
            try:
                detect = detector(profile, key)
                with closing(Reader(profile, hz=15 if key == LINE else 10)) as reader:
                    while self.mask & key and not self.stop.is_set():
                        frame = reader.latest()
                        if frame is None:
                            continue
                        value = detect(frame)
                        with self.lock:
                            if self.mask & key:
                                self.history[key].append((frame.mono_ns, value))
            except Exception as exc:
                # A missing detector must not stop the other layer or recording.
                print(f'Preview detector {key}: {exc}', file=sys.stderr)
                with self.lock:
                    self.history[key].append((time.monotonic_ns(), {'error': True}))
                self.stop.wait(2)


def detector(profile, key):
    """Return normalized raw-image coordinates. No position correction or pose input."""
    import numpy as np

    size = np.array([profile.camera.width, profile.camera.height])
    if key == LINE:
        from line_follow.config import load_settings
        from line_follow.detector import Detector

        settings = load_settings(profile.config_dir.parent)
        lines = Detector(settings.image_scale, settings.roi_enabled)

        def find_line(frame):
            result = lines.detect(frame.gray, frame.stamp_ns)
            return [(np.asarray(s).reshape(2, 2) / size).round(5).tolist()
                    for s in result.segments] if result.valid else []

        return find_line

    import _correction_native as native

    # ID and corners only. Search the entire image, including unconfigured IDs.
    tags = native.Detector(.5, False)

    def find_tags(frame):
        ids, corners = tags.detect(frame.gray, set())
        return [[int(i), (np.asarray(c).reshape(4, 2) / (.5 * size)).round(5).tolist()]
                for i, c in zip(ids, corners)][:64]

    return find_tags


def encoder_command(hardware):
    """Keep JPEG decode, resize and H.264 encode on the Intel video device."""
    args = ['ffmpeg', '-nostdin', '-loglevel', 'error', '-threads', '1', '-filter_threads', '1']
    if hardware:
        args += ['-hwaccel', 'vaapi', '-hwaccel_device', '/dev/dri/renderD128',
                 '-hwaccel_output_format', 'vaapi']
    args += ['-probesize', '32', '-analyzeduration', '1', '-f', 'mjpeg',
             '-framerate', str(FPS), '-c:v', 'mjpeg', '-i', 'pipe:0', '-an']
    if hardware:
        args += ['-vf', f'scale_vaapi=w={WIDTH}:h={HEIGHT}:format=nv12',
                 '-c:v', 'h264_vaapi', '-async_depth', '1']
    else:
        args += ['-vf', f'scale={WIDTH}:{HEIGHT}:flags=fast_bilinear,format=yuv420p',
                 '-c:v', 'libx264', '-threads', '1', '-preset', 'ultrafast', '-tune', 'zerolatency']
    return args + ['-g', str(FPS), '-bf', '0', '-b:v', BITRATE, '-maxrate', BITRATE,
                   '-bufsize', BITRATE, '-flush_packets', '1', '-f', 'h264', 'pipe:1']


def stream(reader, layers, hardware):
    """Pair access units in input order. No B frames, frame duplication or dropping."""
    import av

    encoder = subprocess.Popen(encoder_command(hardware), stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    stamps = queue.Queue(maxsize=FPS)
    failure = []
    done = threading.Event()

    def feed():
        try:
            while not done.is_set() and not layers.stop.is_set():
                frame = reader.latest()
                if frame is None:
                    continue
                stamps.put(frame.mono_ns, timeout=1)
                encoder.stdin.write(frame.jpeg)
                encoder.stdin.flush()
        except BrokenPipeError:
            pass
        except Exception as exc:
            failure.append(exc)
        finally:
            try:
                encoder.stdin.close()
            except BrokenPipeError:
                pass

    feeder = threading.Thread(target=feed, daemon=True)
    feeder.start()
    try:
        parser = av.CodecContext.create('h264', 'r')
        while block := os.read(encoder.stdout.fileno(), 65536):
            for packet in parser.parse(block):
                stamp = stamps.get_nowait()
                meta = layers.for_frame(stamp)
                meta['hardware'] = hardware
                send_frame(sys.stdout.buffer, meta, bytes(packet))
        if failure:
            raise failure[0]
        if not layers.stop.is_set():
            raise EncoderError('下视编码器已停止')
    finally:
        done.set()
        if encoder.poll() is None:
            encoder.terminate()
        try:
            encoder.wait(timeout=2)
        except subprocess.TimeoutExpired:
            encoder.kill()
            encoder.wait()
        feeder.join(3)
        encoder.stdout.close()


def main():
    """stdin carries only the two layer bits. Closing it releases all readers."""
    import cv2
    from correction_service.config import load_camera_profile
    from correction_service.shared_camera import Reader

    from project_configuration import config_dir

    cv2.setNumThreads(1)
    profile = load_camera_profile(config_dir() / 'correction')
    layers = Observations()

    def controls():
        while value := os.read(0, 1):
            layers.configure(value[0])
        layers.stop.set()

    threading.Thread(target=controls, daemon=True).start()
    observers = [threading.Thread(target=layers.observe, args=(profile, key), daemon=True)
                 for key in (LINE, TAG)]
    for observer in observers:
        observer.start()
    try:
        with closing(Reader(profile, hz=FPS, gray=False, jpeg=True)) as reader:
            if Path('/dev/dri/renderD128').exists():
                try:
                    return stream(reader, layers, True)
                except EncoderError as exc:
                    print(f'VAAPI preview stopped: {exc}', file=sys.stderr)
            if not layers.stop.is_set():
                stream(reader, layers, False)
    finally:
        layers.stop.set()
        for observer in observers:
            observer.join(1)


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        send_frame(sys.stdout.buffer, {'error': str(exc)[:180]})
