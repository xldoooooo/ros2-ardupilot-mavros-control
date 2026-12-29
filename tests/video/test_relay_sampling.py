"""Compare CPU and GPU timestamp selection using synthetic frames and software codecs only."""

from argparse import Namespace
from contextlib import nullcontext
from fractions import Fraction
import signal
import subprocess

import av
import cv2
import numpy as np
import pytest

from tests.video.support import calibration_file
from video_service.ground_relay import build_command, frame_step, validate_source
from video_service.relay_calibration import Calibration
from video_service.relay_cpu import run_cpu

pytestmark = pytest.mark.integration


@pytest.fixture
def relay(tmp_path):
    """Keep worker settings local to each test, including signal handlers and OpenCV threads."""
    args = Namespace(input=str(tmp_path / 'source.mp4'), output=str(tmp_path / 'corrected.mp4'),
                     cpu_threads=1, gop=60, bitrate_value=1000000, chroma_location='left',
                     duration=None, frames=None, progress=None, fps=30)
    handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    threads = cv2.getNumThreads()
    try:
        yield args, Calibration(calibration_file(tmp_path), 'left')
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        cv2.setNumThreads(threads)


def _source(path, camera, clock, ticks):
    """Encode frame numbers as luma and keep the selected input time base even for coarse clocks."""
    with av.open(path, 'w', options={'video_track_timescale': str(clock)}) as container:
        stream = container.add_stream('libx264', rate=60)
        stream.width, stream.height, stream.pix_fmt = camera.width, camera.height, 'yuv420p'
        stream.time_base = stream.codec_context.time_base = Fraction(1, clock)
        stream.codec_context.max_b_frames = 0
        stream.options = {'crf': '0'}
        for index, pts in enumerate(ticks):
            pixels = np.full((camera.height * 3 // 2, camera.width), 128, np.uint8)
            pixels[:camera.height] = 16 + index * 3
            frame = av.VideoFrame.from_ndarray(pixels, format='yuv420p')
            frame.pts, frame.time_base = pts, stream.time_base
            container.mux(stream.encode(frame))
        container.mux(stream.encode())


def _gpu_selector(args, camera):
    """Exercise the actual FFmpeg select expression without creating GPU devices."""
    probe = Namespace(**vars(args), ffmpeg='ffmpeg', ffprobe='ffprobe', device='auto',
                      bitrate='1M', color_range='auto')
    if camera is not None:
        validate_source(probe, camera)
    command = build_command(probe, 'intel', 'unused.cl', probe=True)
    filters = command[command.index('-vf') + 1]
    assert ',select=' in filters
    selector = 'select=' + filters.split(',select=', 1)[1]
    subprocess.run(['ffmpeg', '-v', 'error', '-i', args.input, '-vf', selector, '-c:v', 'libx264',
                    '-crf', '0', '-enc_time_base', '1/90000', '-fps_mode', 'passthrough', args.output],
                   check=True, capture_output=True, timeout=10)


@pytest.mark.parametrize('backend', ['cpu', 'gpu-select'])
@pytest.mark.parametrize('clock,fps,phase,expected', [
    (1000000, 60, 0, range(60)),
    (1000000, 60, 1, range(60)),
    (1000, 60, 1, range(60)),
    (90000, 60, 0, range(60)),
    (1000000, 30, 1, range(0, 60, 2)),
    (90000, 30, 0, range(0, 60, 2)),
    (1000000, 24, 1, [i for i in range(60) if i % 5 in (0, 3)]),
    (60, 24, 0, [i for i in range(60) if i % 5 in (0, 3)]),
    (120, 29.97, 0, [0, *range(3, 60, 2)]),
    (1000000, 29.97, 0, [0, *range(3, 60, 2)]),
    # A full tick early must not steal the real boundary frame. The half-second gap stays empty.
    (90000, 60, None, [0, 2, 4, 5, 7]),
])
def test_timestamp_sampling(relay, backend, clock, fps, phase, expected):
    """Quantization of both the first and current frame can shift a boundary by nearly one tick."""
    ticks = ([round((i + phase) * clock / 60) - round(phase * clock / 60) for i in range(60)]
             if phase is not None else [0, 1499, 1500, 2999, 3000, 45000, 46499, 46500])
    _check_sampling(relay, backend, clock, fps, ticks, expected, probe=fps in (24, 29.97))


# Removing every sixth frame drops the average to 50 fps but leaves the 60 Hz capture grid.
_GAPPED = [round(i * 1000000 / 60) for i in range(60) if i % 6 != 3]


@pytest.mark.parametrize('backend', ['cpu', 'gpu-probed', 'gpu-unknown'])
@pytest.mark.parametrize('clock,fps,ticks,expected', [
    (1000000, 60, _GAPPED, range(50)),
    # 50/25 looks integral, but selecting every other surviving frame shifts the sample times.
    (1000000, 25, _GAPPED, [i for i in range(50) if i % 10 in (0, 3, 4, 7, 8)]),
    (600, 60, [0, 10, 20, 30, 40, 50, 60, 69, 70, 80, 90, 100, 110, 119, 120],
     [0, 1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 14]),
])
def test_variable_rate_sampling(relay, backend, clock, fps, ticks, expected):
    """Preserve capture gaps and never take a frame one tick before the real boundary."""
    _check_sampling(relay, backend, clock, fps, ticks, expected, probe=backend == 'gpu-probed')


def _check_sampling(relay, backend, clock, fps, ticks, expected, *, probe):
    """Verify the actual retained image IDs, PTS and CPU output duration."""
    args, camera = relay
    args.fps = fps
    _source(args.input, camera, clock, ticks)
    if backend == 'cpu':
        run_cpu(args, camera)
    else:
        _gpu_selector(args, camera if probe else None)
    with av.open(args.output) as container:
        stream = container.streams.video[0]
        frames = list(container.decode(stream))
        ids = [round((float(f.to_ndarray()[camera.height // 2, camera.width // 2]) - 16) / 3) for f in frames]
        assert ids == list(expected)
        pts = [round(ticks[i] * 90000 / clock) for i in expected]
        assert [f.pts * f.time_base * 90000 for f in frames] == pts
        if backend == 'cpu':
            assert stream.duration * stream.time_base * 90000 == pts[-1] + round(90000 / fps)


def test_fixed_rate_probe_keeps_integer_step(relay):
    """A constant 60 Hz stream can still use the GPU encoder's 30 Hz rate-control path."""
    args, camera = relay
    args.ffprobe = 'ffprobe'
    _source(args.input, camera, 90000, [i * 1500 for i in range(60)])
    validate_source(args, camera)
    assert frame_step(args) == 2


@pytest.mark.parametrize('bad_pts,error', [(None, 'no timestamp'), (1000, 'backwards'), (1500, 'backwards')])
def test_cpu_rejects_invalid_timestamps_before_sampling(relay, monkeypatch, bad_pts, error):
    """Inject the discontinuity after decode, before muxers can normalize or reject it."""
    args, camera = relay
    _source(args.input, camera, 90000, [0, 1500, 3000])
    with av.open(args.input) as source:
        frames = list(source.decode(video=0))
    frames[-1].pts = bad_pts
    open_file = av.open
    with open_file(args.input) as source:
        reader = Namespace(streams=source.streams, decode=lambda stream: iter(frames))
        monkeypatch.setattr(av, 'open', lambda path, *a, **kw:
                            nullcontext(reader) if path == args.input else open_file(path, *a, **kw))
        with pytest.raises(ValueError, match=error):
            run_cpu(args, camera)
