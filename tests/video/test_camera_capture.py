"""Check camera state transitions with a synthetic capture and no Qt, ROS or devices."""

from dataclasses import replace
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from tests.video.camera_support import SyntheticEncoder
from video_service.camera_app import capture_commands, controller
from video_service.camera_app.config import CameraConfig
from video_service.camera_app.controller import CameraController, CameraServiceError


@pytest.fixture
def camera(tmp_path, monkeypatch):
    """Run the actual control sequence up to each device, clock and process boundary."""
    for key in ('CONFIG', 'RUNTIME_DIR', 'STATE_DIR'):
        monkeypatch.setenv('VIDEO_SERVICE_' + key, str(tmp_path / key))
    config = CameraConfig(device='/dev/video-test', fps=30.0, video_directory=str(tmp_path),
                          image_directory=str(tmp_path))
    service = CameraController(initial_config=config, persist_config=False)
    for name in ('_preflight', '_start_mediamtx', '_start_ffmpeg', '_wait_for_rtsp_stream',
                 '_apply_lens_controls'):
        monkeypatch.setattr(service, name, Mock())
    try:
        yield service
    finally:
        service.close()


def test_capture_status_during_each_start_and_stop_stage(camera):
    """A stopped capture can have a ready archive, or a failed partial with its own error."""
    stages = []
    camera._preflight.side_effect = lambda *_: stages.append(camera.status())
    camera._start_ffmpeg.side_effect = lambda *_args, **_kw: stages.append(camera.status())
    camera._wait_for_rtsp_stream.side_effect = lambda *_: stages.append(camera.status())
    idle = camera.status()
    assert (idle['state'], idle['recording_id'], idle['recording_state']) == ('stopped', 0, 'idle')

    active = camera.start()
    assert active['state'] == 'running' and camera.start()['recording_id'] == 1
    before, starting, waiting = stages
    assert all((s['state'], s['recording_state']) == ('starting', 'pending') for s in stages)
    assert not before['started_at'] and starting['started_at'] == active['started_at']
    assert not starting['recording_file'] and not starting['partial_recording_file']
    assert waiting['recording_file'] == active['recording_file']
    partial = Path(active['partial_recording_file'])
    partial.write_bytes(b'fixture')

    def check(*_args, **_kwargs):
        status = camera.status()
        assert (status['state'], status['recording_state']) == ('stopping', 'checking')
        assert not status['recording_file'] and not status['last_recording_file']
        assert status['partial_recording_file'] == str(partial)
        return SimpleNamespace(returncode=0)

    with patch.object(controller.subprocess, 'run', side_effect=check) as verify:
        ready = camera.stop()
        assert camera.stop() == ready
    assert verify.call_count == 1 and ready['recording_state'] == 'ready'
    assert ready['last_recording_file'] == active['recording_file']
    assert not ready['partial_recording_file'] and not ready['started_at']

    camera._wait_for_rtsp_stream.side_effect = CameraServiceError('RTSP failed')
    with pytest.raises(CameraServiceError, match='RTSP failed；录像检查失败：录像文件缺失或为空'):
        camera.start()
    failed = camera.status()
    assert (failed['state'], failed['recording_id'], failed['recording_state']) == ('error', 2, 'failed')
    assert failed['last_recording_file'] == ready['last_recording_file']
    assert not failed['recording_file'] and failed['partial_recording_file'] != str(partial)
    assert camera.stop()['recording_error'] == failed['last_error']


def test_stream_copy_progress_uses_first_positive_sample_and_resets_at_stop(camera, monkeypatch):
    """Parse machine-readable progress even when stream-copy reports a zero frame count."""
    now = Mock(return_value=10.0)
    monkeypatch.setattr(controller, 'time', SimpleNamespace(monotonic=now))
    camera.start()
    status = {}

    def updates():
        now.return_value = 11.0
        yield from ['noise', '=invalid', 'out_time_us=N/A', 'out_time_us=0',
                    'out_time_us=1000000', 'frame=0', 'bitrate=8M', 'speed=1x']
        now.return_value = 15.0
        yield 'out_time_us=5000000'
        status.update(camera.status())
        camera.stop()

    encoder = SyntheticEncoder()
    encoder.start(camera, Path(camera.status()['partial_recording_file']), updates())
    encoder.monitor.run()
    assert status['elapsed_seconds'] == status['media_elapsed_seconds'] == 5.0
    assert status['frame'] == 150 and status['measured_fps'] == 30.0
    assert status['speed'] == '1x' and status['bitrate'] == '8M'
    stopped = camera.stop()
    assert stopped['elapsed_seconds'] == stopped['measured_fps'] == stopped['frame'] == 0
    assert stopped['speed'] == stopped['bitrate'] == ''


@pytest.mark.parametrize('restart', [False, True])
def test_late_ffmpeg_progress_cannot_repopulate_a_stopped_or_replaced_capture(camera, restart):
    """A timed-out monitor still drains stdout and waits, but no longer owns the counters."""
    reading, release = Event(), Event()

    def output():
        yield 'frame=22'
        reading.set()
        release.wait()
        yield from ['frame=42', 'out_time_us=2000000', 'speed=2x', 'bitrate=8M']

    camera.start()
    encoder = SyntheticEncoder()
    encoder.start(camera, Path(camera.status()['partial_recording_file']), output())
    old, worker = encoder.child, encoder.monitor
    worker.start()
    try:
        assert reading.wait(3) and camera.status()['frame'] == 22
        # Simulate the bounded join returning while a final progress block is pending.
        with patch.object(worker, 'join'):
            expected = camera.stop()
        if restart:
            expected = camera.start()
            encoder.start(camera, Path(expected['partial_recording_file']))
    finally:
        release.set()
        worker.join(3)
    assert not worker.is_alive()
    old.wait.assert_called_once_with()
    actual = camera.status()
    for key in ('recording_id', 'recording_file', 'recording_state', 'state',
                'frame', 'media_elapsed_seconds', 'measured_fps', 'speed', 'bitrate'):
        assert actual[key] == expected[key]


@pytest.mark.parametrize('container,muxer', [('mp4', 'mp4'), ('mkv', 'matroska'), ('avi', 'avi')])
def test_camera_probe_and_recording_share_the_exact_v4l2_input(camera, container, muxer):
    """Keep the device mode and timestamps identical when only RTSP needs DRI conversion."""
    config = replace(camera.config, codec='mjpeg', fps=29.97003, container=container)
    probe = SimpleNamespace(returncode=0, stdout=b'\xff\xdd\xff\xda')
    with patch.object(controller.subprocess, 'run', return_value=probe) as run:
        assert camera._mjpeg_has_restart_interval(config)
    mode = run.call_args.args[0]
    mode = mode[mode.index('-f'):mode.index('-i') + 2]
    assert mode == ['-f', 'v4l2', '-input_format', 'mjpeg', '-video_size',
                    f'{config.width}x{config.height}', '-framerate', '29.97', '-i', config.device]
    partial = Path(f'file.partial.{container}')
    tee = camera.build_ffmpeg_command(config, partial)
    converted = camera.build_ffmpeg_command(config, partial, normalize_mjpeg_for_rtsp=True)
    for command in (tee, converted):
        assert command[command.index('-f'):command.index('-i') + 2] == mode
        assert command[command.index('-bsf:v') + 1] == 'setts=pts=N/(29.97*TB):dts=N/(29.97*TB)'
    assert f'|[f={muxer}:' in tee[-1]
    assert converted[converted.index('-f', converted.index('-i')) + 1] == muxer
    assert converted.index(str(partial)) < converted.index('-pix_fmt')


@pytest.mark.parametrize('container,demuxer', [('mp4', 'mov'), ('mkv', 'matroska'), ('avi', 'avi')])
def test_recording_check_requires_a_video_frame_in_the_configured_container(container, demuxer):
    """Do not accept auto-detected images or a descriptor with no decodable output."""
    partial = Path(f'file.partial.{container}')
    command = capture_commands.verify_recording('/test/ffmpeg', container, partial)
    assert command[0] == '/test/ffmpeg'
    assert command[command.index('-abort_on') + 1] == 'empty_output'
    assert command[command.index('-f'):command.index('-map')] == ['-f', demuxer, '-i', str(partial)]
    assert command[command.index('-map'):] == ['-map', '0:V:0', '-frames:v', '1', '-f', 'null', '-']
