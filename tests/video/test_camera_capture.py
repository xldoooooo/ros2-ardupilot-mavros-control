"""Check camera state transitions with a synthetic capture and no Qt, ROS or devices."""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from video_service.camera_app import controller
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

    camera._ffmpeg = Mock(stdout=updates())
    camera._ffmpeg.poll.return_value = 0
    camera._monitor_ffmpeg(camera._ffmpeg)
    assert status['elapsed_seconds'] == status['media_elapsed_seconds'] == 5.0
    assert status['frame'] == 150 and status['measured_fps'] == 30.0
    assert status['speed'] == '1x' and status['bitrate'] == '8M'
    stopped = camera.stop()
    assert stopped['elapsed_seconds'] == stopped['measured_fps'] == stopped['frame'] == 0
    assert stopped['speed'] == stopped['bitrate'] == ''
