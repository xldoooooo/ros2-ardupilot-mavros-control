"""Check capture cleanup and durable session ownership with synthetic fragmented MP4s."""

from collections import deque
from contextlib import contextmanager
from pathlib import Path
import queue
import subprocess
import threading
import time
from unittest.mock import Mock, patch

import pytest

from tests.video.camera_support import SyntheticEncoder
from video_service.camera_app.config import CameraConfig
from video_service.camera_app.controller import CameraController, CameraServiceError
from video_service.media_transfer import UploadQueue
from video_service.onboard_media import OnboardMedia

pytestmark = pytest.mark.integration


@pytest.fixture(scope='module')
def clip(tmp_path_factory):
    """Use the same fragmented MP4 layout as capture, with four generated frames."""
    path = tmp_path_factory.mktemp('synthetic') / 'clip.mp4'
    subprocess.run([
        'ffmpeg', '-v', 'error', '-nostdin', '-f', 'lavfi', '-i', 'color=size=32x24:rate=4',
        '-frames:v', '4', '-c:v', 'libx264', '-movflags', '+frag_keyframe+empty_moov+default_base_moof',
        str(path),
    ], check=True)
    return path.read_bytes()


@pytest.fixture
def encoder():
    return SyntheticEncoder()


@pytest.fixture
def media(tmp_path, monkeypatch, clip, encoder):
    """Keep real control, archive and SQLite code, replacing capture, network and scheduling."""
    for key in ('CONFIG', 'RUNTIME_DIR', 'STATE_DIR'):
        monkeypatch.setenv('VIDEO_SERVICE_' + key, str(tmp_path / key))
    camera = CameraController(initial_config=CameraConfig(
        device='/dev/video-test', video_directory=str(tmp_path), image_directory=str(tmp_path),
    ), persist_config=False)

    def capture(_config, partial, **_kwargs):
        partial.write_bytes(clip)
        encoder.start(camera, partial)

    for operation in ('_preflight', '_start_mediamtx', '_wait_for_rtsp_stream', '_apply_lens_controls'):
        monkeypatch.setattr(camera, operation, Mock())
    monkeypatch.setattr(camera, '_start_ffmpeg', capture)
    with patch.object(UploadQueue, 'start'), patch.object(OnboardMedia, '_loop', lambda self: None):
        service = OnboardMedia(camera, {
            'cache_directory': tmp_path, 'upload_target': 'local', 'upload_root': '/offline',
        }, 'uav002')
    service._notify = service._poll_delivery = Mock()
    try:
        service.begin('onboard-flight')
        camera.start()
        yield service
    finally:
        camera.close()
        service.close()


def _poll(media):
    """Run one failed-camera poll without starting a real forwarding process."""
    assert media.controller.status()['state'] in {'error', 'stopped'}
    with patch.object(media._shutdown, 'wait', side_effect=[False, True]):
        media._loop()


@contextmanager
def _pause_cleanup(camera, encoder):
    """Hold only the monitor's asynchronous cleanup, leaving stop and restart runnable."""
    resume, done = threading.Event(), threading.Event()
    cleanup = camera._cleanup_failed_pipeline

    def delayed(owner):
        try:
            resume.wait()
            cleanup(owner)
        finally:
            done.set()

    with patch.object(camera, '_cleanup_failed_pipeline', delayed):
        encoder.monitor.run()
        try:
            yield
        finally:
            resume.set()
            assert done.wait(10)


def _videos(media):
    return [r for r in media.queue.records() if r['kind'] == 'video']


def _queue_snapshot(media, *, generation=41, stamp_ns=None, local=False):
    """Exercise the actual callback and worker queue while keeping ROS offline."""
    from video_service.onboard_video_node import OnboardVideoNode, VideoCapture

    node = Mock(_controller=media.controller, _media=None if local else media, _capture_queue=queue.Queue(maxsize=256),
                _seen_capture_keys=set(), _seen_capture_order=deque(maxlen=1024))
    command = VideoCapture(
        kind=VideoCapture.KIND_GCS_WAYPOINT, source_id='first', sequence=52,
        mission_sequence=18, waypoint_index=1, photo_no='old', lease_generation=generation,
    )
    command.header.stamp.sec, command.header.stamp.nanosec = divmod(
        time.time_ns() if stamp_ns is None else stamp_ns, 1_000_000_000,
    )
    node._shutdown.is_set.side_effect = [False, True]
    OnboardVideoNode._on_capture(node, command)
    return node


@pytest.mark.parametrize('restart', ['before_callback', 'after_callback', 'none'])
def test_camera_only_snapshot_uses_the_original_recording(media, encoder, restart):
    """No upload service is necessary to check ownership of the local camera frame."""
    from video_service.onboard_video_node import OnboardVideoNode

    camera = media.controller
    stamp = time.time_ns()
    if restart == 'before_callback':
        camera.stop()
        camera.start()
    node = _queue_snapshot(media, local=True, stamp_ns=stamp)
    if restart == 'after_callback':
        camera.stop()
        camera.start()

    def read_frame(command, **kwargs):
        Path(command[-1]).write_bytes(b'current-frame')
        return subprocess.CompletedProcess(command, 0)

    with (patch.object(encoder.child, 'poll', return_value=None),
          patch.object(subprocess, 'run', side_effect=read_frame) as reader):
        OnboardVideoNode._capture_loop(node)
    _, success, path, detail = node._publish_capture_result.call_args.args
    if restart == 'none':
        assert success and Path(path).read_bytes() == b'current-frame'
    else:
        reader.assert_not_called()
        assert not success and not path and detail


@pytest.mark.parametrize('already_bound', [True, False])
def test_delayed_snapshot_received_after_new_recording(media, tmp_path, already_bound):
    """A delayed ROS callback must not take a picture from an already restarted recorder."""
    from video_service.onboard_video_node import CommandResult, ControlStatus, OnboardVideoNode

    camera = media.controller
    old_stamp = time.time_ns()
    camera.stop()
    media.finish()
    assert media.begin('onboard-flight')
    camera.start()
    node = _queue_snapshot(media, stamp_ns=old_stamp)
    if already_bound:
        status = ControlStatus(
            control_mode=ControlStatus.MODE_WAYPOINT, lease_owner='third', lease_generation=43,
            active_command_source_id='first', active_command_lease_generation=42, active_command_sequence=18,
        )
        status.header.stamp.sec, status.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
        OnboardVideoNode._on_flight_status(node, status)
    old = CommandResult(command='waypoints', status=CommandResult.STATUS_RUNNING,
                        source_id='first', sequence=18, lease_generation=41)
    old.header.stamp.sec, old.header.stamp.nanosec = divmod(old_stamp, 1_000_000_000)
    OnboardVideoNode._on_mission_result(node, old)
    with patch.object(camera, 'request_snapshot', return_value={'path': str(tmp_path / 'new.jpg')}) as snap:
        OnboardVideoNode._capture_loop(node)
    snap.assert_not_called()
    assert not node._publish_capture_result.call_args.args[1]
    assert media.session['source_id'] == ('first' if already_bound else 'onboard-flight')
    assert media.session.get('lease_generation', 0) == (42 if already_bound else 0)
    assert media.session['mission_sequence'] == (18 if already_bound else 0)


def test_reused_capture_id_and_delayed_landing_have_original_grant(media, tmp_path):
    """A fresh capture with the same source, ticket and camera ID is a distinct operation."""
    from video_service.onboard_video_node import CommandResult, OnboardVideoNode, VideoCapture

    node = _queue_snapshot(media, generation=0)
    command = VideoCapture(kind=VideoCapture.KIND_GCS_WAYPOINT, source_id='first', sequence=52,
                           mission_sequence=18, waypoint_index=1, lease_generation=42)
    command.header.stamp.sec, command.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
    OnboardVideoNode._on_capture(node, command)
    OnboardVideoNode._on_capture(node, command)
    assert node._capture_queue.qsize() == 2
    node._shutdown.is_set.side_effect = [False, False, True]
    photo = tmp_path / 'new.jpg'
    photo.write_bytes(b'new')
    with patch.object(media.controller, 'request_snapshot', return_value={'path': str(photo)}) as snap:
        OnboardVideoNode._capture_loop(node)
    snap.assert_called_once()
    assert [call.args[1] for call in node._publish_capture_result.call_args_list] == [False, True]
    image, = (r for r in media.queue.records() if r['kind'] == 'image')
    assert image['metadata']['lease_generation'] == media.session['lease_generation'] == 42
    # A late callback can carry a fresh publication stamp, but it cannot switch a bound owner.
    late = CommandResult(command='waypoints', status=CommandResult.STATUS_RUNNING,
                         source_id='first', sequence=18, lease_generation=41)
    late.header.stamp.sec, late.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
    OnboardVideoNode._on_mission_result(node, late)
    assert media.session['lease_generation'] == 42
    for generation in (41, 42):
        land = CommandResult(command='land', final=True, status=CommandResult.STATUS_SUCCEEDED,
                             source_id='first', sequence=19, lease_generation=generation)
        land.header.stamp.sec, land.header.stamp.nanosec = divmod(time.time_ns(), 1_000_000_000)
        OnboardVideoNode._on_mission_result(node, land)
        assert ('landed_at' in media.session) == (generation == 42)


@pytest.mark.parametrize('active_at_enqueue', [True, False])
def test_queued_snapshot_cannot_move_to_next_recording(media, tmp_path, active_at_enqueue):
    """Restart before dequeue must reject a stale command without taking a new photo."""
    from video_service.onboard_video_node import OnboardVideoNode

    camera = media.controller
    media.update_mission('first', 18, 41)
    if active_at_enqueue:
        node = _queue_snapshot(media)
    camera.stop()
    media.finish()
    if not active_at_enqueue:
        node = _queue_snapshot(media)
    assert media.begin('second')
    camera.start()
    media.update_mission('second', 19)
    owner = dict(media.session)
    with patch.object(camera, 'request_snapshot', return_value={'path': str(tmp_path / 'new.jpg')}) as snap:
        OnboardVideoNode._capture_loop(node)
    snap.assert_not_called()
    node._publish_capture_result.assert_called_once()
    command, ok, path, detail = node._publish_capture_result.call_args.args
    assert command.mission_sequence == 18 and command.sequence == 52
    assert ok is False and path == '' and detail
    assert media.session == owner
    assert not [r for r in media.queue.records() if r['kind'] == 'image']


@pytest.mark.parametrize('restart_at', ['before_lock', 'during_read'])
def test_snapshot_rechecks_recording_while_waiting_and_reading(media, tmp_path, restart_at, encoder):
    """A new RTSP stream must never be reported as the previous recording's frame."""
    camera = media.controller
    original = camera.status()['recording_id']

    def restart():
        camera.stop()
        media.finish()
        assert media.begin('second')
        camera.start()

    if restart_at == 'before_lock':
        restart()
    run = subprocess.run

    def read_frame(command, **kwargs):
        if not str(command[-1]).endswith('.tmp.jpg'):
            return run(command, **kwargs)
        encoder.child.poll.return_value = 1
        restart()
        Path(command[-1]).write_bytes(b'unknown recording')
        return subprocess.CompletedProcess(command, 0)

    with (patch.object(encoder.child, 'poll', return_value=None),
          patch.object(subprocess, 'run', side_effect=read_frame) as reader):
        with pytest.raises(CameraServiceError, match='录像'):
            camera.request_snapshot(kind='gcs', photo_no='old', recording_id=original)
    if restart_at == 'before_lock':
        reader.assert_not_called()
    else:
        assert [p.read_bytes() for p in tmp_path.glob('*.jpg')] == [b'unknown recording']
    assert not camera.status()['last_snapshot_file']


@pytest.mark.parametrize('restart_before_return', [False, True])
def test_late_snapshot_stays_with_its_recording(media, tmp_path, restart_before_return):
    """Stopping or restarting after writing a JPG cannot open or change another session."""
    from video_service.onboard_video_node import OnboardVideoNode

    camera = media.controller
    old = media.session['session_id']
    media.update_mission('first', 18, 41)
    photo = tmp_path / 'late.jpg'
    node = _queue_snapshot(media)

    def finish_during_snapshot(**kwargs):
        assert kwargs['recording_id'] == camera.status()['recording_id']
        photo.write_bytes(b'queued image')
        camera.stop()
        media.finish()
        if restart_before_return:
            assert media.begin('second')
            camera.start()
            media.update_mission('second', 19)
        return {'path': str(photo)}

    with patch.object(camera, 'request_snapshot', side_effect=finish_during_snapshot):
        OnboardVideoNode._capture_loop(node)
    node._publish_capture_result.assert_called_once()
    assert node._publish_capture_result.call_args.args[1] is True
    image, = (r for r in media.queue.records() if r['kind'] == 'image')
    assert image['session_id'] == old
    assert image['metadata']['sequence'] == 52 and image['metadata']['mission_sequence'] == 18
    if restart_before_return:
        assert media.session['source_id'] == 'second' and media.session['mission_sequence'] == 19
    else:
        assert media.session is None
        assert media.begin('second')
        camera.start()
    assert media.session['session_id'] != old
    camera.stop()
    media.finish()
    assert len(_videos(media)) == 2
    assert media.begin('third')
    camera.start()


@pytest.mark.parametrize('poll_first', [True, False])
def test_capture_failure_waits_for_playable_archive(media, poll_first, encoder):
    """The two poll orders must persist the same one recoverable recording and error."""
    path = media.controller.status()['recording_file']
    with _pause_cleanup(media.controller, encoder):
        if poll_first:
            _poll(media)
            assert not _videos(media)
            assert media.session
    _poll(media)
    media.controller.stop()
    media.finish()
    video, = _videos(media)
    assert video['path'] == path and video['state'] == 'held'
    assert 'FFmpeg' in video['metadata']['error']
    assert len([r for r in media.queue.records() if r.get('event') == 'session_end']) == 1


def test_restart_before_old_cleanup_preserves_both_sessions(media, encoder):
    """A delayed monitor cannot publish into, stop or replace the next camera instance."""
    first = media.session['session_id']
    first_path = media.controller.status()['recording_file']
    with _pause_cleanup(media.controller, encoder):
        media.begin('second')
        _poll(media)
        second = media.session['session_id']
        second_path = media.controller.start()['recording_file']
    assert media.controller.status()['state'] == 'running'
    media.controller.stop()
    media.finish()
    assert first != second
    assert [(r['session_id'], r['path']) for r in _videos(media)] == [
        (first, first_path), (second, second_path),
    ]


def test_poll_during_verification_and_before_next_start(media, encoder):
    """Neither an in-flight check nor a previous attempt's error may end a new session."""
    run = subprocess.run

    def checking(*args, **kwargs):
        _poll(media)
        assert not _videos(media)
        return run(*args, **kwargs)

    with patch('video_service.camera_app.controller.subprocess.run', side_effect=checking) as check:
        with _pause_cleanup(media.controller, encoder):
            pass
        assert check.call_count == 1
    _poll(media)
    media.begin('next')
    _poll(media)
    assert media.session and media.session['source_id'] == 'next'
    media.controller.start()
    assert not media.begin('duplicate')
    media.controller.stop()
    media.finish()
    first, second = _videos(media)
    assert first['path'] and second['path'] and first['path'] != second['path']
    assert first['metadata']['error'] and not second['metadata']['error']


def test_capture_failure_and_verification_timeout_preserve_both_causes(media, encoder):
    """Failed verification must not hide the capture error or leave the session pending."""
    partial = Path(media.controller.status()['partial_recording_file'])
    with patch('video_service.camera_app.controller.subprocess.run',
               side_effect=subprocess.TimeoutExpired('ffmpeg', 6)):
        with _pause_cleanup(media.controller, encoder):
            pass
    _poll(media)
    video, = _videos(media)
    assert not video['path'] and partial.is_file()
    assert 'FFmpeg' in video['metadata']['error'] and 'timed out' in video['metadata']['error']


def test_stop_reports_rename_failure_once_and_keeps_partial(media):
    """Preserve the file and diagnosis even across another idempotent stop."""
    partial = Path(media.controller.status()['partial_recording_file'])
    with patch('video_service.camera_app.controller.os.replace', side_effect=OSError('rename refused')) as rename:
        media.controller.stop()
    status = media.controller.stop()
    media.finish()
    assert rename.call_count == 1 and partial.is_file()
    assert status['partial_recording_file'] == str(partial)
    assert 'rename refused' in status['last_error']
    video, = _videos(media)
    assert not video['path'] and 'rename refused' in video['metadata']['error']


@pytest.mark.parametrize('content', ['missing', 'empty', 'junk', 'header', 'image'])
def test_invalid_capture_is_not_offered_as_an_original(media, content, clip):
    """A video stream descriptor in a fragmented MP4 does not guarantee any frames."""
    partial = Path(media.controller.status()['partial_recording_file'])
    if content == 'missing':
        partial.unlink()
    else:
        partial.write_bytes({
            'empty': b'', 'junk': b'garbage', 'header': clip[:clip.index(b'moof') - 4],
            'image': b'P6\n2 2\n255\nabcdefghijkl',  # A decodable standalone PPM image.
        }[content])
    status = media.controller.stop()
    media.finish()
    video, = _videos(media)
    assert not video['path'] and not status['last_recording_file']
    assert video['metadata']['error'] and status['last_error']
    assert partial.is_file() == (content != 'missing')


@pytest.mark.parametrize('failure', ['preflight', 'configuration'])
def test_failed_start_after_normal_stop_does_not_reuse_old_file(media, failure):
    """A successfully stopped recording must not be attributed to a later failed start."""
    first = media.controller.stop()['last_recording_file']
    media.finish()
    assert Path(first).is_file()
    media.begin('next')
    if failure == 'configuration':
        with patch.object(CameraConfig, 'from_dict', side_effect=ValueError('configuration failed')):
            with pytest.raises((CameraServiceError, ValueError), match='configuration failed'):
                media.controller.start({})
    else:
        media.controller._preflight.side_effect = CameraServiceError('preflight failed')
        with pytest.raises(CameraServiceError, match='preflight failed'):
            media.controller.start()
    _poll(media)
    good, failed = _videos(media)
    assert good['path'] == first and not good['metadata']['error']
    assert not failed['path'] and f'{failure} failed' in failed['metadata']['error']
