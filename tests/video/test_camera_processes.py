"""Exercise camera subprocess ownership through synthetic children and private logs."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from video_service.camera_app.config import CameraConfig
from video_service.camera_app.controller import CameraController, CameraServiceError
from video_service.media_transfer import UploadQueue
from video_service.onboard_media import OnboardMedia


@pytest.fixture
def pipeline(tmp_path, monkeypatch):
    """Keep real start/stop orchestration, replacing all device, network and child operations."""
    for key in ('CONFIG', 'RUNTIME_DIR', 'STATE_DIR'):
        monkeypatch.setenv('VIDEO_SERVICE_' + key, str(tmp_path / key))
    config = CameraConfig(device='/dev/video-test', video_directory=str(tmp_path),
                          image_directory=str(tmp_path))
    camera = CameraController(initial_config=config, persist_config=False,
                              mediamtx_binary=tmp_path / 'server', ffmpeg_binary='test-ffmpeg')
    for name in ('_preflight', '_wait_for_rtsp_stream', '_apply_lens_controls'):
        monkeypatch.setattr(camera, name, Mock())
    monkeypatch.setattr(CameraConfig, 'defaults', lambda: config)
    monkeypatch.setattr(camera, '_port_accepting_connections', lambda _port: True)
    events = []
    server = Mock(pid=41001)
    writer = Mock(pid=41002, stdout=None)
    server.poll.return_value = writer.poll.return_value = None

    def launch(command, **options):
        assert options['start_new_session'] and options['stdin'] == subprocess.DEVNULL
        if command[0] == camera.ffmpeg_binary:
            assert options['stdout'] == subprocess.PIPE
            writer.poll.return_value = None
            writer.log = options['stderr']
            events.append('writer')
            return writer
        assert command == [str(camera.mediamtx_binary), str(camera.paths.mediamtx_config)]
        assert options['stderr'] == subprocess.STDOUT
        server.poll.return_value = None
        server.log = options['stdout']
        events.append('server')
        return server

    def wait(child, timeout=None):
        if timeout is None:  # Only the asynchronous monitor makes this call.
            return 0
        events.append((child.pid, timeout))
        if child.stalled or timeout > child.delay:
            raise subprocess.TimeoutExpired('test process', timeout)
        child.poll.return_value = 0
        return 0

    for child in (server, writer):
        child.stalled = False
        child.delay = 10
        child.wait.side_effect = lambda timeout=None, child=child: wait(child, timeout)

    def verify(command, **kwargs):
        assert command[0] == 'test-ffmpeg' and 'empty_output' in command
        assert not writer.log.closed
        # A retried writer may be the only child left after the first stop.
        if server.poll.return_value is None:
            assert not server.log.closed
        events.append('verify')
        return subprocess.CompletedProcess(command, 0)

    spawn = Mock(side_effect=launch)
    monkeypatch.setattr(subprocess, 'Popen', spawn)
    monkeypatch.setattr(subprocess, 'run', verify)
    monkeypatch.setattr('os.killpg', lambda pid, sig: events.append((pid, sig.name)))
    # Park the monitor before reading stdout. Tests can run its real target explicitly.
    monitors = []
    start = Thread.start

    def start_or_park(thread):
        if thread.name == 'camera-service-ffmpeg-monitor':
            monitors.append(thread)
        else:
            start(thread)

    monkeypatch.setattr(Thread, 'start', start_or_park)
    try:
        yield SimpleNamespace(camera=camera, server=server, writer=writer, spawn=spawn, events=events,
                              monitors=monitors)
    finally:
        server.poll.return_value = writer.poll.return_value = 0
        camera.close()


def test_startup_paths_are_read_only_during_camera_start(pipeline, tmp_path):
    """An update requested during preflight takes effect after both processes start."""
    camera = pipeline.camera
    old = camera.mediamtx_binary, camera.lens_config_path
    new = tmp_path / 'replacement', None
    entered = Event()
    resume = Event()
    updating = Event()

    def preflight(*_args):
        entered.set()
        assert resume.wait(5)
        assert (camera.mediamtx_binary, camera.lens_config_path) == old

    def update():
        updating.set()
        camera.set_startup_paths(*new)

    camera._preflight.side_effect = preflight
    with ThreadPoolExecutor(max_workers=2) as pool:
        started = pool.submit(camera.start)
        try:
            assert entered.wait(5)
            updated = pool.submit(update)
            assert updating.wait(5)
            assert not updated.done()
        finally:
            resume.set()
        assert started.result()['running']
        updated.result()
    assert (camera.mediamtx_binary, camera.lens_config_path) == new
    with pytest.raises(AttributeError):
        camera.mediamtx_binary = old[0]
    with pytest.raises(AttributeError):
        camera.lens_config_path = old[1]


def test_capture_closes_writer_before_verifying_and_stopping_the_server(pipeline):
    """Keep the exact bounded escalation order and the verification point between owners."""
    camera, writer, server = pipeline.camera, pipeline.writer, pipeline.server
    active = camera.start()
    assert active['ffmpeg_pid'] == writer.pid and active['mediamtx_pid'] == server.pid
    assert active['running'] and pipeline.monitors[0].name == 'camera-service-ffmpeg-monitor'
    assert 'command: test-ffmpeg' in camera.paths.ffmpeg_log.read_text()
    assert 'MediaMTX started' in camera.paths.mediamtx_log.read_text()
    Path(active['partial_recording_file']).write_bytes(b'fixture')
    writer.delay = server.delay = 1
    result = camera.stop()
    assert result['recording_state'] == 'ready' and camera.stop() == result
    assert pipeline.events == [
        'server', 'writer',
        (writer.pid, 'SIGINT'), (writer.pid, 10), (writer.pid, 'SIGTERM'), (writer.pid, 2),
        (writer.pid, 'SIGKILL'), (writer.pid, 1), 'verify',
        (server.pid, 'SIGTERM'), (server.pid, 3), (server.pid, 'SIGTERM'), (server.pid, 2),
        (server.pid, 'SIGKILL'), (server.pid, 1),
    ]
    assert writer.log.closed and server.log.closed


@pytest.mark.parametrize('failure', ['server', 'writer', 'probe'])
def test_start_failure_reaps_only_the_children_that_launched_and_closes_logs(pipeline, failure):
    """A failed spawn can leave a log before there is any process to signal."""
    camera = pipeline.camera
    launch = pipeline.spawn.side_effect
    opened = []

    def spawn(command, **options):
        role = 'writer' if command[0] == 'test-ffmpeg' else 'server'
        opened.append(options['stderr' if role == 'writer' else 'stdout'])
        if failure == role:
            raise OSError(f'{role} failed')
        return launch(command, **options)

    pipeline.spawn.side_effect = spawn
    if failure == 'probe':
        camera._wait_for_rtsp_stream.side_effect = OSError('probe failed')
    with pytest.raises(CameraServiceError, match=f'{failure} failed'):
        camera.start()
    status = camera.status()
    assert status['state'] == 'error' and not status['ffmpeg_pid'] and not status['mediamtx_pid']
    assert opened and all(log.closed for log in opened)
    signals = [e[0] for e in pipeline.events if isinstance(e, tuple) and isinstance(e[1], str)]
    expected = {'server': [], 'writer': [pipeline.server.pid], 'probe': [pipeline.writer.pid, pipeline.server.pid]}
    assert signals == expected[failure]


@pytest.mark.parametrize('role,pid_key', [('server', 'mediamtx_pid'), ('writer', 'ffmpeg_pid')])
def test_status_uses_the_same_child_for_liveness_and_pid(pipeline, role, pid_key):
    """Replay stop clearing the child just after poll returned a live observation."""
    camera = pipeline.camera
    camera.start()
    child = getattr(pipeline, role)
    # Running status checks the writer once before requesting its PID.
    earlier_polls = 1 if role == 'writer' else 0
    child.poll.reset_mock()

    def stop_after_observation():
        if child.poll.call_count > earlier_polls:
            child.poll.side_effect = None
            camera.stop()
        return None

    child.poll.side_effect = stop_after_observation
    assert camera.status()[pid_key] in {0, child.pid}
    stopped = camera.status()
    assert stopped['state'] == 'stopped' and not stopped[pid_key]


def test_status_can_observe_the_writer_during_a_blocked_stop(pipeline):
    """Never hold the status lock while waiting for a child to close its recording."""
    camera, writer = pipeline.camera, pipeline.writer
    camera.start()
    entered, release = Event(), Event()
    wait = writer.wait.side_effect

    def delayed(timeout):
        entered.set()
        release.wait()
        return wait(timeout)

    writer.wait.side_effect = delayed
    with ThreadPoolExecutor(max_workers=2) as pool:
        stop = pool.submit(camera.stop)
        try:
            assert entered.wait(3)
            status = pool.submit(camera.status).result(timeout=3)
            assert status['state'] == 'stopping' and status['ffmpeg_pid'] == writer.pid
            assert status['mediamtx_pid'] == pipeline.server.pid
        finally:
            release.set()
        assert stop.result(timeout=3)['state'] == 'stopped'


@pytest.mark.parametrize('exit_at', ['signal', 'wait'])
def test_exit_between_escalation_steps_never_signals_the_departed_group_again(pipeline, monkeypatch, exit_at):
    """Do not send the next signal to a numeric group that no longer belongs to a live child."""
    camera, writer = pipeline.camera, pipeline.writer
    camera.start()
    sent = []

    def signal_group(pid, sig):
        if pid == writer.pid:
            sent.append(sig.name)
            if exit_at == 'signal':
                writer.poll.return_value = 0
                raise ProcessLookupError

    def wait(timeout):
        writer.poll.return_value = 0
        raise subprocess.TimeoutExpired('test process', timeout)

    monkeypatch.setattr('os.killpg', signal_group)
    writer.wait.side_effect = wait
    assert camera.stop()['state'] == 'stopped'
    assert sent == ['SIGINT'] and writer.log.closed


@pytest.mark.parametrize('stalled', [('writer',), ('server',), ('writer', 'server')])
def test_unconfirmed_exit_retains_the_child_and_prevents_a_new_capture(pipeline, stalled):
    """An exhausted kill wait does not grant permission to replace a writer or a server."""
    camera = pipeline.camera
    active = camera.start()
    partial = Path(active['partial_recording_file'])
    partial.write_bytes(b'old recording')
    for role in stalled:
        getattr(pipeline, role).stalled = True
    status = camera.stop()
    assert status['state'] == 'error' and '再次关闭' in status['last_error']
    for role, label, pid in [('writer', 'FFmpeg', 'ffmpeg_pid'), ('server', 'MediaMTX', 'mediamtx_pid')]:
        child = getattr(pipeline, role)
        assert status[pid] == (child.pid if role in stalled else 0)
        assert child.log.closed == (role not in stalled)
        if role in stalled:
            assert label in status['last_error']
    if 'writer' in stalled:
        assert status['recording_state'] == 'pending' and partial.read_bytes() == b'old recording'
        assert not status['last_recording_file'] and 'verify' not in pipeline.events
    else:
        assert status['recording_state'] == 'ready'
        assert status['last_recording_file'] == active['recording_file']

    previous = list(pipeline.events)
    with pytest.raises(CameraServiceError, match='退出未确认'):
        camera.start()
    with pytest.raises(CameraServiceError, match='退出未确认'):
        camera.configure({})
    assert camera.status()['recording_id'] == active['recording_id']
    assert pipeline.events == previous

    for role in stalled:
        getattr(pipeline, role).stalled = False
    recovered = camera.stop()
    assert recovered['state'] == 'stopped' and not recovered['last_error']
    assert recovered['recording_state'] == 'ready' and pipeline.events.count('verify') == 1
    assert Path(recovered['last_recording_file']).read_bytes() == b'old recording'
    assert pipeline.writer.log.closed and pipeline.server.log.closed


def test_start_failure_and_late_exit_keep_both_diagnostics_without_signalling_a_dead_child(pipeline):
    """An automatic cleanup failure must be visible even alongside a capture failure."""
    camera, server = pipeline.camera, pipeline.server
    server.stalled = True
    camera._wait_for_rtsp_stream.side_effect = OSError('probe failed')
    with pytest.raises(CameraServiceError, match='probe failed.*MediaMTX.*退出未确认'):
        camera.start()
    status = camera.status()
    assert status['mediamtx_pid'] == server.pid and 'probe failed' in status['recording_error']
    assert 'MediaMTX' in status['last_error']
    server.poll.return_value = 0
    attempts = list(pipeline.events)
    camera.configure({})
    assert pipeline.events == attempts and server.log.closed
    assert camera.status()['state'] == 'stopped' and '退出未确认' not in camera.status()['last_error']


@pytest.fixture
def media(pipeline, tmp_path, monkeypatch):
    """Connect the real session queue with notification, network and polling work suppressed."""
    monkeypatch.setattr(UploadQueue, 'start', lambda self: None)
    monkeypatch.setattr(OnboardMedia, '_loop', lambda self: None)
    service = OnboardMedia(pipeline.camera, dict(cache_directory=tmp_path / 'cache',
                           upload_target='local', upload_root='/offline'), 'uav002')
    service._notify = Mock()
    try:
        yield service
    finally:
        service.close()


@pytest.mark.parametrize('stale', [False, True])
def test_stalled_server_cannot_create_a_phantom_onboard_session(pipeline, media, stale):
    """An old session can finish between the first camera sample and taking the media lock."""
    camera, server = pipeline.camera, pipeline.server
    assert media.begin('first')
    first = media.session['session_id']
    active = camera.start()
    Path(active['partial_recording_file']).write_bytes(b'first recording')
    server.stalled = True
    assert camera.stop()['state'] == 'error'
    media.finish()
    assert media.session is None
    signals = list(pipeline.events)
    media._notify.reset_mock()
    if stale:
        status = camera.status
        samples = iter([active])
        camera.status = lambda: next(samples, status())
    assert not media.begin('next') and media.session is None
    media._notify.assert_not_called()
    assert pipeline.events == signals
    rows = media.queue.records()
    assert {r['session_id'] for r in rows} == {first}
    assert [r['event'] for r in rows if r['kind'] == 'event'] == ['session_start', 'session_end']
    video, = [r for r in rows if r['kind'] == 'video']
    assert Path(video['path']).read_bytes() == b'first recording'
    server.poll.return_value = 0
    server.stalled = False
    assert media.begin('retry')
    assert media.session['session_id'] != first
    retry = camera.start()
    assert retry['recording_id'] == active['recording_id'] + 1
    Path(retry['partial_recording_file']).write_bytes(b'second recording')
    camera.stop()
    media.finish()
    archives = [Path(r['path']).read_bytes() for r in media.queue.records() if r['kind'] == 'video']
    assert archives == [b'first recording', b'second recording']


def test_stalled_writer_keeps_the_original_session_until_its_file_can_be_verified(pipeline, media):
    """Neither a retry nor polling can publish a missing-original report for an active writer."""
    camera, writer = pipeline.camera, pipeline.writer
    assert media.begin('first')
    previous = media.session['session_id']
    active = camera.start()
    Path(active['partial_recording_file']).write_bytes(b'old writer')
    writer.stalled = True
    camera.stop()
    media.finish()
    before = list(pipeline.events)
    assert not media.begin('second') and pipeline.events == before
    assert media.session['session_id'] == previous
    start, = media.queue.records()
    assert start['event'] == 'session_start'

    writer.poll.return_value = 0
    assert media.begin('second')
    assert media.session['session_id'] != previous
    archive, = [r for r in media.queue.records() if r['kind'] == 'video']
    assert archive['session_id'] == previous and Path(archive['path']).read_bytes() == b'old writer'
    assert pipeline.events == [*before, 'verify']


@pytest.mark.parametrize('stalled', [False, True])
def test_new_session_waits_for_an_inflight_server_stop_outside_the_media_lock(
        pipeline, media, monkeypatch, stalled):
    """An immediate retry must survive ordinary cleanup and refuse a genuine timeout."""
    camera, server = pipeline.camera, pipeline.server
    assert media.begin('first')
    active = camera.start()
    Path(active['partial_recording_file']).write_bytes(b'old recording')
    pipeline.writer.poll.return_value = 1
    server.stalled = stalled
    stopping, checking, release = Event(), Event(), Event()
    wait = server.wait.side_effect
    blocked = camera.session_start_blocked

    def hold_stop(timeout):
        stopping.set()
        release.wait()
        return wait(timeout)

    def observe_start():
        checking.set()
        return blocked()

    server.wait.side_effect = hold_stop
    monkeypatch.setattr(camera, 'session_start_blocked', observe_start)
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            pipeline.monitors[0].run()
            assert stopping.wait(3)
            media.finish()
            assert not media.session and camera.status()['recording_state'] == 'ready'
            retry = pool.submit(media.begin, 'next')
            assert checking.wait(3) and not retry.done()
            assert media._lock.acquire(blocking=False)
            media._lock.release()
        finally:
            release.set()
        assert retry.result(timeout=3) is not stalled
    assert bool(media.session) is not stalled
