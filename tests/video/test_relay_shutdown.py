"""Check real relay shutdown against a synthetic recorder without opening a stream."""

from contextlib import closing
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from unittest.mock import Mock, patch

import pytest

from tests.video.support import calibration_file
from video_service import ground_media
from video_service.ground_media import GroundMedia

# Exercise the supervisor's actual signal handling. Only its CPU encoder is a stand-in.
SUPERVISOR = """
from pathlib import Path
import signal
import sys
from types import SimpleNamespace
from video_service import ground_relay as relay
target = Path(sys.argv[-1])
mode = sys.argv[2]
def command(args):
    if mode == 'unresponsive':
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    return [sys.executable, '-c', sys.argv[1], str(target), mode]
relay.cpu_command = command
if mode == 'hang':
    relay.WORKER_STOP_SECONDS = 0.1
relay.write_status = lambda *args: None
relay.status_path = lambda *args: target.with_suffix('.status')
args = SimpleNamespace(progress=target.with_suffix('.progress'), backend='cpu', output='stub')
sys.exit(relay.supervise(args, SimpleNamespace(shader=lambda **kwargs: ''), {}))
"""

# Publish the PID after installing the handler so shutdown cannot beat writer startup.
WRITER = """
import os
from pathlib import Path
import signal
import sys
import threading
import time
target = Path(sys.argv[1])
stop = threading.Event()
signal.signal(signal.SIGINT, lambda *_: stop.set())
with target.open('xb') as output:
    output.write(b'open')
    output.flush()
    target.with_suffix('.tmp').write_text(str(os.getpid()))
    target.with_suffix('.tmp').replace(target.with_suffix('.pid'))
    if not stop.wait(15):
        sys.exit(2)
    if sys.argv[2] == 'hang':
        time.sleep(15)
    if sys.argv[2] == 'fail':
        sys.exit(1)
    time.sleep(float(sys.argv[2]))
    output.write(b':closed')
target.with_suffix('.done').touch()
"""


@pytest.fixture
def media(tmp_path):
    """Keep the media catalog, session management, worker ownership and end path real."""
    service = GroundMedia({'root': str(tmp_path / 'ground'), 'public_host': '127.0.0.1',
                           'intrinsics': str(calibration_file(tmp_path))})
    with closing(service.store), closing(service):
        yield service


def _wait_for(condition, timeout=5):
    """Wait only for the observed effect, never assume a particular thread order."""
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline
        time.sleep(0.01)


def _start_writer(media, mode):
    """Wait for the worker to open its fragment before ending the session."""
    media.relay_command = lambda *_: [sys.executable, '-c', SUPERVISOR, WRITER, str(mode)]
    notice = dict(aircraft_id='uav002', session_id='flight')
    media.session(dict(notice, action='start'))
    session = media.sessions['uav002']
    media._start_stream(session)
    process = session.relay
    target = Path(session.partial)
    deadline = time.monotonic() + 10
    while not target.with_suffix('.pid').is_file():
        assert process.poll() is None and time.monotonic() < deadline
        time.sleep(0.01)
    pid = int(target.with_suffix('.pid').read_text())
    observed = []

    def submit(_validate, snapshot):
        """Record the exact instant at which the catalog releases the file to validation."""
        observed.append((Path(f'/proc/{pid}').exists(), target.with_suffix('.done').exists(),
                         target.read_bytes(), snapshot.interruptions))

    media.workers.submit = Mock(side_effect=submit)
    return dict(notice, action='end'), process, observed


@pytest.mark.integration
@pytest.mark.parametrize('delay', [0.1, 13])
def test_validation_waits_for_relay_writer(media, delay):
    """A close taking 13 seconds is still within the supervisor's 20-second grace."""
    end, process, observed = _start_writer(media, delay)
    media.session(end)
    _wait_for(lambda: observed, timeout=30)
    assert observed == [(False, True, b'open:closed', ())]
    assert process.returncode == 0
    assert process.stdin is None or process.stdin.closed


@pytest.mark.integration
@pytest.mark.parametrize('mode', ['hang', 'fail', 'unresponsive', 'crash'])
def test_abnormal_exit_reaps_writer_before_salvaging_fragment(media, mode, monkeypatch):
    """Neither a blocked worker nor a dead supervisor permits validation during writes."""
    end, process, observed = _start_writer(media, mode)
    if mode == 'unresponsive':
        monkeypatch.setattr(ground_media, 'RELAY_STOP_SECONDS', 0.1, raising=False)
    elif mode == 'crash':
        process.kill()
        process.wait(timeout=5)
    media.session(end)
    _wait_for(lambda: observed)
    result, = observed
    assert result[:3] == (False, False, b'open')
    assert result[3] and process.returncode != 0
    assert process not in media._processes
    assert process.stdin is None or process.stdin.closed


def test_unconfirmed_worker_shutdown_blocks_validation_and_allows_fallback(media):
    """A timed-out reap leaves a diagnostic, not a processing job or a stuck delivery."""
    def wait(timeout=None):
        if timeout is not None:
            raise subprocess.TimeoutExpired('relay', timeout)
        return -9  # Simulate a late exit without ever blocking this test indefinitely.

    notice = dict(aircraft_id='uav002', session_id='flight')
    media.session(dict(notice, action='start'))
    process = Mock()
    process.poll.return_value = None
    process.wait.side_effect = wait
    media._spawn = Mock(return_value=process)
    media._start_stream(media.sessions['uav002'])
    media.workers.submit = Mock()
    media.session(dict(notice, action='end'))
    _wait_for(lambda: media.store.records()[0]['state'] == 'error')
    assert process.wait.call_count == 2 and process.wait.call_args.kwargs.get('timeout', 0) > 0
    process.kill.assert_called_once()
    media.workers.submit.assert_not_called()
    record, = media.store.records()
    assert record['state'] == 'error' and '未校验' in record['error']
    media._finalize_uploaded_videos()
    assert media.delivery_status('uav002', 'flight')['state'] == 'fallback'
    media.session(dict(notice, session_id='retry', action='start'))
    with media.lock:
        session = media.sessions['uav002']
        media._poll_stream('uav002', session, {'uav002/raw': {}})
        assert session.relay is None
        process.poll.return_value = -9
        media._spawn.return_value = Mock()
        media._poll_stream('uav002', session, {'uav002/raw': {}})
        assert session.relay is media._spawn.return_value


def test_plain_media_service_stop_does_not_signal_a_group(media, monkeypatch):
    """Non-relay processes keep the standard close budget and individual signal scope."""
    process = Mock()
    process.poll.return_value = None
    killpg = Mock()
    monkeypatch.setattr(ground_media.os, 'killpg', killpg)
    monkeypatch.setattr(ground_media.subprocess, 'Popen', Mock(return_value=process))
    media.mtx = media._spawn(['mediamtx'], 'mediamtx')
    media.close()
    process.wait.assert_called_once_with(timeout=12)
    killpg.assert_not_called()


def test_shutdown_retries_a_stuck_group_between_the_two_worker_drains(monkeypatch, media):
    """A failed stop retains the writer. Shutdown retries it only after all stop tasks return."""
    server, writer = Mock(name='server'), Mock(name='writer')
    monkeypatch.setattr(subprocess, 'Popen', Mock(side_effect=[server, writer]))
    media.mtx = media._spawn(['server'], 'mediamtx')
    notice = dict(aircraft_id='uav002', session_id='round')
    media.session(dict(notice, action='start'))
    media._start_stream(media.sessions['uav002'])
    trace = []

    def stop(process, timeout=12, *, relay_group=False):
        trace.append(('stop', process, timeout, relay_group))
        if len(trace) == 1:
            raise OSError('still writing')
        return ''

    def observe(target, method, label):
        original = getattr(target, method)

        def run(*args, **kwargs):
            trace.append((label, *args, kwargs))
            return original(*args, **kwargs)

        monkeypatch.setattr(target, method, run)

    monkeypatch.setattr(ground_media, 'stop_process', stop)
    observe(media._relay_stops, 'shutdown', 'drain')
    observe(media.workers, 'shutdown', 'validators')
    observe(media, '_retry_fragments', 'retry')
    observe(media.store, 'release_recording', 'release')
    with media.lock:
        media.session(dict(notice, action='end'))
        task = media._processes.stopping('uav002').task
    task.result(timeout=3)
    assert writer in media.store._recording_writers
    media.close()
    assert trace == [
        ('stop', writer, 25, True), ('drain', {'wait': True}), ('retry', {}),
        ('stop', server, 12, False), ('stop', writer, 25, True), ('release', writer, {}),
        ('validators', {'wait': True}), ('retry', {'errors_only': True}),
    ]
    assert writer not in media.store._recording_writers


def test_late_group_exit_releases_only_its_aircraft_before_the_next_launch(monkeypatch, media):
    """A reaped leader alone cannot release the path while its group still owns the file."""
    writer, other, retry = Mock(pid=10), Mock(pid=11), Mock(pid=12)
    writer.poll.return_value = -9
    launch = Mock(side_effect=[writer, other, retry])
    monkeypatch.setattr(subprocess, 'Popen', launch)
    group = Mock()
    monkeypatch.setattr(os, 'killpg', group)
    monkeypatch.setattr(ground_media, 'stop_process', Mock(side_effect=[OSError('still writing'), '', '']))
    start = dict(aircraft_id='uav002', session_id='old', action='start')
    media.session(start)
    media._start_stream(media.sessions['uav002'])
    with media.lock:
        media.session(dict(start, action='end'))
        task = media._processes.stopping('uav002').task
    task.result(timeout=3)
    for aircraft in ('uav002', 'uav003'):
        media.session(dict(start, aircraft_id=aircraft, session_id='next'))
        media._start_stream(media.sessions[aircraft])
    group.assert_called_once_with(10, 0)
    assert media.sessions['uav002'].relay is None and media.sessions['uav003'].relay is other
    assert set(media.store._recording_writers) == {writer, other}
    group.side_effect = ProcessLookupError
    media._finalize_uploaded_videos()
    assert set(media.store._recording_writers) == {other}
    media._start_stream(media.sessions['uav002'])
    assert media.sessions['uav002'].relay is retry and launch.call_count == 3
    assert set(media.store._recording_writers) == {other, retry}
    media._validate_recording = Mock()


def _blocked_writer(media):
    """Freeze one close while the test exercises concurrent API calls."""
    entered, release = threading.Event(), threading.Event()

    def wait(timeout):
        entered.set()
        assert release.wait(timeout)
        return 0

    notice = dict(aircraft_id='uav002', session_id='old')
    media.session(dict(notice, action='start'))
    process = Mock()
    process.poll.return_value = None
    process.wait.side_effect = wait
    media._spawn = Mock(return_value=process)
    media._start_stream(media.sessions['uav002'])
    media._validate_recording = Mock()
    return dict(notice, action='end'), entered, release


@pytest.mark.parametrize('action', ['end', 'replace', 'fail'])
def test_slow_shutdown_does_not_serialize_aircraft_or_overlap_restarts(media, action):
    """API calls must finish within their HTTP budget while the old recorder is blocked."""
    end, entered, release = _blocked_writer(media)
    next_start = dict(end, action='start', session_id='next')
    with ThreadPoolExecutor(max_workers=2) as callers:
        try:
            if action == 'fail':
                request = callers.submit(media.fail_delivery, dict(end, error='cancelled'))
            else:
                request = callers.submit(media.session, next_start if action == 'replace' else end)
            assert entered.wait(2)
            other = dict(next_start, aircraft_id='uav003')
            callers.submit(media.session, other).result(timeout=2)
            request.result(timeout=2)
            media.session(next_start)
            with media.lock:
                media._poll_stream('uav002', media.sessions['uav002'], {'uav002/raw': {}})
            assert media.sessions['uav002'].relay is None
            assert 'uav003' in media.sessions
            media._finalize_uploaded_videos()
            assert media.delivery_status('uav002', 'old')['state'] == ('failed' if action == 'fail' else 'waiting')
            media._validate_recording.assert_not_called()
        finally:
            release.set()

    def restarted():
        with media.lock:
            media._poll_stream('uav002', media.sessions['uav002'], {'uav002/raw': {}})
            return media.sessions['uav002'].relay is not None

    _wait_for(restarted)
    assert media._spawn.call_count == 2
    if action == 'fail':
        media._validate_recording.assert_not_called()
    else:
        _wait_for(lambda: media._validate_recording.called)
        snapshot, = media._validate_recording.call_args.args
        assert snapshot.session_id == 'old'


def test_failure_during_close_never_restores_processing_or_submits_validation(media):
    """A failed delivery remains terminal even if its recorder later closes cleanly."""
    end, entered, release = _blocked_writer(media)
    with ThreadPoolExecutor(max_workers=2) as callers:
        try:
            stopping = callers.submit(media.session, end)
            assert entered.wait(2)
            callers.submit(media.fail_delivery, dict(end, error='cancelled')).result(timeout=2)
            stopping.result(timeout=2)
        finally:
            release.set()
    media.close()
    media._validate_recording.assert_not_called()
    assert media.delivery_status('uav002', 'old')['state'] == 'failed'
    record, = media.store.records()
    assert record['state'] == 'error'


@pytest.mark.parametrize('action', ['fail', 'end_then_fail'])
@pytest.mark.parametrize('removal', ['delete', 'cleanup'])
def test_failed_delivery_protects_staging_until_writer_exits(media, action, removal):
    """Terminal failure does not make an open staging file reclaimable."""
    end, entered, release = _blocked_writer(media)
    session = media.sessions['uav002']
    record_id, target = session.record_id, Path(session.partial)
    target.write_bytes(b'open')
    media.store.max_bytes = 1
    try:
        if action == 'end_then_fail':
            media.session(end)
            assert entered.wait(2)
        media.fail_delivery(dict(end, error='cancelled'))
        assert entered.wait(2)
        media.session(dict(end, action='start', session_id='new'))
        media.fail_delivery(dict(end, error='duplicate'))
        assert media.sessions['uav002'].session_id == 'new'
        assert media.store.get(record_id)['state'] == 'error'
        if removal == 'delete':
            with pytest.raises(ValueError, match='active media'):
                media.store.delete(record_id)
        else:
            other = media.store.create_record('uav003', 'old')
            media.store.update(other, state='error')
            assert media.store.cleanup() == [other]
        assert target.read_bytes() == b'open'
    finally:
        release.set()
    media.close()
    media._validate_recording.assert_not_called()
    assert media.store.delete(record_id) and not target.exists()


@pytest.mark.parametrize('failure', [subprocess.TimeoutExpired('relay', 2), OSError('reap failed')])
def test_unconfirmed_exit_protects_staging_until_a_late_exit(media, failure, monkeypatch):
    """A late exit can free the old file without risking the replacement recorder."""
    end, _, release = _blocked_writer(media)
    release.set()
    old = media.sessions['uav002']
    relay, record_id = old.relay, old.record_id
    target = Path(old.partial)
    target.write_bytes(b'open')
    media.store.max_bytes = 1
    with monkeypatch.context() as fault:
        fault.setattr(ground_media, 'stop_process', Mock(side_effect=failure))
        with media.lock:
            media.session(end)
            task = media._processes.stopping('uav002').task
        task.result(timeout=2)
    assert media.store.get(record_id)['state'] == 'error'
    if isinstance(failure, OSError):
        relay.poll.side_effect = OSError('still unavailable')
    media._finalize_uploaded_videos()
    assert media.delivery_status('uav002', 'old')['state'] == 'fallback'
    with pytest.raises(ValueError, match='active media'):
        media.store.delete(record_id)
    assert media.store.cleanup() == [] and target.exists()
    relay.poll.side_effect = None
    relay.poll.return_value = -9
    media._finalize_uploaded_videos()
    assert media.store.cleanup() == [record_id] and not target.exists()
    media._validate_recording.assert_not_called()


@pytest.mark.integration
def test_cancelled_relay_keeps_the_real_writer_file_until_confirmed_exit(media):
    """Check actual file ownership through the supervisor's delayed close."""
    end, process, observed = _start_writer(media, 0.8)
    target = Path(media.sessions['uav002'].partial)
    media.store.max_bytes = 1
    media.session(end)
    media.fail_delivery(dict(end, error='cancelled'))
    assert process.poll() is None
    with pytest.raises(ValueError, match='active media'):
        media.store.delete(target.stem)
    assert media.store.cleanup() == [] and target.read_bytes() == b'open'
    media.close()
    assert not observed and target.read_bytes() == b'open:closed'
    assert media.store.cleanup() == [target.stem]


@pytest.mark.parametrize('recovered', [True, False])
def test_shutdown_releases_only_confirmed_writers(media, recovered, monkeypatch):
    """A final stop attempt may release a reservation only after success."""
    end, _, release = _blocked_writer(media)
    release.set()
    session = media.sessions['uav002']
    relay, record_id = session.relay, session.record_id
    media._processes.register(relay, relay_group=True)
    stopped = Mock(side_effect=[OSError('reap failed'), '' if recovered else OSError('stuck'), ''])
    monkeypatch.setattr(ground_media, 'stop_process', stopped)
    media.fail_delivery(dict(end, error='cancelled'))
    media.close()
    assert stopped.call_count == 2
    media._validate_recording.assert_not_called()
    if recovered:
        assert media.store.delete(record_id)
    else:
        with pytest.raises(ValueError, match='active media'):
            media.store.delete(record_id)
        media.close()
        assert media.store.delete(record_id)


def test_service_close_drains_each_writer_before_validation_pool_shutdown(media):
    """Shutdown admits no new relays, but must finish an already detached fragment."""
    end, entered, release = _blocked_writer(media)
    with ThreadPoolExecutor(max_workers=2) as callers:
        try:
            stopping = callers.submit(media.session, end)
            assert entered.wait(2)
            closing_service = callers.submit(media.close)
            assert media.stop.wait(2)
            stopping.result(timeout=2)
            assert not closing_service.done()
        finally:
            release.set()
        closing_service.result(timeout=5)
    media._validate_recording.assert_called_once()
    assert not media.sessions and not media._processes


def test_close_while_discovering_paths_cannot_restart_a_relay(media):
    """A stale successful path response must not reopen a stopped service."""
    entered, release = threading.Event(), threading.Event()

    def paths():
        entered.set()
        assert release.wait(5)
        return {'uav002/raw': {}}

    media._paths = paths
    media._spawn = Mock()
    media.workers.submit = Mock()
    media.session(dict(aircraft_id='uav002', session_id='old', action='start'))
    with ThreadPoolExecutor() as callers:
        poll = callers.submit(media._stream_loop)
        assert entered.wait(2)
        media.close()
        release.set()
        poll.result(timeout=5)
    media._spawn.assert_not_called()


def test_one_stream_snapshot_uses_one_notice_age(media):
    """Finishing A must not age B's notice beyond the cutoff in the same inventory."""
    media._paths = Mock(return_value={})
    with patch.object(ground_media, 'time', wraps=time) as clock:
        clock.time.return_value = 1000.0
        for aircraft, age in [('uav002', 31), ('uav003', 29)]:
            media.session(dict(aircraft_id=aircraft, session_id='round', action='start'))
            media.sessions[aircraft].last_seen -= age
        finish = media._finish

        def delayed(*args):
            clock.time.return_value += 14
            finish(*args)

        media._finish = delayed
        with patch.object(media.stop, 'wait', side_effect=[False, True]):
            media._stream_loop()
    assert set(media.sessions) == {'uav003'}


@pytest.mark.integration
def test_monitor_reserves_supervisor_pid_until_cleanup_and_freezes_backend(media, monkeypatch):
    """A failed GPU round must not be tagged as the following CPU retry."""
    _end, process, observed = _start_writer(media, 'crash')
    session = media.sessions['uav002']
    session.options['backend'] = 'intel'
    process.kill()
    os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOWAIT)
    stop = ground_media.stop_process
    codes = []

    def reap(*args, **kwargs):
        codes.append(process.returncode)
        return stop(*args, **kwargs)

    monkeypatch.setattr(ground_media, 'stop_process', reap)
    with media.lock:
        media._poll_stream('uav002', session, {'uav002/raw': {}})
    _wait_for(lambda: observed)
    assert codes == [None] and process.returncode == -signal.SIGKILL
    assert observed[0][0] is False
    assert session.options['backend'] == 'cpu'
    assert media.workers.submit.call_args.args[1].options['backend'] == 'intel'


@pytest.mark.integration
def test_failure_reaps_dead_supervisors_writer_without_waiting_for_service_close(media):
    """A failure must clean an orphan immediately and never hand the file to validation."""
    end, process, observed = _start_writer(media, 'crash')
    target = Path(media.sessions['uav002'].partial)
    pid = int(target.with_suffix('.pid').read_text())
    process.kill()
    process.wait(timeout=5)
    media.fail_delivery(dict(end, error='cancelled'))
    _wait_for(lambda: process not in media._processes)
    assert not Path(f'/proc/{pid}').exists() and not observed and process.stdin.closed
    assert media.store.records()[0]['state'] == 'error'


@pytest.mark.integration
def test_reaped_supervisor_number_cannot_authorize_killing_an_unrelated_group(media, monkeypatch):
    """Model a reused group whose new leader already exited, leaving no /proc leader."""
    notice = dict(aircraft_id='uav002', session_id='round')
    media.relay_command = lambda *_: [sys.executable, '-c', 'pass']
    media.session(dict(notice, action='start'))
    media._start_stream(media.sessions['uav002'])
    relay = media.sessions['uav002'].relay
    relay.wait(timeout=5)
    relay.pid = 99999999
    signal_group = Mock()
    monkeypatch.setattr(os, 'killpg', signal_group)
    monkeypatch.setattr(ground_media, 'RELAY_REAP_SECONDS', 0)
    media.workers.submit = Mock()
    media.session(dict(notice, action='end'))
    _wait_for(lambda: media.store.records()[0]['state'] == 'error')
    media.close()
    assert all(call.args[1] != signal.SIGKILL for call in signal_group.call_args_list)
    media.workers.submit.assert_not_called()
    assert relay.stdin.closed
