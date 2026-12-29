"""Check real relay shutdown against a synthetic recorder without opening a stream."""

from contextlib import closing
from pathlib import Path
import subprocess
import sys
import time
from unittest.mock import Mock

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
sys.path.insert(0, str(Path.cwd() / 'video_service'))
import ground_relay as relay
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


def _start_writer(media, mode):
    """Wait for the worker to open its fragment before ending the session."""
    media.relay_command = lambda *_: [sys.executable, '-c', SUPERVISOR, WRITER, str(mode)]
    notice = dict(aircraft_id='uav002', session_id='flight')
    media.session(dict(notice, action='start'))
    session = media.sessions['uav002']
    media._start_stream(session)
    process = session['relay']
    target = Path(session['partial'])
    deadline = time.monotonic() + 10
    while not target.with_suffix('.pid').is_file():
        assert process.poll() is None and time.monotonic() < deadline
        time.sleep(0.01)
    pid = int(target.with_suffix('.pid').read_text())
    observed = []

    def submit(_validate, snapshot):
        """Record the exact instant at which the catalog releases the file to validation."""
        observed.append((Path(f'/proc/{pid}').exists(), target.with_suffix('.done').exists(),
                         target.read_bytes(), snapshot['interruptions']))

    media.workers.submit = Mock(side_effect=submit)
    return dict(notice, action='end'), process, observed


@pytest.mark.integration
@pytest.mark.parametrize('delay', [0.1, 13])
def test_validation_waits_for_relay_writer(media, delay):
    """A close taking 13 seconds is still within the supervisor's 20-second grace."""
    end, process, observed = _start_writer(media, delay)
    media.session(end)
    assert observed == [(False, True, b'open:closed', [])]
    assert process.returncode == 0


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
    result, = observed
    assert result[:3] == (False, False, b'open')
    assert result[3] and process.returncode != 0
    assert process not in media._processes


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
    assert process.wait.call_count == 2 and process.wait.call_args.kwargs.get('timeout', 0) > 0
    process.kill.assert_called_once()
    media.workers.submit.assert_not_called()
    record, = media.store.records()
    assert record['state'] == 'error' and '未校验' in record['error']
    media._finalize_uploaded_videos()
    assert media.delivery_status('uav002', 'flight')['state'] == 'fallback'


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
