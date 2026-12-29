"""Exercise recording handoff after a transient catalog or validation queue failure."""

from concurrent.futures import wait
from contextlib import closing
from pathlib import Path
import sqlite3
import threading
from unittest.mock import Mock

import pytest

from tests.video.support import calibration_file
from video_service.ground_media import GroundMedia


@pytest.fixture
def recording(tmp_path):
    """Keep the SQLite catalog and executor real while substituting a closed invalid clip."""
    media = GroundMedia({'root': str(tmp_path / 'ground'), 'public_host': '127.0.0.1',
                         'intrinsics': str(calibration_file(tmp_path))})
    with closing(media.store), closing(media):
        end = dict(aircraft_id='uav002', session_id='old', action='end')
        media.session(dict(end, action='start'))
        relay = Mock()
        relay.poll.return_value = None
        relay.wait.return_value = 0
        media._spawn = Mock(return_value=relay)
        session = media.sessions['uav002']
        media._start_stream(session)
        Path(session.partial).write_bytes(b'invalid')
        media._run_media_job = Mock(side_effect=ValueError('invalid clip'))
        media._validate_recording = Mock(wraps=media._validate_recording)
        yield media, end, relay, session.record_id


def _end_once(media, end):
    """Observe the first shutdown attempt without making a later notice join it."""
    with media.lock:
        media.session(end)
        task = media._processes.stopping(end['aircraft_id']).task
    assert wait([task], timeout=2).done


@pytest.mark.parametrize('retry', ['end', 'ingest', 'close', 'fail'])
def test_locked_catalog_retains_completed_shutdown(recording, retry, caplog):
    """A confirmed stop must survive a busy database even without a repeated notice."""
    media, end, relay, record_id = recording
    timeout = media.store.db.execute('PRAGMA busy_timeout').fetchone()
    with closing(sqlite3.connect(media.root / 'media.sqlite3')) as writer:
        writer.execute('BEGIN IMMEDIATE')
        _end_once(media, end)
        warning = media.inventory()['error']
        assert 'database is locked' in warning and 'uav002' in warning and 'old' in warning
        assert 'database is locked' in caplog.text
        assert media.store.db.execute('PRAGMA busy_timeout').fetchone() == timeout
        media._validate_recording.assert_not_called()
        writer.rollback()
    if retry == 'end':
        media.session(end)
        media.session(end)
    elif retry == 'ingest':
        media._finalize_uploaded_videos()
    elif retry == 'fail':
        media.fail_delivery(dict(end, error='cancelled'))
    if retry != 'close':
        media.workers.shutdown(wait=True)
        media._finalize_uploaded_videos()
        state = 'failed' if retry == 'fail' else 'fallback'
        assert media.delivery_status('uav002', 'old')['state'] == state
    media.close()
    assert not media.inventory()['error']
    assert media.store.get(record_id)['state'] == 'error'
    relay.wait.assert_called_once()
    if retry == 'fail':
        media._validate_recording.assert_not_called()
    else:
        media._validate_recording.assert_called_once()


def test_unavailable_validator_retries_only_the_handoff(recording, monkeypatch):
    """An executor refusal after the DB transition must not strand a processing row."""
    media, end, relay, record_id = recording
    with monkeypatch.context() as fault:
        fault.setattr(media.workers, 'submit', Mock(side_effect=RuntimeError('validator unavailable')))
        _end_once(media, end)
        assert 'validator unavailable' in media.inventory()['error']
    media.session(end)
    media.session(end)
    media.close()
    assert not media.inventory()['error']
    assert media.store.get(record_id)['state'] == 'error'
    relay.wait.assert_called_once()
    media._validate_recording.assert_called_once()


@pytest.mark.parametrize('stage', ['relay-stop', 'media-finalize', 'close'])
def test_pool_start_failure_after_enqueue_cannot_run_twice(recording, monkeypatch, stage):
    """ThreadPoolExecutor can retain the queued item even when submit raises."""
    media, end, relay, record_id = recording
    start = threading.Thread.start
    pool = 'relay-stop' if stage == 'close' else stage
    failed = False

    def fail_first_start(thread):
        nonlocal failed
        if not failed and thread.name.startswith(pool + '_'):
            failed = True
            raise RuntimeError('worker unavailable')
        return start(thread)

    with monkeypatch.context() as fault:
        fault.setattr(threading.Thread, 'start', fail_first_start)
        if stage == 'relay-stop':
            with pytest.raises(OSError, match='worker unavailable'):
                media.session(end)
            _end_once(media, end)
        elif stage == 'media-finalize':
            _end_once(media, end)
            assert 'worker unavailable' in media.inventory()['error']
            media.session(end)
        media.close()
    assert failed
    relay.wait.assert_called_once()
    media._validate_recording.assert_called_once()
    assert media.store.get(record_id)['state'] == 'error'
    assert not media.inventory()['error']


@pytest.mark.parametrize('stage', ['reap', 'decode'])
def test_busy_catalog_retries_a_terminal_result_without_a_second_decode(recording, stage):
    """A failed stop and a failed decode both have a final reason to preserve."""
    media, end, relay, record_id = recording
    with closing(sqlite3.connect(media.root / 'media.sqlite3', check_same_thread=False)) as writer:
        if stage == 'reap':
            writer.execute('BEGIN IMMEDIATE')
            relay.wait.side_effect = OSError('reap failed')
        else:
            def fail_decode(*_):
                writer.execute('BEGIN IMMEDIATE')
                raise ValueError('decode failed')

            media._run_media_job.side_effect = fail_decode
        _end_once(media, end)
        media.workers.shutdown(wait=True)
        assert 'database is locked' in media.inventory()['error']
        writer.rollback()
    media._finalize_uploaded_videos()
    record = media.store.get(record_id)
    assert record['state'] == 'error' and f'{stage} failed' in record['error']
    assert media.delivery_status('uav002', 'old')['state'] == 'fallback'
    assert not media.inventory()['error']
    relay.wait.assert_called_once()
    assert media._validate_recording.call_count == (1 if stage == 'decode' else 0)
