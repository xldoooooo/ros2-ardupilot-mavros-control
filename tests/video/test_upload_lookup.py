"""Check the cancellation decisions made from a persistent upload queue."""

from contextlib import closing, nullcontext
import json
import sqlite3
from unittest.mock import Mock, patch

import pytest

from tests.video.support import replace_upload
from video_service.media_transfer import UploadQueue


@pytest.fixture
def queue(tmp_path):
    """Put an unrelated record ahead of the active transfer without starting a worker."""
    with closing(UploadQueue(tmp_path, 'test', 'unused', '/unused')) as uploads:
        for index, session in enumerate(('other', 'active'), start=1):
            uploads._insert(dict(id=f'id-{session}', session_id=session, kind='video',
                                 state='uploading', created_at=index))
        uploads._active_record_id = 'id-active'
        yield uploads


@pytest.mark.parametrize('state, stops', [
    ('queued', False), ('uploading', False), ('retry', False), ('held', False), ('awaiting_ack', False),
    ('acknowledged', False), ('retained', True), ('needs_attention', True), ('cache_deleted', True),
])
def test_active_check_reads_latest_state(queue, state, stops):
    """Read persisted changes on each check, ignoring terminal decisions for other uploads."""
    active = queue.records()[-1]
    queue.set_delivery('other', 'ready')
    assert queue.records()[0]['state'] == 'retained'
    queue._check_active()
    queue._save(active, state=state)
    if stops:
        with pytest.raises(RuntimeError, match='^Session media upload stopped by delivery decision$'):
            queue._check_active()
    else:
        queue._check_active()
    queue._active_record_id = 'missing'
    queue._check_active()


@pytest.mark.parametrize('external', [False, True])
@pytest.mark.parametrize('offset, data, error, message', [
    (1, '{', json.JSONDecodeError, 'Expecting property name'),
    (0, '{', json.JSONDecodeError, 'Expecting property name'),
    (0, '{"id":"other"}', KeyError, 'created_at'),
    (0, '{"created_at":0}', KeyError, 'id'),
    (0, '{"id":"other","created_at":"bad"}', TypeError, 'not supported'),
])
def test_active_check_keeps_queue_errors_visible(queue, external, offset, data, error, message):
    """Corruption in either row remains visible even after a successful check."""
    queue._check_active()
    record_id = queue.records()[offset]['id']
    writer = closing(sqlite3.connect(queue.root / 'uploads.sqlite3')) if external else nullcontext(queue.db)
    with writer as db, db:
        db.execute('UPDATE uploads SET data=? WHERE id=?', (data, record_id))
    with pytest.raises(error, match=message):
        queue._check_active()
    queue._active_record_id = None
    queue._check_active()
    queue._active_record_id = record_id
    queue.stop.set()
    with pytest.raises(RuntimeError, match='^Upload queue is stopping$'):
        queue._check_active()


@pytest.mark.parametrize('external', [False, True])
def test_unreadable_text_reports_first_damaged_row(queue, external):
    """Reading the active row must not change which corrupt TEXT value is reported."""
    writer = closing(sqlite3.connect(queue.root / 'uploads.sqlite3')) if external else nullcontext(queue.db)
    with writer as db, db:
        db.execute("UPDATE uploads SET data=CAST(x'30ff' AS TEXT) WHERE id='id-other'")
        db.execute("UPDATE uploads SET data=CAST(x'31fe' AS TEXT) WHERE id='id-active'")
    with pytest.raises(sqlite3.OperationalError) as original:
        queue.records()
    with pytest.raises(sqlite3.OperationalError) as active:
        queue._check_active()
    assert active.value.args == original.value.args


def test_notice_error_rechecks_local_commits_and_rollback(queue):
    """A poll may skip decoding, but must not retain a caller edit or rolled-back warning."""
    active = queue.records(for_notice=True)[-1]
    assert queue._save(active, error='local')
    assert queue.first_notice_error() == 'local'
    with patch.object(json, 'loads', side_effect=AssertionError('unexpected history scan')):
        assert queue.first_notice_error() == 'local'
    queue.records(for_notice=True)[-1]['error'] = 'caller edit'
    assert queue.first_notice_error() == 'local'
    queue.db.execute('UPDATE uploads SET data=? WHERE id=?',
                     (json.dumps(dict(active, error='uncommitted')), active['id']))
    assert queue.first_notice_error() == 'uncommitted'
    queue.db.rollback()
    assert queue.first_notice_error() == 'local'
    assert queue._save(active, error='')
    assert queue.first_notice_error() == ''


def test_notice_read_rechecks_foreign_session_committed_during_scan(queue):
    """A formerly visible legacy row can become foreign while fresh records are fetched."""
    active = queue.records()[-1]
    assert queue._save(active, error='was visible')
    assert queue.first_notice_error() == 'was visible'
    foreign = dict(active, id='foreign', aircraft_id='other', error='private')
    with closing(sqlite3.connect(queue.root / 'uploads.sqlite3')) as writer:
        def commit_foreign(sql):
            if sql == 'SELECT data FROM uploads':
                with writer:
                    writer.execute('INSERT INTO uploads VALUES (?, ?)', ('foreign', json.dumps(foreign)))

        queue.db.set_trace_callback(commit_foreign)
        try:
            assert [r['id'] for r in queue.records(for_notice=True)] == ['id-other']
        finally:
            queue.db.set_trace_callback(None)
        assert queue.first_notice_error() == ''
        with writer:
            writer.execute("DELETE FROM uploads WHERE id='foreign'")
        assert queue.first_notice_error() == 'was visible'


def test_invalid_sort_key_written_through_queue(queue):
    """Saving an unrelated incomplete record cannot hide errors from the next check."""
    queue._insert(dict(id='incomplete', session_id='third', kind='video', state='held'))
    with pytest.raises(KeyError, match='created_at'):
        queue._check_active()


def test_restart_uses_first_embedded_id_in_creation_order(queue):
    """An old row with a mismatched key still wins over a newer duplicate after recovery."""
    first, active = queue.records()
    with queue.db:
        queue.db.execute('UPDATE uploads SET data=? WHERE id=?',
                         (json.dumps(dict(first, id=active['id'], state='retained')), first['id']))
    queue.close()
    with closing(UploadQueue(queue.root, 'test', 'unused', '/unused')) as reopened:
        assert [row['state'] for row in reopened.records()] == ['retained', 'retry']
        reopened._active_record_id = active['id']
        with pytest.raises(RuntimeError, match='stopped by delivery decision'):
            reopened._check_active()


@pytest.mark.parametrize('key', ["CAST(x'ff' AS TEXT)", 'CAST(id AS BLOB)', 'NULL'])
def test_damaged_sql_key_still_uses_embedded_id(queue, key):
    """The old reader only needed the JSON column, even if the primary key was unreadable."""
    queue.set_delivery('active', 'ready')
    with queue.db:
        queue.db.execute(f'UPDATE uploads SET id={key} WHERE id=?', (queue._active_record_id,))
    with pytest.raises(RuntimeError, match='stopped by delivery decision'):
        queue._check_active()


@pytest.mark.parametrize('kind, decision, stop', [
    ('video', 'ready', True), ('image', 'ready', False), ('event', 'ready', False),
    ('video', 'failed', True), ('image', 'failed', True), ('event', 'failed', True),
])
def test_stop_process_uses_session_and_active_kind(queue, kind, decision, stop):
    """The process decision is separate from the persisted state, especially for events."""
    active = queue.records()[-1]
    active['kind'] = kind
    replace_upload(queue, active)
    queue.current_process = Mock()
    queue.current_process.poll.return_value = None
    queue._stop_process = Mock()
    queue.set_delivery('other', decision)
    queue._stop_process.assert_not_called()
    queue.set_delivery('active', decision)
    if stop:
        queue._stop_process.assert_called_once_with(queue.current_process)
    else:
        queue._stop_process.assert_not_called()


def test_verified_active_lookup_decodes_one_row(queue):
    """Count decoded records instead of setting a host-dependent latency threshold."""
    for i in range(30):
        queue.unavailable_video(f'history-{i}')
    rows = queue.records()
    with patch.object(json, 'loads', wraps=json.loads) as decode:
        queue._check_active()
        assert decode.call_count == 1
        decode.reset_mock()
        queue.set_delivery('other', 'ready')
        # Updating the session still visits every row once, then reads only the active row.
        assert decode.call_count == len(rows) + 1

    active = next(row for row in rows if row['id'] == queue._active_record_id)
    active['state'] = 'needs_attention'
    with closing(sqlite3.connect(queue.root / 'uploads.sqlite3')) as db, db:
        db.execute('UPDATE uploads SET data=? WHERE id=?', (json.dumps(active), active['id']))
    with pytest.raises(RuntimeError, match='stopped by delivery decision'):
        queue._check_active()
    with patch.object(json, 'loads', wraps=json.loads) as decode:
        with pytest.raises(RuntimeError, match='stopped by delivery decision'):
            queue._check_active()
        assert decode.call_count == 1
        decode.reset_mock()
        queue._active_record_id = 'missing'
        queue._check_active()
        decode.assert_not_called()


def test_active_lookup_observes_a_second_start_during_the_read(queue, caplog):
    """A concurrent legacy writer can invalidate the session without touching the active row."""
    queue.enqueue_event('session_start', 'active')
    queue._check_active()
    duplicate = dict(id='second', aircraft_id='test', session_id='active', kind='event',
                     event='session_start', state='queued', created_at=3)
    with closing(sqlite3.connect(queue.root / 'uploads.sqlite3')) as writer:
        def before_lookup(sql):
            if sql.startswith('SELECT CAST(data AS BLOB)'):
                with writer:
                    writer.execute('INSERT INTO uploads VALUES (?, ?)', ('second', json.dumps(duplicate)))

        queue.db.set_trace_callback(before_lookup)
        try:
            with pytest.raises(RuntimeError, match='does not belong exclusively'):
                queue._check_active()
        finally:
            queue.db.set_trace_callback(None)

        assert queue.delivery_sessions() == ['other']
        with patch.object(json, 'loads', wraps=json.loads) as decode:
            with pytest.raises(RuntimeError, match='does not belong exclusively'):
                queue._check_active()
            assert decode.call_count == 1
        assert [row['id'] for row in queue.records(for_notice=True)] == ['id-other']
        assert sum('重复开始' in message for message in caplog.messages) == 1
        with writer:
            writer.execute("DELETE FROM uploads WHERE id='second'")
        queue._check_active()
        assert queue.delivery_sessions() == ['active', 'other']
