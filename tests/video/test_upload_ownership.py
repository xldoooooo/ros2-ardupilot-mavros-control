"""Keep aircraft archives separate when several profiles reuse the same SQLite queue."""

from contextlib import closing
import json
import os
from pathlib import Path
import sqlite3
from unittest.mock import Mock

import pytest

from tests.video.support import LocalQueue, calibration_file, replace_upload
from video_service.media_store import MediaStore
from video_service.media_transfer import UploadQueue


def queue(tmp_path, aircraft, *, retain=3600, local=False):
    """Open the same cache without starting a background transfer."""
    kind = LocalQueue if local else UploadQueue
    return kind(tmp_path / 'cache', aircraft, 'local', str(tmp_path / 'ground'), retain, 0)


def stored(queue):
    """Compare the original SQLite bytes, including fields invisible in the summary."""
    return dict(queue.db.execute('SELECT id, CAST(data AS BLOB) FROM uploads'))


def source(tmp_path, name):
    path = tmp_path / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(name.encode())
    return path


@pytest.mark.parametrize('state', ['uploading', 'queued', 'retry', 'awaiting_ack'])
def test_recovery_and_hold_do_not_relabel_foreign_video(tmp_path, state):
    """Recover interrupted work and require a fresh decision only for the active aircraft."""
    original = source(tmp_path, 'sim/video.mp4')
    with closing(queue(tmp_path, 'simulation')) as old:
        key = old.enqueue(original, 'video', 'sim-round')
        old._save(old.records()[0], state=state)
        baseline = stored(old)
    with closing(queue(tmp_path, 'uav001')) as current:
        assert stored(current) == baseline
        current.enqueue(source(tmp_path, 'uav/video.mp4'), 'video', 'local-round')
        current.hold_pending_videos()
        assert stored(current)[key] == baseline[key]
        assert current.delivery_sessions() == ['local-round']
        assert {r['session_id'] for r in current.records()} == {'sim-round', 'local-round'}
    with closing(queue(tmp_path, 'simulation')) as restored:
        restored.hold_pending_videos()
        assert restored.delivery_sessions() == ['sim-round']
        assert next(r for r in restored.records() if r['id'] == key)['state'] == 'held'
        assert original.read_bytes() == b'sim/video.mp4'


@pytest.mark.parametrize('state', ['awaiting_ack', 'acknowledged', 'retained'])
def test_foreign_receipts_retries_and_expired_files_are_untouched(tmp_path, state):
    """A missing ACK or elapsed retention cannot authorize another profile to act."""
    path = source(tmp_path, 'sim/original.jpg')
    with closing(queue(tmp_path, 'simulation')) as old:
        key = old.enqueue(path, 'image', 'archive')
        old._save(old.records()[0], state=state, acknowledged_at=1, retry_at=0)
        baseline = stored(old)
        receipt = old.root / 'acks' / (key + '.json')
        receipt.write_bytes(b'foreign receipt')
    with closing(queue(tmp_path, 'uav001', retain=0)) as current:
        current._rsync = Mock()
        current._upload = Mock()
        current.tick()
        current._rsync.assert_not_called()
        current._upload.assert_not_called()
        assert stored(current) == baseline
        assert receipt.read_bytes() == b'foreign receipt'
        assert path.read_bytes() == b'sim/original.jpg'


@pytest.mark.integration
def test_alternating_profiles_send_only_their_own_events_and_payloads(tmp_path):
    """Exercise real local rsync, manifest rename, ingestion, ACK and restart in both directions."""
    with closing(queue(tmp_path, 'simulation')) as old:
        old.enqueue_event('session_start', 'sim-round')
        old.enqueue(source(tmp_path, 'sim/photo.jpg'), 'image', 'sim-round')
        baseline = stored(old)
    with closing(MediaStore(tmp_path / 'ground', 0, calibration_file(tmp_path))) as store:
        for aircraft, session in [('uav001', 'local-round'), ('simulation', 'sim-round')]:
            with closing(queue(tmp_path, aircraft, local=True)) as current:
                if aircraft == 'uav001':
                    current.enqueue_event('session_start', session)
                    current.enqueue(source(tmp_path, 'uav/photo.jpg'), 'image', session)
                for _ in range(2):
                    current.tick()
                    result, = store.ingest_pending()
                    assert result['state'] == 'ingested'
                current.tick()
                rows = [r for r in current.records() if r['aircraft_id'] == aircraft]
                assert len(rows) == 2 and {r['state'] for r in rows} == {'acknowledged'}
                if aircraft == 'uav001':
                    assert {key: stored(current)[key] for key in baseline} == baseline
                    assert not (store.root / 'inbox' / 'simulation').exists()
        assert {r['aircraft_id'] for r in store.records()} == {'uav001', 'simulation'}
        assert {r['aircraft_id'] for r in store.events()} == {'uav001', 'simulation'}


@pytest.mark.parametrize('decision', ['fallback', 'ready', 'failed'])
def test_decision_for_another_aircraft_cannot_release_or_cancel_its_session(tmp_path, decision):
    """A session-only decision cannot identify the owner of foreign or overlapping IDs."""
    with closing(queue(tmp_path, 'simulation')) as old:
        old.unavailable_video('shared')
        baseline = stored(old)
    with closing(queue(tmp_path, 'uav001')) as current:
        current.set_delivery('shared', decision, 'wrong profile')
        assert stored(current) == baseline
        current.unavailable_video('shared')
        current.unavailable_video('independent')
        current._active_record_id = next(iter(baseline))
        current.current_process = Mock()
        current.current_process.poll.return_value = None
        current._stop_process = Mock()
        current.set_delivery('shared', decision, 'ambiguous')
        current._stop_process.assert_not_called()
        with pytest.raises(RuntimeError):
            current._check_active()
        current.current_process = None
        current._active_record_id = None
        current.set_delivery('independent', 'fallback')
        assert current.delivery_sessions() == ['independent']
        assert list(current.db.execute('SELECT session_id, state FROM delivery')) == [
            ('independent', 'fallback')]
        assert [r['state'] for r in current.records()] == ['held', 'held', 'queued']
    with closing(queue(tmp_path, 'simulation')) as restored:
        restored.set_delivery('shared', 'ready')
        assert not restored.delivery_sessions()
        assert [r['state'] for r in restored.records()] == ['held', 'held', 'queued']


@pytest.mark.parametrize('decision', ['ready', 'failed'])
def test_new_record_never_inherits_foreign_terminal_decision(tmp_path, decision):
    """An older terminal row is retained for audit, never applied to a reused session."""
    with closing(queue(tmp_path, 'simulation')) as old:
        old.unavailable_video('shared')
        old.set_delivery('shared', decision, 'old decision')
        baseline = stored(old)
    with closing(queue(tmp_path, 'uav001', retain=0)) as current:
        current.unavailable_video('shared')
        current._cleanup()
        assert current.records()[-1]['state'] == 'held'
        assert {key: stored(current)[key] for key in baseline} == baseline
        assert list(current.db.execute('SELECT * FROM delivery')) == [('shared', decision, 'old decision')]


@pytest.mark.integration
def test_unlabelled_legacy_transfer_requires_same_session_evidence(tmp_path, caplog):
    """A local sibling identifies the owner without rewriting the legacy source record."""
    with closing(queue(tmp_path, 'simulation')) as old:
        old.enqueue(source(tmp_path, 'legacy.jpg'), 'image', 'legacy')
        record, = old.records()
        record.pop('aircraft_id')
        replace_upload(old, record)
        old.unavailable_video('legacy')
    with closing(queue(tmp_path, 'simulation', local=True)) as current:
        current.tick()
        record, witness = current.records()
        assert witness['aircraft_id'] == current.aircraft_id
        assert record['state'] == 'awaiting_ack' and 'aircraft_id' not in record
        current.unavailable_video('sim-owner')
        baseline = stored(current)
    with closing(queue(tmp_path, 'uav001')) as foreign:
        foreign._rsync = Mock()
        foreign.tick()
        foreign._rsync.assert_not_called()
        assert stored(foreign) == baseline
        assert any('归属' in message for message in caplog.messages)


def test_same_queue_path_and_session_never_reuse_a_different_aircrafts_id(tmp_path):
    """Deduplicate a profile's own repeated enqueue, never the other aircraft's original."""
    path = source(tmp_path, 'shared/original.mp4')
    with closing(queue(tmp_path, 'simulation')) as old:
        foreign = old.enqueue(path, 'video', 'same', held=True)
        baseline = stored(old)
    with closing(queue(tmp_path, 'uav001')) as current:
        local = current.enqueue(path, 'video', 'same', held=True)
        assert local != foreign
        assert current.enqueue(path, 'video', 'same', held=True) == local
        current.set_delivery('same', 'fallback')
        assert [r['state'] for r in current.records()] == ['held', 'held']
        assert stored(current)[foreign] == baseline[foreign]


def test_shared_file_is_not_sent_or_removed_from_either_profile(tmp_path):
    """Two active references to the same path are unsafe, equal basenames elsewhere are fine."""
    path = source(tmp_path, 'shared/original.mp4')
    with closing(queue(tmp_path, 'simulation')) as old:
        old.enqueue(path, 'video', 'previous', held=True)
        old.set_delivery('previous', 'ready')
        baseline = stored(old)
    path.write_bytes(b'new recording')
    with closing(queue(tmp_path, 'uav001', retain=0)) as current:
        shared = current.enqueue(path, 'video', 'local-conflict')
        local = current.enqueue(source(tmp_path, 'local/original.mp4'), 'video', 'independent')
        current._upload = Mock()
        current.tick()
        assert current._upload.call_args.args[0]['id'] == local
        assert current.delivery_sessions() == ['independent']
        current.set_delivery('local-conflict', 'ready')
        current._cleanup()
        assert path.read_bytes() == b'new recording'
        assert next(r for r in current.records() if r['id'] == shared)['state'] == 'queued'
        assert {key: stored(current)[key] for key in baseline} == baseline
        all_rows = stored(current)
    with closing(queue(tmp_path, 'simulation', retain=0)) as restored:
        restored._cleanup()
        assert stored(restored) == all_rows
        assert path.read_bytes() == b'new recording'


def test_completed_deletion_does_not_reserve_a_path_forever(tmp_path):
    """A different profile can use a filename once the old queue no longer owns it."""
    path = source(tmp_path, 'shared/original.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as old:
        old.enqueue(path, 'video', 'previous', held=True)
        old.set_delivery('previous', 'ready')
        old._cleanup()
        assert not path.exists()
    path.write_bytes(b'new recording')
    with closing(queue(tmp_path, 'uav001')) as current:
        key = current.enqueue(path, 'video', 'local')
        current._upload = Mock()
        current.tick()
        assert current._upload.call_args.args[0]['id'] == key


@pytest.mark.parametrize('operation', ['cleanup', 'decision', 'enqueue'])
def test_open_connection_observes_another_profiles_committed_ownership(tmp_path, operation):
    """An earlier queue can outlive the profile switch, with a now-stale ownership snapshot."""
    path = source(tmp_path, 'recording.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as old:
        old.enqueue(path, 'video', 'before', held=True)
        old.set_delivery('before', 'ready')
        old.unavailable_video('shared')
        path.write_bytes(b'new recording')
        with closing(queue(tmp_path, 'uav001')) as current:
            current.enqueue(path, 'video', 'after', held=True)
            current.unavailable_video('shared')
            current.unavailable_video('later')
            current.set_delivery('later', 'ready')
        baseline = stored(old)
        if operation == 'cleanup':
            old._cleanup()
            assert path.read_bytes() == b'new recording'
        elif operation == 'decision':
            old.set_delivery('shared', 'fallback')
            assert not old.db.execute("SELECT 1 FROM delivery WHERE session_id='shared'").fetchone()
        else:
            old.unavailable_video('later')
            assert old.records()[-1]['state'] == 'held'
        after = stored(old)
        assert {key: after[key] for key in baseline} == baseline


@pytest.mark.parametrize('mixed', [False, True])
def test_ownership_does_not_mask_an_earlier_queue_error(tmp_path, mixed):
    """An unhashable value in a later row must not displace the first missing ID."""
    with closing(queue(tmp_path, 'uav001')) as current:
        current.unavailable_video('first')
        current.unavailable_video('active')
        first, active = current.records()
        if mixed:
            with closing(queue(tmp_path, 'simulation')) as other:
                other.unavailable_video('foreign')
        first_id = first.pop('id')
        current._active_record_id = active['id']
        active['session_id'] = []
        with current.db:
            current.db.executemany('UPDATE uploads SET data=? WHERE id=?',
                                   [(json.dumps(first), first_id), (json.dumps(active), active['id'])])
        with pytest.raises(KeyError, match='id'):
            current._check_active()


@pytest.mark.parametrize('when', ['before_select', 'after_scan'])
def test_cleanup_rechecks_foreign_paths_registered_during_scan(tmp_path, when):
    """A second WAL writer can commit after the version read or after the whole scan."""
    path = source(tmp_path, 'shared.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as old:
        old.enqueue(path, 'video', 'retired', held=True)
        old.set_delivery('retired', 'ready')
        with closing(queue(tmp_path, 'uav001')) as current:
            registered = []

            def replace_file():
                path.write_bytes(b'another aircraft')
                current.enqueue(path, 'video', 'fresh', held=True)
                registered.append(stored(current))

            if when == 'before_select':
                def before_read(sql):
                    if sql == 'SELECT data FROM uploads' and not registered:
                        replace_file()
                old.db.set_trace_callback(before_read)
            else:
                scan = old._work_records

                def after_read():
                    rows = list(scan())
                    replace_file()
                    return rows
                old._work_records = after_read
            old._cleanup()
            old.db.set_trace_callback(None)
            assert registered == [stored(current)]
            assert path.read_bytes() == b'another aircraft'


@pytest.mark.parametrize('change', ['state', 'path'])
def test_cleanup_rechecks_current_row_even_for_known_writes(tmp_path, change):
    """An update from the same connection need not change the ownership index."""
    path = source(tmp_path, 'expired.jpg')
    with closing(queue(tmp_path, 'simulation', retain=0)) as current:
        current.enqueue(path, 'image', 'archived')
        row, = current.records()
        current._save(row, state='acknowledged', acknowledged_at=1)
        replacement = source(tmp_path, 'replacement.jpg')
        changed = dict(row, **({'state': 'held'} if change == 'state' else {'path': str(replacement)}))

        def stale_read():
            replace_upload(current, changed)
            return [row]

        current._work_records = stale_read
        current._cleanup()
        assert current.records() == [changed]
        assert path.is_file() and replacement.is_file()


def test_cleanup_keeps_writer_lock_through_unlink(tmp_path, monkeypatch):
    """The second connection cannot register a new reference inside the destructive step."""
    path = source(tmp_path, 'expired.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as current:
        current.enqueue(path, 'video', 'expired', held=True)
        current.set_delivery('expired', 'ready')
        with closing(sqlite3.connect(current.root / 'uploads.sqlite3', timeout=0)) as other:
            unlink = Path.unlink

            def checked_unlink(target, **kwargs):
                if target == path:
                    with pytest.raises(sqlite3.OperationalError, match='locked'):
                        other.execute('BEGIN IMMEDIATE')
                return unlink(target, **kwargs)

            monkeypatch.setattr(Path, 'unlink', checked_unlink)
            current._cleanup()
            other.execute('BEGIN IMMEDIATE')
            other.rollback()
            assert not path.exists()
            assert current.records()[0]['state'] == 'cache_deleted'


def test_cleanup_defers_to_an_open_transaction(tmp_path):
    """Rolling back an outer transaction cannot undo an unlink or an implicit commit."""
    path = source(tmp_path, 'expired.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as current:
        current.enqueue(path, 'video', 'expired', held=True)
        current.set_delivery('expired', 'ready')
        current.db.execute('BEGIN')
        current._cleanup()
        assert current.db.in_transaction and path.is_file()
        current.db.rollback()
        current._cleanup()
        assert not path.exists()


@pytest.mark.parametrize('writer', ['uav001', 'simulation'])
def test_decision_rechecks_competing_commit_when_acquiring_writer(tmp_path, writer):
    """A competing writer can add a conflicting owner or a terminal decision before BEGIN."""
    with closing(queue(tmp_path, 'simulation')) as old:
        old.unavailable_video('shared')
        with closing(queue(tmp_path, writer)) as current:
            registered = []

            def before_begin(sql):
                if sql.startswith('BEGIN') and not registered:
                    if writer == 'simulation':
                        current.set_delivery('shared', 'failed', 'already failed')
                    else:
                        current.unavailable_video('shared')
                    registered.append(stored(current))

            old.db.set_trace_callback(before_begin)
            old.set_delivery('shared', 'ready')
            old.db.set_trace_callback(None)
            expected = [('shared', 'failed', 'already failed')] if writer == 'simulation' else []
            assert list(old.db.execute('SELECT * FROM delivery')) == expected
            assert registered == [stored(current)]


def test_decision_does_not_commit_an_outer_transaction(tmp_path):
    """A rejected decision must remain retryable, with the caller's transaction intact."""
    with closing(queue(tmp_path, 'simulation')) as current:
        current.unavailable_video('archived')
        current.db.execute('BEGIN')
        with pytest.raises(RuntimeError, match='transaction'):
            current.set_delivery('archived', 'ready')
        assert current.db.in_transaction
        current.db.rollback()
        assert current.delivery_sessions() == ['archived']
        current.set_delivery('archived', 'ready')
        assert not current.delivery_sessions()


@pytest.mark.parametrize('state', ['queued', 'uploading', 'retained'])
def test_unlabelled_original_alone_never_authorizes_a_profile_switch(tmp_path, state, caplog):
    """A cache without labels gives the next profile no evidence of file ownership."""
    path = source(tmp_path, 'legacy.jpg')
    with closing(queue(tmp_path, 'simulation')) as old:
        old.enqueue(path, 'image', 'legacy')
        row, = old.records()
        row.pop('aircraft_id')
        replace_upload(old, dict(row, state=state, acknowledged_at=1))
        baseline = stored(old)
    with closing(queue(tmp_path, 'uav001', retain=0)) as current:
        current._ssh = Mock()
        current._rsync = Mock()
        current.tick()
        current._ssh.assert_not_called()
        current._rsync.assert_not_called()
        assert path.read_bytes() == b'legacy.jpg'
        assert stored(current) == baseline
        assert any('归属' in message for message in caplog.messages)


@pytest.mark.parametrize('operation', ['upload', 'cleanup'])
@pytest.mark.parametrize('changed', ['size', 'mtime'])
def test_original_replaced_before_new_registration_is_preserved(tmp_path, operation, changed):
    """A recorder can reuse a path before it has a chance to register its new file."""
    path = source(tmp_path, 'recording.mp4')
    original = path.stat()
    with closing(queue(tmp_path, 'simulation')) as old:
        old.enqueue(path, 'video', 'archived')
        if operation == 'cleanup':
            old.set_delivery('archived', 'ready')

    replacement = b'x' * (original.st_size + int(changed == 'size'))
    path.write_bytes(replacement)
    mtime = original.st_mtime_ns + (2_000_000_000 if changed == 'mtime' else 0)
    os.utime(path, ns=(mtime, mtime))
    with closing(queue(tmp_path, 'simulation', retain=0)) as current:
        current._ssh = Mock()
        current._rsync = Mock()
        current.tick()
        assert path.read_bytes() == replacement
        current._rsync.assert_not_called()
        record, = current.records()
        assert 'changed' in record['error']


@pytest.mark.parametrize('operation', ['cleanup', 'decision'])
def test_rolled_back_removal_never_grants_authority(tmp_path, operation):
    """SQLite total_changes still counts the removal after ROLLBACK."""
    path = source(tmp_path, 'shared.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as old:
        old.enqueue(path, 'video', 'old', held=True)
        if operation == 'cleanup':
            old.set_delivery('old', 'ready')
        with closing(queue(tmp_path, 'uav001')) as current:
            key = current.enqueue(path, 'video', 'fresh' if operation == 'cleanup' else 'old', held=True)
        baseline = stored(old)
        old.db.execute('BEGIN')
        old.db.execute('DELETE FROM uploads WHERE id=?', (key,))
        old._cleanup()
        old.db.rollback()
        if operation == 'cleanup':
            old._cleanup()
            assert path.is_file()
        else:
            old.set_delivery('old', 'ready')
            assert not old.db.execute('SELECT * FROM delivery').fetchall()
        assert stored(old) == baseline


def test_new_local_witness_rechecks_an_unlabelled_original_without_restart(tmp_path):
    """A same-session event can supply evidence missing at recovery."""
    with closing(queue(tmp_path, 'simulation')) as previous:
        previous.enqueue(source(tmp_path, 'legacy.mp4'), 'video', 'legacy', held=True)
        record, = previous.records()
        record.pop('aircraft_id')
        replace_upload(previous, record)
    with closing(queue(tmp_path, 'simulation')) as current:
        assert not current.delivery_sessions()
        current.enqueue_event('session_start', 'legacy')
        assert current.delivery_sessions() == ['legacy']
        assert 'aircraft_id' not in current.records()[0]


def test_newer_session_keeps_shared_original_across_restart(tmp_path):
    """An expired original is still in use if another round holds the same pathname."""
    path = source(tmp_path, 'shared.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as current:
        current.enqueue(path, 'video', 'old', held=True)
        current.set_delivery('old', 'ready')
        new = current.enqueue(path, 'video', 'fresh', held=True)
        initial = stored(current)[new]
        current._cleanup()
        assert path.is_file() and stored(current)[new] == initial
    with closing(queue(tmp_path, 'simulation', retain=0)) as restored:
        restored._cleanup()
        assert path.is_file() and stored(restored)[new] == initial
        old, fresh = restored.records()
        assert old['state'] == 'retained' and old['error']
        assert fresh['state'] == 'held'
        assert restored.delivery_sessions() == ['fresh']


def test_new_conflicting_session_blocks_other_uses_of_its_path(tmp_path):
    """A local reference added under a foreign session can introduce a new blocked path."""
    with closing(queue(tmp_path, 'simulation')) as old:
        old.enqueue(source(tmp_path, 'first.mp4'), 'video', 'shared', held=True)
    path = source(tmp_path, 'second.mp4')
    with closing(queue(tmp_path, 'uav001', retain=0)) as current:
        current.enqueue(path, 'video', 'shared', held=True)
        current.enqueue(path, 'video', 'other', held=True)
        baseline = stored(current)
        current.set_delivery('other', 'ready')
        current._cleanup()
        assert stored(current) == baseline and path.is_file()


def test_duplicate_embedded_id_cannot_hide_a_second_path_reference(tmp_path, caplog):
    """Legacy SQL keys can disagree with the JSON id. Only defer the affected original."""
    shared = source(tmp_path, 'shared.mp4')
    separate = source(tmp_path, 'independent.mp4')
    with closing(queue(tmp_path, 'simulation', retain=0)) as current:
        old = current.enqueue(shared, 'video', 'first', held=True)
        current.set_delivery('first', 'ready')
        new = current.enqueue(shared, 'video', 'fresh', held=True)
        current.enqueue(separate, 'video', 'other', held=True)
        current.set_delivery('other', 'ready')
        row = next(r for r in current.records() if r['id'] == new)
        with current.db:
            current.db.execute('UPDATE uploads SET data=? WHERE id=?', (json.dumps(dict(row, id=old)), new))
        baseline = stored(current)
        current._cleanup()
        assert shared.read_bytes() == b'shared.mp4'
        assert stored(current)[new] == baseline[new]
        assert not separate.exists()
        assert any('主键' in message for message in caplog.messages)


@pytest.mark.parametrize('operation', ['delivery', 'worker', 'recovery'])
def test_misaligned_json_id_never_addresses_another_aircrafts_sql_row(tmp_path, operation, caplog):
    """The embedded ID points at a valid foreign key. Preserve both rows and both files."""
    foreign = source(tmp_path, 'foreign.mp4')
    local = source(tmp_path, 'local.mp4')
    with closing(queue(tmp_path, 'simulation')) as old:
        foreign_id = old.enqueue(foreign, 'video', 'foreign', held=True)
    with closing(queue(tmp_path, 'uav001')) as current:
        key = current.enqueue(local, 'video', 'local', held=operation == 'delivery')
        row = next(r for r in current.records() if r['id'] == key)
        row['id'] = foreign_id
        if operation == 'recovery':
            row['state'] = 'uploading'
        with current.db:
            current.db.execute('UPDATE uploads SET data=? WHERE id=?', (json.dumps(row), key))
        baseline = stored(current)
    with closing(queue(tmp_path, 'uav001', retain=0)) as restored:
        assert len(restored.records()) == 2
        restored._ssh, restored._rsync = Mock(), Mock()
        if operation == 'delivery':
            restored.set_delivery('local', 'ready')
            assert not restored.db.execute("SELECT * FROM delivery WHERE session_id='local'").fetchone()
        elif operation == 'worker':
            restored.tick()
        assert stored(restored) == baseline
        restored._ssh.assert_not_called()
        restored._rsync.assert_not_called()
        assert foreign.is_file() and local.is_file()
        assert any('主键' in message for message in caplog.messages)


def test_deleted_duplicate_id_cannot_cancel_a_live_reference_during_recovery(tmp_path):
    """Loading a tombstone is not the same operation as deleting its namesake."""
    path = source(tmp_path, 'shared.mp4')
    with closing(queue(tmp_path, 'simulation')) as old:
        old.enqueue(path, 'video', 'old', held=True)
        old.set_delivery('old', 'ready')
        new_id = old.enqueue(path, 'video', 'fresh', held=True)
        fresh = next(r for r in old.records() if r['id'] == new_id)
        deleted = dict(fresh, session_id='past', state='cache_deleted', created_at=fresh['created_at'] + 1)
        with old.db:
            old.db.execute("INSERT INTO uploads VALUES ('legacy', ?)", (json.dumps(deleted),))
        baseline = stored(old)
    with closing(queue(tmp_path, 'simulation', retain=0)) as current:
        current._cleanup()
        assert path.is_file()
        assert stored(current)[new_id] == baseline[new_id]
        assert stored(current)['legacy'] == baseline['legacy']
