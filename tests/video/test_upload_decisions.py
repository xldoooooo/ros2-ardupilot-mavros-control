"""Check upload decisions against late receipts and stale SQLite session state."""

from contextlib import closing
import json
import sqlite3
from unittest.mock import Mock, patch

import pytest

from video_service.media_transfer import UploadQueue


def queue(tmp_path, aircraft='simulation'):
    """Use the same WAL database without any network access."""
    return UploadQueue(tmp_path / 'cache', aircraft, 'unused', '/unused', retain_seconds=0)


def waiting_for_ack(current, tmp_path):
    """Upload to a process substitute, then prepare a matching receipt for the next poll."""
    path = tmp_path / 'original.mp4'
    path.write_bytes(b'original recording')
    current.enqueue(path, 'video', 'round')
    current._ssh = Mock()
    current._rsync = Mock()
    current.tick()
    row, = current.records()
    assert row['state'] == 'awaiting_ack'
    receipt = {key: row[key] for key in ('id', 'sha256', 'size')}

    def receive(*args):
        (current.root / 'acks' / (row['id'] + '.json')).write_text(json.dumps(receipt))

    current._rsync = Mock(side_effect=receive)
    return path


@pytest.mark.parametrize('change', ['failed', 'ready', 'foreign'])
def test_late_ack_observes_decision_and_owner_at_write_time(tmp_path, change):
    """The active writer must recheck a commit made just before it locks the database."""
    with closing(queue(tmp_path)) as current:
        path = waiting_for_ack(current, tmp_path)
        actor = 'uav001' if change == 'foreign' else 'simulation'
        with closing(queue(tmp_path, actor)) as other:
            snapshots = []

            def before_write(sql):
                if sql.startswith('BEGIN') and not snapshots:
                    if change == 'foreign':
                        other.unavailable_video('round')
                    else:
                        other.set_delivery('round', change, 'expired')
                    snapshots.append(other.records())

            current.db.set_trace_callback(before_write)
            current._read_acks()
            current.db.set_trace_callback(None)
            assert len(snapshots) == 1
            row = current.records()[0]
            if change == 'foreign':
                assert current.records() == snapshots[0]
            elif change == 'failed':
                assert row['state'] == 'needs_attention' and row['error'] == 'expired'
            else:
                assert row['state'] == 'retained'
            current._cleanup()
            assert path.exists() == (change != 'ready')


@pytest.mark.parametrize('state', ['acknowledged', 'retained'])
def test_existing_failure_blocks_delete_even_after_a_stale_ack_overwrite(tmp_path, state):
    """Old writers could leave the authoritative failure and a stale eligible upload row."""
    with closing(queue(tmp_path)) as current:
        path = waiting_for_ack(current, tmp_path)
        if state == 'acknowledged':
            current._read_acks()
        else:
            current.set_delivery('round', 'ready')
        with current.db:
            current.db.execute("INSERT OR REPLACE INTO delivery VALUES ('round', 'failed', 'expired')")
        assert current.records()[0]['state'] == state
        current._cleanup()
        assert path.read_bytes() == b'original recording'
        row, = current.records()
        assert row['state'] == 'needs_attention' and row['error'] == 'expired'


def test_retained_original_needs_its_ready_decision_at_deletion(tmp_path):
    """A retained recording can have no independent upload ACK."""
    path = tmp_path / 'recording.mp4'
    path.write_bytes(b'original')
    with closing(queue(tmp_path)) as current:
        current.enqueue(path, 'video', 'round', held=True)
        current.set_delivery('round', 'ready')
        with current.db:
            current.db.execute("DELETE FROM delivery WHERE session_id='round'")
        current._cleanup()
        assert path.read_bytes() == b'original' and current.records()[0]['error']


@pytest.mark.parametrize('decision, unrelated', [('ready', False), ('ready', True), ('failed', True),
                                                  ('fallback', False)])
def test_decision_for_missing_session_cannot_authorize_another_profile(tmp_path, decision, unrelated):
    """Real callers always have queue rows. An unbound decision cannot be safely attributed."""
    with closing(queue(tmp_path)) as previous:
        if unrelated:
            previous.unavailable_video('other')
        previous.set_delivery('empty', decision)
        assert not previous.db.execute('SELECT * FROM delivery').fetchall()
    path = tmp_path / 'current.mp4'
    path.write_bytes(b'current')
    with closing(queue(tmp_path, 'uav001')) as current:
        current.enqueue(path, 'video', 'empty', held=True)
        current._cleanup()
        assert path.read_bytes() == b'current'
        assert current.delivery_sessions() == ['empty']
        assert current.records()[-1]['state'] == 'held'


def test_preexisting_orphan_is_not_silently_attached_to_a_new_registration(tmp_path):
    """Keep an unbound legacy decision and source bytes intact without reviving the old ID."""
    with closing(queue(tmp_path)) as previous:
        with previous.db:
            previous.db.execute("INSERT INTO delivery VALUES ('empty', 'ready', '')")
    path = tmp_path / 'current.mp4'
    path.write_bytes(b'current')
    with closing(queue(tmp_path, 'uav001')) as current:
        with pytest.raises(RuntimeError, match='归属'):
            current.enqueue_event('session_start', 'empty')
        with pytest.raises(RuntimeError, match='归属'):
            current.enqueue(path, 'video', 'empty', held=True)
        assert not current.records()
        assert list(current.db.execute('SELECT * FROM delivery')) == [('empty', 'ready', '')]
        current.enqueue(path, 'video', 'independent', held=True)
        current._cleanup()
        assert current.delivery_sessions() == ['independent']
        assert path.read_bytes() == b'current'


@pytest.mark.parametrize('change', ['foreign', 'session', 'path', 'kind', 'created', 'removed',
                                    'held', 'cache_deleted', 'new-attempt'])
def test_late_ack_never_replaces_another_snapshot_under_the_same_sql_key(tmp_path, change):
    """A receipt is for the exact pending attempt, not every later row sharing its ID."""
    with closing(queue(tmp_path)) as current, closing(queue(tmp_path, 'other')) as writer:
        original = waiting_for_ack(current, tmp_path)
        replacement = tmp_path / 'replacement.mp4'
        replacement.write_bytes(b'other recording')
        row, = current.records()
        changes = {
            'foreign': dict(aircraft_id='other', session_id='fresh', path=str(replacement), state='held'),
            'session': dict(session_id='new'),
            'path': dict(path=str(replacement)),
            'kind': dict(kind='image'),
            'created': dict(created_at=row['created_at'] + 1),
            'held': dict(state='held'),
            'cache_deleted': dict(state='cache_deleted'),
            'new-attempt': dict(attempts=row['attempts'] + 1),
        }
        snapshots = []

        def before_write(sql):
            if not sql.startswith('BEGIN') or snapshots:
                return
            with writer.db:
                if change == 'removed':
                    writer.db.execute('DELETE FROM uploads WHERE id=?', (row['id'],))
                else:
                    revised = dict(row, **changes[change])
                    writer.db.execute('UPDATE uploads SET data=? WHERE id=?', (json.dumps(revised), row['id']))
            snapshots.append(list(writer.db.execute('SELECT id, data FROM uploads')))

        current.db.set_trace_callback(before_write)
        current._read_acks()
        current.db.set_trace_callback(None)
        current._cleanup()
        assert len(snapshots) == 1 and list(current.db.execute('SELECT id, data FROM uploads')) == snapshots[0]
        assert original.read_bytes() == b'original recording'
        assert replacement.read_bytes() == b'other recording'


def test_reformatted_legacy_row_still_accepts_its_matching_ack(tmp_path):
    """Old JSON spacing, escaping and key order are not evidence of a new attempt."""
    with closing(queue(tmp_path)) as current:
        original = waiting_for_ack(current, tmp_path)
        row, = current.records()
        with current.db:
            raw = json.dumps(row, sort_keys=True, separators=(',', ':'))
            current.db.execute('UPDATE uploads SET data=? WHERE id=?', (raw, row['id']))
        current._read_acks()
        assert current.records()[0]['state'] == 'acknowledged'
        current._cleanup()
        assert not original.exists()


@pytest.mark.parametrize('stage', ['start', 'hashed'])
def test_upload_must_claim_the_same_attempt_before_sending_bytes(tmp_path, stage):
    """Replace a local row before its first update or after hashing but before payload transfer."""
    with closing(queue(tmp_path)) as current, closing(queue(tmp_path)) as writer:
        path = tmp_path / 'original.mp4'
        path.write_bytes(b'pending')
        current.enqueue(path, 'video', 'round')
        current._ssh, current._rsync = Mock(), Mock()
        replacement = dict(current.records()[0], session_id='other', state='held')
        commits = []

        def before_write(sql):
            if sql.startswith('BEGIN'):
                commits.append(sql)
                if len(commits) == (1 if stage == 'start' else 2):
                    with writer.db:
                        writer.db.execute('UPDATE uploads SET data=?', (json.dumps(replacement),))

        current.db.set_trace_callback(before_write)
        current.tick()
        current.db.set_trace_callback(None)
        current._rsync.assert_not_called()
        assert current.records() == [replacement]
        assert path.read_bytes() == b'pending'


def test_new_registration_cannot_replace_an_existing_primary_key(tmp_path):
    """A new registration may never act as an update, even on an ID collision."""
    with closing(queue(tmp_path)) as current:
        key = current.enqueue_event('session_start', 'first')
        baseline = current.records()
        with patch('video_service.media_transfer.uuid.uuid4', return_value=Mock(hex=key)):
            with pytest.raises(sqlite3.IntegrityError):
                current.enqueue_event('session_start', 'second')
        assert current.records() == baseline


@pytest.mark.parametrize('result', ['success', 'failed'])
def test_replaced_inflight_attempt_cannot_publish_or_stop_valid_siblings(tmp_path, result):
    """An old rsync result must not publish a stale manifest or cancel the surviving round."""
    with closing(queue(tmp_path)) as current, closing(queue(tmp_path)) as writer:
        path = tmp_path / 'original.mp4'
        path.write_bytes(b'pending')
        key = current.enqueue(path, 'video', 'round')
        current.unavailable_video('round')
        current._ssh = Mock()

        def transfer(source, destination):
            if source != path:
                return
            with writer.db:
                row = next(row for row in writer.records() if row['id'] == key)
                changed = dict(row, session_id='other', state='held')
                writer.db.execute('UPDATE uploads SET data=? WHERE id=?', (json.dumps(changed), key))
            if result == 'failed':
                raise RuntimeError('Permission denied')

        current._rsync = Mock(side_effect=transfer)
        current.tick()
        assert current._rsync.call_count == 1 and current._ssh.call_count == 1
        assert not current.db.execute('SELECT * FROM delivery').fetchall()
        assert {r['session_id']: r['state'] for r in current.records()} == {'round': 'held', 'other': 'held'}
        assert path.read_bytes() == b'pending'
