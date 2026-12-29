"""Check upload decisions against late receipts and stale SQLite session state."""

from contextlib import closing
import json
from unittest.mock import Mock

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
