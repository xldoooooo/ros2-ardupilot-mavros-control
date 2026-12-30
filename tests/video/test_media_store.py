"""Exercise durable media transfer, verified ingestion and public-file boundaries locally."""

from contextlib import closing
import errno
import json
import io
from ftplib import FTP
from pathlib import Path
import sqlite3
import subprocess
import tempfile
import time

import cv2
import numpy as np
import pytest
import yaml

from video_service import media_store
from video_service.media_store import MediaStore, atomic_json, file_hash
from video_service.media_transfer import UploadQueue
from video_service.ground_media import GroundMedia
from ground_station_core.event_log import EventLog
from ground_station_core.models import CommandResult, VideoCaptureEvent
from ground_station_core.upstream.status_projector import UpstreamStatusProjector
from tests.video.support import LocalQueue, calibration_file


@pytest.mark.integration
def test_photo_priority_ack_correction_and_cache_retention(tmp_path, monkeypatch):
    """Transfer with real rsync and confirm cleanup follows the ground hash receipt."""
    ground = tmp_path / 'ground with spaces'
    cache = tmp_path / 'cache'
    store = MediaStore(ground, 10**7, calibration_file(tmp_path))
    queue = LocalQueue(cache, 'drone-refresh', 'local', str(ground), 3600, 1024)
    video = cache / 'finished.mp4'
    video.write_bytes(b'original-video-container')
    image = cache / 'photo.jpg'
    pixels = np.random.default_rng(3).integers(0, 256, (72, 128, 3), dtype=np.uint8)
    assert cv2.imwrite(str(image), pixels)
    video_id = queue.enqueue(video, 'video', 'session-a', {'mission_sequence': 3})
    photo_id = queue.enqueue(image, 'image', 'session-a', {
        'source_id': 'refresh', 'mission_sequence': 3, 'waypoint_index': 7, 'photo_no': 21})
    assert all(record['sha256'] == '' for record in queue.records())
    queue.tick()
    assert {row['id']: row['state'] for row in queue.records()} == {
        video_id: 'queued', photo_id: 'awaiting_ack'}
    assert store.ingest_pending()[0]['id'] == photo_id
    assert (ground / 'ack' / 'drone-refresh' / (photo_id + '.json')).exists()
    assert store.get(photo_id)['state'] == 'pending'
    assert store.public_url(store.get(photo_id)) == ''
    queue.tick()
    assert next(row for row in queue.records() if row['id'] == photo_id)['state'] == 'acknowledged'
    assert image.exists()
    write_image = cv2.imwrite

    def write_private(path, *args):
        """Check incomplete corrected pixels never enter the FTP root."""
        assert Path(path).parent == ground / 'staging'
        assert not list((ground / 'public').rglob('*.jpg'))
        return write_image(path, *args)

    with monkeypatch.context() as patch:
        patch.setattr(cv2, 'imwrite', write_private)
        store.process_pending()
    record = store.get(photo_id)
    assert record['state'] == 'ready' and record['variant'] == 'experiment'
    assert record['metadata']['photo_no'] == 21 and record['metadata']['waypoint_index'] == 7
    decoded = cv2.imread(str(image))
    expected = cv2.remap(decoded, *store.photo_maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    _, encoded = cv2.imencode('.jpg', expected, [cv2.IMWRITE_JPEG_QUALITY, 95])
    np.testing.assert_array_equal(cv2.imread(record['path']), cv2.imdecode(encoded, cv2.IMREAD_COLOR))
    assert store.public_url(record).startswith('drone-refresh/session-a/')
    assert store.ingest_pending()[0]['id'] == video_id
    assert store.get(video_id)['state'] == 'original_ready'
    assert not store.get(video_id)['path']
    queue.retain_seconds = 0
    queue.tick()
    assert not image.exists() and not video.exists()
    assert Path(record['original_path']).exists()
    store.ingest_pending()
    queue.tick()
    store.ingest_pending()
    assert store.get(photo_id)['cache_state'] == 'deleted'
    assert store.events()[0]['event'] == 'cache_deleted'
    queue.close()
    store.close()


def test_bad_hash_and_path_traversal_never_ack(tmp_path):
    """Reject corrupt originals, nested filenames and escaped session identifiers."""
    store = MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))
    inbox = store.root / 'inbox' / 'aircraft'
    inbox.mkdir()
    (inbox / 'media.jpg').write_bytes(b'wrong-content')
    manifest = dict(id='media', aircraft_id='aircraft', session_id='session', kind='image',
                    filename='media.jpg', size=13, sha256='0' * 64, created_at=time.time())
    atomic_json(inbox / 'media.json', manifest)
    assert store.ingest_pending()[0]['state'] == 'error'
    assert not store.records() and not list((store.root / 'ack').rglob('*.json'))
    for field, value in [('filename', '../escape.jpg'), ('session_id', '../../outside')]:
        atomic_json(inbox / 'media.json', dict(manifest, **{field: value}))
        assert store.ingest_pending()[0]['state'] == 'error'
    outside = tmp_path / 'outside.json'
    outside.write_text(json.dumps(dict(manifest, session_id='valid')))
    (inbox / 'media.json').unlink()
    (inbox / 'media.json').symlink_to(outside)
    assert store.ingest_pending()[0]['state'] == 'error'
    assert not store.records()
    store.close()


@pytest.mark.integration
def test_retry_restart_and_duplicate_ingestion(tmp_path, monkeypatch):
    """Recover interrupted upload state and ingest the same ID only once."""
    ground, cache = tmp_path / 'ground', tmp_path / 'cache'
    store = MediaStore(ground, 100000, calibration_file(tmp_path))
    queue = LocalQueue(cache, 'new', 'local', str(ground), 3600, 0)
    source = cache / 'clip.mp4'
    source.write_bytes(b'video')
    record_id = queue.enqueue(source, 'video', 'session')
    with monkeypatch.context() as patch:
        patch.setattr(queue, '_ssh', lambda *args: (_ for _ in ()).throw(OSError('offline')))
        queue.tick()
    record = queue.records()[0]
    assert record['state'] == 'retry' and 'offline' in record['error']
    assert source.exists()
    queue._save(record, state='uploading', retry_at=0)
    queue.close()
    queue = LocalQueue(cache, 'new', 'local', str(ground), 3600, 0)
    assert queue.records()[0]['state'] == 'retry'
    queue.tick()
    manifest_path = ground / 'inbox' / 'new' / (record_id + '.json')
    manifest = json.loads(manifest_path.read_text())
    store.ingest_pending()
    # A worker crash after the move but before ACK simply republishes the manifest.
    atomic_json(manifest_path, manifest)
    assert store.ingest_pending()[0]['state'] == 'ingested'
    assert len(store.records()) == 1
    queue.tick()
    assert queue.records()[0]['state'] == 'acknowledged'
    queue.close()
    store.close()


def test_capacity_keeps_active_and_aircraft_ownership(tmp_path):
    """Evict oldest completed media without exposing originals or removing active work."""
    store = MediaStore(tmp_path / 'ground', 16, calibration_file(tmp_path))
    active = store.create_record('refresh', 'same-session')
    staging = store.root / 'staging' / 'active.mp4.tmp'
    staging.write_bytes(b'active')
    first = tmp_path / 'one.mp4'
    first.write_bytes(b'a' * 10)
    first_id = store.register_processed(first, 'refresh', 'same-session')
    second = tmp_path / 'two.mp4'
    second.write_bytes(b'b' * 10)
    second_id = store.register_processed(second, 'new', 'same-session', {'variant': 'rebuilt'})
    assert store.cleanup() == [first_id]
    assert store.get(first_id)['state'] == 'deleted'
    assert not store.public_url(store.get(first_id))
    assert store.get(active)['state'] == 'recording' and staging.exists()
    assert Path(store.get(second_id)['path']).is_file()
    with pytest.raises(ValueError, match='active'):
        store.delete(active)
    with pytest.raises(ValueError):
        store.update(second_id, path=str(tmp_path / 'outside.mp4'))
    store.close()


@pytest.mark.parametrize('failure', ['busy', 'commit', 'nested'])
def test_recording_publication_preserves_source_on_database_failure(tmp_path, failure):
    """A competing writer, failed commit or caller-owned transaction cannot lose the clip."""
    with closing(MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))) as store:
        record_id = store.create_record('uav002', 'flight')
        before = store.get(record_id)
        clip = store.root / 'staging' / f'{record_id}.mkv'
        clip.write_bytes(b'validated')
        store.db.execute('PRAGMA busy_timeout=60')
        with closing(sqlite3.connect(store.root / 'media.sqlite3')) as other:
            if failure == 'busy':
                other.execute('BEGIN IMMEDIATE')
            elif failure == 'commit':
                def deny_commit(operation, action, *_):
                    if operation == sqlite3.SQLITE_TRANSACTION and action == 'COMMIT':
                        return sqlite3.SQLITE_DENY
                    return sqlite3.SQLITE_OK

                store.db.set_authorizer(deny_commit)
            else:
                store.db.execute("INSERT INTO events VALUES ('sentinel', '{}')")
            with pytest.raises(sqlite3.DatabaseError):
                store.register_processed(clip, 'uav002', 'flight', record_id=record_id)
            store.db.set_authorizer(None)
            assert store.db.in_transaction == (failure == 'nested')
            assert other.execute('SELECT count(*) FROM events').fetchone() == (0,)
            if failure == 'nested':
                assert store.db.execute('SELECT count(*) FROM events').fetchone() == (1,)
                store.db.rollback()
        assert store.db.execute('PRAGMA busy_timeout').fetchone() == (60,)
        assert store.get(record_id) == before and clip.read_bytes() == b'validated'
        assert not list((store.root / 'public').rglob('*.mkv'))
        assert store.register_processed(clip, 'uav002', 'flight', record_id=record_id) == record_id
        assert Path(store.get(record_id)['path']).read_bytes() == b'validated'
        assert not clip.exists()


def test_recording_publication_does_not_overwrite_an_unindexed_file(tmp_path):
    """An older same-name clip can survive on disk without a matching SQLite row."""
    with closing(MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))) as store:
        record_id = store.create_record('uav002', 'flight')
        existing = store._media_path('public', store.get(record_id), '.mkv')
        existing.parent.mkdir(parents=True)
        existing.write_bytes(b'previous')
        clip = tmp_path / 'outside.mkv'
        clip.write_bytes(b'new')
        store.register_processed(clip, 'uav002', 'flight', record_id=record_id)
        published = Path(store.get(record_id)['path'])
        assert existing.read_bytes() == b'previous'
        assert published != existing and published.read_bytes() == b'new'
        assert not clip.exists()
        # Reusing the same record would leave its first published file unindexed.
        clip.write_bytes(b'another')
        with pytest.raises(FileExistsError):
            store.register_processed(clip, 'uav002', 'flight', record_id=record_id)
        assert Path(store.get(record_id)['path']) == published
        assert clip.read_bytes() == b'another' and published.read_bytes() == b'new'


def test_recording_publication_does_not_replace_a_racing_file(tmp_path, monkeypatch):
    """A name can be taken after selection, before the final filesystem operation."""
    with closing(MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))) as store:
        clip = tmp_path / 'outside.mkv'
        clip.write_bytes(b'validated')
        original = store._media_path

        def occupied(*args, **kwargs):
            target = original(*args, **kwargs)
            target.parent.mkdir(parents=True)
            target.write_bytes(b'other')
            return target

        monkeypatch.setattr(store, '_media_path', occupied)
        with pytest.raises(FileExistsError):
            store.register_processed(clip, 'uav002', 'flight')
        other, = (store.root / 'public').rglob('*.mkv')
        assert other.read_bytes() == b'other' and clip.read_bytes() == b'validated'
        assert not store.records() and not store.db.in_transaction


@pytest.mark.parametrize('replace', ['source', 'destination', 'committed'])
def test_recording_publication_never_removes_a_replacement_at_commit(tmp_path, replace):
    """Simulate a different file taking one of the names just as SQLite commits."""
    with closing(MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))) as store:
        record_id = store.create_record('uav002', 'flight')
        source = store.root / 'staging' / f'{record_id}.mkv'
        source.write_bytes(b'validated')
        destination = store._media_path('public', store.get(record_id), '.mkv')
        other = tmp_path / 'unrelated.mkv'
        other.write_bytes(b'unrelated')

        def exchange(operation, action, *_):
            if operation == sqlite3.SQLITE_TRANSACTION and action == 'COMMIT' and other.exists():
                if replace == 'source':
                    other.replace(source)
                else:
                    other.replace(destination)
                    if replace == 'destination':
                        return sqlite3.SQLITE_DENY
            return sqlite3.SQLITE_OK

        store.db.set_authorizer(exchange)
        if replace == 'source':
            store.register_processed(source, 'uav002', 'flight', record_id=record_id)
            assert source.read_bytes() == b'unrelated'
            assert destination.read_bytes() == b'validated'
        else:
            with pytest.raises(sqlite3.DatabaseError if replace == 'destination' else OSError):
                store.register_processed(source, 'uav002', 'flight', record_id=record_id)
            assert destination.read_bytes() == b'unrelated'
            assert source.read_bytes() == b'validated'
            record = store.get(record_id)
            assert not record['path'] and not record['processed_size'] and not store.public_url(record)


def test_recording_publication_checks_what_was_renamed(tmp_path, monkeypatch):
    """Exchange the source after the initial check but before the actual rename."""
    with closing(MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))) as store:
        source = tmp_path / 'source.mkv'
        source.write_bytes(b'validated')
        other = tmp_path / 'other.mkv'
        other.write_bytes(b'replacement')
        move = media_store._move_exclusive

        def exchange(path, target):
            other.replace(path)
            move(path, target)

        monkeypatch.setattr(media_store, '_move_exclusive', exchange)
        with pytest.raises(OSError):
            store.register_processed(source, 'uav002', 'flight')
        assert source.read_bytes() == b'validated' and not store.records()
        foreign, = (store.root / 'public').rglob('*.mkv')
        assert foreign.read_bytes() == b'replacement'


@pytest.mark.parametrize('mode', ['exchange', 'repeat', 'public'])
def test_recording_publication_cross_device_rechecks_before_source_cleanup(tmp_path, mode):
    """Either staging or the public path may point at a different filesystem."""
    other = Path('/dev/shm')
    if not other.is_dir() or other.stat().st_dev == tmp_path.stat().st_dev:
        pytest.skip('Requires a separate temporary filesystem')
    root = tmp_path / 'ground'
    root.mkdir()
    with tempfile.TemporaryDirectory(dir=other) as directory:
        (root / ('public' if mode == 'public' else 'staging')).symlink_to(directory)
        with closing(MediaStore(root, 10000, calibration_file(tmp_path))) as store:
            record_id = store.create_record('uav002', 'flight')
            source = root / 'staging' / f'{record_id}.mkv'
            source.write_bytes(b'validated')
            destination = store._media_path('public', store.get(record_id), '.mkv')
            if mode == 'public':
                store.register_processed(source, 'uav002', 'flight', record_id=record_id)
                registered = store.get(record_id)['path']
                store.register_processed(registered, 'uav002', 'flight', record_id=record_id)
                assert store.get(record_id)['path'] == registered
                assert store.public_url(store.get(record_id)) == destination.relative_to(root / 'public').as_posix()
                assert destination.read_bytes() == b'validated' and not source.exists()
            elif mode == 'exchange':
                replacement = tmp_path / 'other.mkv'
                replacement.write_bytes(b'replacement')

                def swap(operation, action, *_):
                    if operation == sqlite3.SQLITE_TRANSACTION and action == 'COMMIT' and replacement.exists():
                        replacement.replace(destination)
                    return sqlite3.SQLITE_OK

                store.db.set_authorizer(swap)
                with pytest.raises(OSError):
                    store.register_processed(source, 'uav002', 'flight', record_id=record_id)
                assert source.read_bytes() == b'validated' and destination.read_bytes() == b'replacement'
                assert not store.public_url(store.get(record_id))
            else:
                destination.parent.mkdir(parents=True)
                destination.write_bytes(b'already published')
                store.update(record_id, path=str(destination), state='ready')
                store.register_processed(destination, 'uav002', 'flight', record_id=record_id)
                assert destination.read_bytes() == b'already published' and store.public_url(store.get(record_id))


def test_recording_publication_reports_missing_rename_api(tmp_path, monkeypatch):
    """Unsupported libc must produce a normal filesystem error."""
    monkeypatch.setattr(media_store.ctypes, 'CDLL', lambda *args, **kwargs: object())
    with pytest.raises(OSError) as error:
        media_store._move_exclusive(tmp_path / 'original.mkv', tmp_path / 'published.mkv')
    assert error.value.errno == errno.ENOSYS


def test_recording_publication_withdraws_url_after_unexpected_size_change(tmp_path):
    """A stale listing must not advertise a file of a different length as validated."""
    with closing(MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))) as store:
        clip = tmp_path / 'recording.mkv'
        clip.write_bytes(b'validated')
        record = store.get(store.register_processed(clip, 'uav002', 'flight'))
        assert store.public_url(record)
        Path(record['path']).write_bytes(b'replacement')
        assert not store.public_url(record)


def test_recording_publication_rolls_back_reservation_on_file_error(tmp_path):
    """A real directory error must leave a retryable input and no phantom recording."""
    with closing(MediaStore(tmp_path / 'ground', 10000, calibration_file(tmp_path))) as store:
        clip = tmp_path / 'outside.mkv'
        clip.write_bytes(b'validated')
        blocked = store.root / 'public' / 'uav002'
        blocked.write_bytes(b'occupied')
        with pytest.raises(OSError):
            store.register_processed(clip, 'uav002', 'flight')
        assert not store.records() and not store.db.in_transaction
        assert clip.read_bytes() == b'validated' and blocked.read_bytes() == b'occupied'
        blocked.unlink()
        result = store.register_processed(clip, 'uav002', 'flight')
        assert Path(store.get(result)['path']).read_bytes() == b'validated'


@pytest.mark.integration
def test_photo_processing_failure_retains_acknowledged_original(tmp_path):
    """A photo decoding fault leaves an explicit state and never revokes original ACK."""
    ground = tmp_path / 'ground'
    store = MediaStore(ground, 100000, calibration_file(tmp_path))
    queue = LocalQueue(tmp_path / 'cache', 'new', 'local', str(ground), 3600, 0)
    image = tmp_path / 'invalid.jpg'
    image.write_bytes(b'invalid image')
    record_id = queue.enqueue(image, 'image', 'session')
    queue.tick()
    store.ingest_pending()
    assert (ground / 'ack' / 'new' / (record_id + '.json')).exists()
    store.process_pending()
    record = store.get(record_id)
    assert record['state'] == 'processing_error' and 'decode' in record['error']
    assert Path(record['original_path']).is_file()
    assert store.public_url(record) == ''
    queue.close()
    store.close()


@pytest.mark.integration
def test_ack_loss_republishes_manifest(tmp_path):
    """A missing receipt retries its existing ID rather than waiting forever."""
    ground = tmp_path / 'ground'
    queue = LocalQueue(tmp_path / 'cache', 'refresh', 'local', str(ground), 0, 0)
    source = tmp_path / 'clip.mp4'
    source.write_bytes(b'original')
    record_id = queue.enqueue(source, 'video', 's')
    queue.tick()
    manifest = ground / 'inbox' / 'refresh' / (record_id + '.json')
    manifest.unlink()
    record = queue.records()[0]
    queue._save(record, retry_at=0)
    queue.tick()
    assert manifest.exists() and source.exists()
    assert file_hash(source) == queue.records()[0]['sha256']
    queue.close()


@pytest.mark.integration
def test_retry_repairs_same_size_corrupt_payload(tmp_path):
    """Rsync must repair content corruption even when destination length already matches."""
    ground = tmp_path / 'ground'
    store = MediaStore(ground, 100000, calibration_file(tmp_path))
    queue = LocalQueue(tmp_path / 'cache', 'refresh', 'local', str(ground), 3600, 0)
    source = tmp_path / 'clip.mp4'
    source.write_bytes(b'original-data')
    record_id = queue.enqueue(source, 'video', 's')
    queue.tick()
    payload = ground / 'inbox' / 'refresh' / (record_id + '.mp4')
    payload.write_bytes(b'x' * source.stat().st_size)
    assert store.ingest_pending()[0]['state'] == 'error'
    record = queue.records()[0]
    queue._save(record, retry_at=0)
    queue.tick()
    assert store.ingest_pending()[0]['state'] == 'ingested'
    assert file_hash(Path(store.get(record_id)['original_path'])) == file_hash(source)
    queue.close()
    store.close()


@pytest.mark.integration
def test_eviction_before_ack_restores_original_without_stale_receipt(tmp_path):
    """Eviction must not leave a retry unindexed or allow an obsolete cached ACK."""
    ground = tmp_path / 'ground'
    store = MediaStore(ground, 100000, calibration_file(tmp_path))
    queue = LocalQueue(tmp_path / 'cache', 'refresh', 'local', str(ground), 0, 0)
    source = tmp_path / 'clip.mp4'
    source.write_bytes(b'original')
    record_id = queue.enqueue(source, 'video', 's')
    queue.tick()
    manifest_path = ground / 'inbox' / 'refresh' / (record_id + '.json')
    manifest = json.loads(manifest_path.read_text())
    store.ingest_pending()
    receipt = json.loads((ground / 'ack' / 'refresh' / (record_id + '.json')).read_text())
    atomic_json(queue.root / 'acks' / (record_id + '.json'), receipt)
    store.delete(record_id)
    # The payload-free retry cannot ACK an already evicted original.
    atomic_json(manifest_path, manifest)
    assert store.ingest_pending()[0]['state'] == 'error'
    queue.tick()
    assert source.exists() and queue.records()[0]['state'] == 'awaiting_ack'
    record = queue.records()[0]
    queue._save(record, retry_at=0)
    queue.tick()
    assert store.ingest_pending()[0]['state'] == 'ingested'
    restored = store.get(record_id)
    assert restored['state'] == 'original_ready' and Path(restored['original_path']).read_bytes() == b'original'
    queue.tick()
    assert not source.exists() and Path(restored['original_path']).exists()
    queue.close()
    store.close()


def test_session_calibration_is_frozen_across_restart(tmp_path):
    """Configuration edits apply to the next session while old photos retain their lens model."""
    calibration = calibration_file(tmp_path)
    store = MediaStore(tmp_path / 'ground', 10**7, calibration)
    first = store.session_intrinsics('refresh', 'first')
    frozen = first.read_bytes()
    data = yaml.safe_load(calibration.read_text())
    data['distortion_coefficients']['data'][0] = -0.1
    calibration.write_text(yaml.safe_dump(data))
    assert store.session_intrinsics('refresh', 'first').read_bytes() == frozen
    assert store.session_intrinsics('refresh', 'second').read_bytes() != frozen
    store.close()
    store = MediaStore(tmp_path / 'ground', 10**7, calibration)
    assert store.session_intrinsics('refresh', 'first').read_bytes() == frozen
    store.close()


@pytest.mark.integration
def test_upload_summary_has_pending_and_cleanup_states_without_paths(tmp_path):
    """Ground notices can distinguish pending uploads without exposing aircraft paths."""
    queue = LocalQueue(tmp_path / 'cache', 'refresh', 'local', str(tmp_path / 'ground'), 0, 0)
    source = tmp_path / 'photo.jpg'
    source.write_bytes(b'photo')
    record_id = queue.enqueue(source, 'image', 's', {'photo_no': 12, 'waypoint_index': 3})
    queue.enqueue_event('start', 's')
    summary = queue.summary('s')
    assert len(summary) == 1 and summary[0]['id'] == record_id
    assert summary[0]['state'] == 'queued' and summary[0]['cache_state'] == 'retained'
    assert 'path' not in summary[0] and summary[0]['metadata']['photo_no'] == 12
    assert queue.summary('other-session') == []
    queue.close()


@pytest.mark.integration
def test_capacity_grace_preserves_receipt_then_evicts_original(tmp_path, monkeypatch):
    """An over-capacity arrival gets a short ACK window and a visible storage warning."""
    ground = tmp_path / 'ground'
    store = MediaStore(ground, 4, calibration_file(tmp_path))
    queue = LocalQueue(tmp_path / 'cache', 'refresh', 'local', str(ground), 3600, 0)
    source = tmp_path / 'clip.mp4'
    source.write_bytes(b'original')
    record_id = queue.enqueue(source, 'video', 's')
    queue.tick()
    store.ingest_pending()
    assert store.cleanup() == []
    assert store.storage()['over_limit'] and store.storage()['error']
    assert (ground / 'ack' / 'refresh' / (record_id + '.json')).exists()
    future = time.time() + 61
    monkeypatch.setattr('video_service.media_store.time.time', lambda: future)
    assert store.cleanup() == [record_id]
    assert not store.storage()['over_limit']
    queue.close()
    store.close()


def test_failed_recording_staging_is_managed_but_active_is_preserved(tmp_path):
    """Failed recordings are reclaimable by their ID without deleting another active file."""
    store = MediaStore(tmp_path / 'ground', 10, calibration_file(tmp_path))
    failed = store.create_record('refresh', 'failed')
    active = store.create_record('refresh', 'active')
    failed_path = store.root / 'staging' / (failed + '.mkv')
    active_path = store.root / 'staging' / (active + '.mkv')
    failed_path.write_bytes(b'a' * 10)
    active_path.write_bytes(b'b' * 5)
    store.update(failed, state='error', error='Recording interrupted')
    assert store.cleanup() == [failed]
    assert not failed_path.exists() and active_path.exists()
    store.close()


@pytest.mark.integration
@pytest.mark.parametrize('reused_ticket', [False, True])
def test_serial_inspections_upload_finalize_and_download_their_single_08_video(tmp_path, reused_ticket):
    """Check the legacy pair and two grant holders reusing ticket 1 through rsync, FTP and decode."""
    ground = GroundMedia({
        'root': str(tmp_path / 'ground'), 'intrinsics': str(calibration_file(tmp_path)),
        'public_host': '127.0.0.1', 'listen': '127.0.0.1', 'ftp_port': 0,
        'ftp_passive_ports': [0, 0], 'backend': 'cpu', 'cpu_threads': 2,
    })
    queue = LocalQueue(tmp_path / 'cache', 'uav002', 'local', str(ground.root), 3600, 0)
    sent = []
    projector = UpstreamStatusProjector(
        lambda: 'UAV01001', lambda payload: not sent.append(dict(payload)), EventLog()
    )
    paths = []
    try:
        ground._start_ftp()
        for stamp, color in ((8, 'red'), (18, 'blue')):
            ticket = 1 if reused_ticket else stamp
            generation = 2**63 + stamp if reused_ticket else 0
            session = f'mission-20261027-1633{stamp:02}'
            metadata = {'source_id': 'serial-gui', 'mission_sequence': ticket}
            if generation:
                metadata['lease_generation'] = generation
            notice = dict(metadata, aircraft_id='uav002', session_id=session, started_at=time.time())
            ground.session(dict(notice, action='start'))
            ground.session(dict(notice, action='end', ended_at=time.time()))
            source = tmp_path / f'recording-20261027-1633{stamp:02}-000000.mp4'
            subprocess.run([
                'ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'color={color}:s=128x72:r=10',
                '-t', '1.2', '-c:v', 'libx264', '-threads', '1', str(source),
            ], check=True, capture_output=True)
            photo = tmp_path / f'snapshot-20261027-1633{stamp:02}-000001-photoNo-%E6%B5%8B%E8%AF%95.jpg'
            assert cv2.imwrite(str(photo), np.full((72, 128, 3), 120, dtype=np.uint8))
            queue.enqueue(source, 'video', session, metadata)
            queue.enqueue(photo, 'image', session, dict(
                metadata, sequence=42, waypoint_index=1, photo_no='测试'))
            for _ in range(2):
                queue.tick()
                assert all(row['state'] == 'ingested' for row in ground.store.ingest_pending())
            ground.store.process_pending()
            inventory = ground.inventory()['records']
            images = [row for row in inventory if row['session_id'] == session and row['kind'] == 'image']
            assert len(images) == 1 and images[0]['state'] == 'ready'
            assert images[0]['mission_sequence'] == ticket
            assert images[0]['lease_generation'] == generation
            assert images[0]['source_id'] == 'serial-gui' and images[0]['metadata']['sequence'] == 42
            assert Path(images[0]['path']).name == photo.name
            assert Path(images[0]['original_path']).name == photo.name

            projector.begin_mission(ticket, 'inspection', (1,), source_id='serial-gui', lease_generation=generation)
            projector.observe_video_capture(VideoCaptureEvent(
                1, 'serial-gui', 42, True, 2, ticket, 1, '测试', '', '', generation,
            ))
            projector.observe_result(CommandResult(1, ticket, 'waypoints', True, '完成'))
            projector.begin_landing(ticket + 1)
            projector.observe_result(CommandResult(2, ticket + 1, 'land', True, '落地'))
            before = sum(row['uavStatus'] == '08' for row in sent)
            photos_before = sum(row['uavStatus'] == '09' for row in sent)
            projector.observe_ground_media(tuple(ground.inventory()['records']))
            assert sum(row['uavStatus'] == '08' for row in sent) == before
            assert sum(row['uavStatus'] == '09' for row in sent) == photos_before + 1
            assert sent[-1]['data']['pointPic'] == images[0]['ftp_path']
            photo_bytes = io.BytesIO()
            with FTP() as ftp:
                ftp.connect('127.0.0.1', ground.ftp.socket.getsockname()[1], timeout=5)
                ftp.login()
                ftp.retrbinary('RETR ' + images[0]['ftp_path'], photo_bytes.write)
            decoded = cv2.imdecode(np.frombuffer(photo_bytes.getvalue(), dtype=np.uint8), cv2.IMREAD_COLOR)
            assert decoded is not None and decoded.shape == (72, 128, 3)

            ground._finalize_uploaded_videos()
            ground._finalize_uploaded_videos()
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                videos = [row for row in ground.store.records()
                          if row['session_id'] == session and row['variant'] == 'rebuilt']
                if videos and videos[0]['state'] in ('ready', 'error'):
                    break
                time.sleep(.05)
            assert len(videos) == 1 and videos[0]['state'] == 'ready', videos
            inventory = tuple(ground.inventory()['records'])
            projector.observe_ground_media(inventory)
            projector.observe_ground_media(inventory)
            assert sum(row['uavStatus'] == '08' for row in sent) == before + 1
            message = sent[-1]
            assert message['uavStatus'] == '08' and set(message['data']) == {'videoPath', 'JPGPath'}
            path = message['data']['videoPath']
            assert path.startswith(f'/uav002/{session}/') and path.endswith('.mp4')
            paths.append(path)
            public = next(row for row in inventory if row['ftp_path'] == path)
            assert public['lease_generation'] == generation
            assert Path(public['path']).name.startswith('recording-')
            assert public['download_url'].startswith('http://')
            downloaded = io.BytesIO()
            with FTP() as ftp:
                ftp.connect('127.0.0.1', ground.ftp.socket.getsockname()[1], timeout=5)
                ftp.login()
                ftp.retrbinary('RETR ' + path, downloaded.write)
            assert downloaded.getvalue() == Path(public['path']).read_bytes()
            received = tmp_path / f'downloaded-{stamp}.mp4'
            received.write_bytes(downloaded.getvalue())
            probe = subprocess.run([
                'ffprobe', '-v', 'error', '-count_frames', '-select_streams', 'v:0',
                '-show_entries', 'stream=nb_read_frames', '-of', 'json', str(received),
            ], check=True, capture_output=True, text=True)
            assert int(json.loads(probe.stdout)['streams'][0]['nb_read_frames']) == 12
            capture = cv2.VideoCapture(str(received))
            ok, frame = capture.read()
            capture.release()
            assert ok
            blue, _, red = frame.mean(axis=(0, 1))
            assert red > blue if color == 'red' else blue > red
        assert len(set(paths)) == 2
    finally:
        queue.close()
        ground.close()
        ground.store.close()
