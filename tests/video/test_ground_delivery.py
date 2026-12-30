"""Verify live-first video delivery, original fallback and persistent terminal failures."""

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from unittest.mock import Mock, patch

import pytest

from video_service.ground_media import GroundMedia
from video_service.recording_session import RecordingFragment
from tests.video.support import LocalQueue, calibration_file


def ground(tmp_path, timeout=600):
    """Create an isolated receiver with CPU encoding and no listeners or aircraft."""
    return GroundMedia({'root': str(tmp_path / 'ground'), 'intrinsics': str(calibration_file(tmp_path)),
                        'public_host': '127.0.0.1', 'backend': 'cpu', 'cpu_threads': 1,
                        'delivery_timeout_seconds': timeout})


def notice(session='session-one', mission=8, action='end'):
    """Identify one ended inspection without any ROS flight command."""
    return dict(aircraft_id='uav002', session_id=session, source_id='delivery-gui',
                mission_sequence=mission, started_at=time.time() - 5, ended_at=time.time(),
                landed_at=time.time(), action=action)


def video(path, color='red'):
    """Generate twelve real H.264 frames for decoding and packet-copy merge checks."""
    subprocess.run(['ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'color={color}:s=128x72:r=10',
                    '-t', '1.2', '-c:v', 'libx264', '-threads', '1', str(path)], check=True, capture_output=True)
    return path


def live_record(media, tmp_path, payload, number=1, corrupt=False):
    """Finalize a local recording through the actual decoder validation path."""
    record_id = media.store.create_record(payload['aircraft_id'], payload['session_id'], metadata=payload)
    partial = tmp_path / f'live-{number}.mkv'
    if corrupt:
        partial.write_bytes(b'not-a-video')
    else:
        video(partial, 'red' if number == 1 else 'blue')
    snapshot = RecordingFragment(payload['aircraft_id'], payload['session_id'], record_id, str(partial),
                                 time.time() - 5, time.time(), None, payload, {}, ('网络中断，有时间缺口',))
    media._validate_recording(snapshot)
    return record_id


def wait_delivery(media, state, timeout=15):
    """Advance the real delivery scheduler while asynchronous encoding finishes."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        media._finalize_uploaded_videos()
        result = media.delivery_status('uav002', 'session-one')
        if result['state'] == state:
            return result
        time.sleep(.03)
    raise AssertionError(result)


def close(media):
    """Wait for workers and close the isolated SQLite catalog."""
    media.close()
    media.store.close()


def test_inventory_clears_recovered_worker_warnings_independently(tmp_path):
    """A healthy monitor must clear its timeout without masking a pending upload error."""
    media = ground(tmp_path)

    def poll_once(worker):
        with patch.object(media.stop, 'wait', side_effect=[False, True]):
            worker()
        return media.inventory()['error']

    media._paths = Mock(side_effect=[TimeoutError('timed out'), {}, {}])
    media.store.ingest_pending = Mock(side_effect=[[{'state': 'error', 'error': 'missing file'}], []])
    media.store.process_pending = Mock(side_effect=[OSError('photo failed'), []])
    media._publish_remote = Mock(side_effect=[OSError('FTP failed'), None])
    try:
        assert poll_once(media._stream_loop) == 'timed out'
        assert poll_once(media._stream_loop) == ''
        assert poll_once(media._ingest_loop) == 'missing file'
        assert poll_once(media._stream_loop) == 'missing file'
        assert poll_once(media._ingest_loop) == ''
        assert poll_once(media._photo_loop) == 'photo failed'
        warnings = poll_once(media._remote_ftp_loop)
        assert 'photo failed' in warnings and 'FTP failed' in warnings
        assert poll_once(media._remote_ftp_loop) == 'photo failed'
        assert poll_once(media._photo_loop) == ''
    finally:
        close(media)


@pytest.mark.integration
def test_incomplete_live_video_finishes_without_original_upload(tmp_path):
    """A playable local file with missing time is immediately selected and survives restart."""
    media = ground(tmp_path)
    payload = notice()
    try:
        media.session(payload)
        selected = live_record(media, tmp_path, payload)
        result = wait_delivery(media, 'ready')
        assert result['record_id'] == selected
        assert media.store.get(selected)['state'] == 'incomplete'
        assert not any(r['variant'] == 'rebuilt' for r in media.store.records())
    finally:
        close(media)
    media = ground(tmp_path)
    try:
        assert media.delivery_status('uav002', 'session-one')['state'] == 'ready'
    finally:
        close(media)


@pytest.mark.integration
@pytest.mark.parametrize('outcome', ['publish', 'cancel', 'abort'])
def test_cross_device_copy_allows_notices_and_rechecks_delivery(tmp_path, outcome):
    """Other aircraft and late bindings must not wait for a large private copy."""
    other = Path('/dev/shm')
    if not other.is_dir() or other.stat().st_dev == tmp_path.stat().st_dev:
        pytest.skip('Requires a separate temporary filesystem')
    media = ground(tmp_path)
    owner = dict(notice(mission=0, action='start'), source_id='onboard-flight')
    entered, release = threading.Event(), threading.Event()
    copy = shutil.copyfileobj

    def blocked_copy(reader, writer):
        entered.set()
        assert release.wait(5)
        copy(reader, writer)
        if outcome == 'abort':
            raise OSError('copy interrupted')

    try:
        media.session(owner)
        record_id = media.store.create_record('uav002', 'session-one', metadata=owner)
        with tempfile.TemporaryDirectory(dir=other) as directory, ThreadPoolExecutor(max_workers=2) as pool:
            source = Path(directory) / 'validated.mkv'
            source.write_bytes(b'validated')
            with (patch.object(shutil, 'copyfileobj', side_effect=blocked_copy) as copying,
                  patch.object(media.store, 'register_processed', wraps=media.store.register_processed) as publish):
                identity = owner['aircraft_id'], owner['session_id']
                pending = pool.submit(media._publish_recording, source, record_id, identity, dict(owner))
                try:
                    assert entered.wait(2)
                    pool.submit(media.session, dict(owner, aircraft_id='uav003')).result(timeout=2)
                    if outcome == 'cancel':
                        pool.submit(media.fail_delivery, dict(owner, error='cancelled')).result(timeout=2)
                    else:
                        pool.submit(media.session, notice(mission=9, action='update')).result(timeout=2)
                finally:
                    release.set()
                if outcome == 'abort':
                    with pytest.raises(OSError, match='copy interrupted'):
                        pending.result(timeout=2)
                else:
                    assert pending.result(timeout=2) == (outcome == 'publish')
            copying.assert_called_once()
            record = media.store.get(record_id)
            if outcome == 'publish':
                publish.assert_called_once()
                assert record['metadata']['mission_sequence'] == 9
                assert record['metadata']['source_id'] == 'delivery-gui'
                assert Path(record['path']).read_bytes() == b'validated' and not source.exists()
            else:
                publish.assert_not_called()
                assert not record['path'] and source.read_bytes() == b'validated'
            assert not list((media.root / 'staging').iterdir())
    finally:
        close(media)


@pytest.mark.integration
@pytest.mark.parametrize('binding', [{}, {'lease_generation': 42}])
def test_rebinding_during_decode_survives_publication(tmp_path, binding):
    """A recording snapshot may predate a valid mission notice received during decoding."""
    media = ground(tmp_path)
    unbound = dict(notice(mission=0), source_id='onboard-flight')
    run = media._run_media_job

    def update_during_decode(command, record_id, timeout):
        if command[0] == 'ffmpeg':
            update = dict(notice(mission=9, action='update'), **binding)
            if binding:  # Real aircraft carry the exact recording start through every update.
                update['started_at'] = unbound['started_at']
            media.session(update)
            assert media.store.get(record_id)['metadata']['mission_sequence'] == 9
        return run(command, record_id, timeout)

    try:
        media.session(unbound)
        with patch.object(media, '_run_media_job', side_effect=update_during_decode):
            record_id = live_record(media, tmp_path, unbound)
        assert wait_delivery(media, 'ready')['record_id'] == record_id
        record = media.store.get(record_id)
        assert record['metadata']['mission_sequence'] == 9
        assert record['metadata']['source_id'] == 'delivery-gui'
        assert record['metadata']['duration'] > 0 and record['state'] == 'incomplete'
        inventory = media.inventory()
        published = next(item for item in inventory['records'] if item['id'] == record_id)
        for value in (record['metadata'], published, inventory['deliveries'][0]):
            assert value.get('lease_generation', 0) == binding.get('lease_generation', 0)
    finally:
        close(media)


@pytest.mark.integration
@pytest.mark.parametrize('variant', ['assembled', 'rebuilt'])
def test_late_binding_survives_final_video_processing(tmp_path, variant):
    """Inject identity only after the final combined or rebuilt file is being checked."""
    media = ground(tmp_path)
    unbound = dict(notice(mission=0), source_id='onboard-flight')
    run = media._run_media_job

    def bind(command, record_id, timeout):
        if command[0] == 'ffmpeg' and 'null' in command:
            media.session(notice(mission=9, action='update'))
            assert media.store.get(record_id)['metadata']['mission_sequence'] == 9
        return run(command, record_id, timeout)

    try:
        media.session(unbound)
        if variant == 'assembled':
            live_record(media, tmp_path, unbound, 1)
            live_record(media, tmp_path, unbound, 2)
        else:
            wait_delivery(media, 'fallback')
            queue = LocalQueue(tmp_path / 'cache', 'uav002', 'local', str(media.root), 3600, 0)
            try:
                queue.enqueue(video(tmp_path / 'original.mp4'), 'video', 'session-one', unbound)
                queue.tick()
                media.store.ingest_pending()
            finally:
                queue.close()
        with patch.object(media, '_run_media_job', side_effect=bind):
            result = wait_delivery(media, 'ready')
        record = media.store.get(result['record_id'])
        assert result['mission_sequence'] == 9
        assert record['metadata']['mission_sequence'] == 9
        assert record['metadata']['source_id'] == 'delivery-gui'
        if variant == 'assembled':
            assert record['metadata']['assembled'] and record['state'] == 'incomplete'
        else:
            assert record['variant'] == 'rebuilt' and record['state'] == 'ready'
    finally:
        close(media)


@pytest.mark.parametrize('assembled', ['ready', 'error', 'missing'])
def test_wait_for_merge_then_choose_assembly_or_longest_playable_fragment(tmp_path, assembled):
    """A previous assembly attempt blocks another merge even when its file disappeared."""
    media = ground(tmp_path)
    try:
        media.session(notice())
        ids = []
        for index, duration in enumerate((5, 8, 8, 2)):
            path = tmp_path / f'fragment-{index}.mkv'
            path.write_bytes(b'playable')
            metadata = dict(duration=duration, assembled=index == 3)
            ids.append(media.store.register_processed(path, 'uav002', 'session-one', metadata))
        merged = ids[-1]
        media.store.update(merged, state='processing')
        media._assemble_recordings = Mock()
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'session-one')['state'] == 'waiting'
        media.store.update(merged, state='error' if assembled == 'error' else 'incomplete')
        if assembled == 'missing':
            Path(media.store.get(merged)['path']).unlink()
        media._finalize_uploaded_videos()
        result = media.delivery_status('uav002', 'session-one')
        assert result['record_id'] == (merged if assembled == 'ready' else ids[1])
        media._assemble_recordings.assert_not_called()
    finally:
        close(media)


@pytest.mark.parametrize('case', ['ready', 'processing', 'error', 'original', 'unavailable'])
def test_fallback_is_saved_before_choosing_rebuild_or_manual_action(tmp_path, case):
    """Preserve observable order, including the last ready rebuild and first upload failure."""
    media = ground(tmp_path)
    owner = 'uav002', 'session-one'
    events = []
    save = media._save_sessions
    public_url = media.store.public_url

    def persist():
        save()
        events.append(json.loads((media.root / 'sessions.json').read_text())['/'.join(owner)]['delivery']['state'])

    def inspect(record):
        events.append(record['id'])
        return public_url(record)

    try:
        media.session(dict(notice(), upload_records=[
            dict(kind='video', session_id=owner[1], state='failed', error='first error'),
            dict(kind='video', session_id=owner[1], state='needs_attention', error='last error')]))
        for index in range(2):
            original = media.store.create_record(*owner, variant='original')
            path = media.root / 'internal' / f'{index}.mp4'
            if case != 'unavailable':
                path.write_bytes(b'original')
            media.store.update(original, state='original_ready', original_path=str(path))
        ready = []
        if case == 'ready':
            for index in range(2):
                path = tmp_path / f'rebuilt-{index}.mp4'
                path.write_bytes(b'playable')
                ready.append(media.store.register_processed(path, *owner, metadata=dict(variant='rebuilt')))
        if case in ('ready', 'processing', 'error'):
            rebuilt = media.store.create_record(*owner, variant='rebuilt')
            media.store.update(rebuilt, state='error' if case == 'error' else 'processing', error='broken')
        media._save_sessions = persist
        media.store.public_url = inspect
        media.rebuild = Mock()
        media._finalize_uploaded_videos()
        result = media.delivery_status(*owner)
        if case == 'ready':
            assert events == ['fallback', *ready, 'ready'] and result['record_id'] == ready[-1]
        elif case in ('processing', 'original'):
            assert events == ['fallback'] and result['state'] == 'fallback'
        else:
            assert events == ['fallback', 'failed']
            assert result['error'] == ('broken' if case == 'error' else 'first error')
        if case == 'original':
            media.rebuild.assert_called_once_with(original)
        else:
            media.rebuild.assert_not_called()
    finally:
        close(media)


@pytest.mark.integration
def test_multiple_live_fragments_are_joined_without_original(tmp_path):
    """Keep every playable fragment in one public file without hiding the interruption."""
    media = ground(tmp_path)
    payload = notice()
    try:
        media.session(payload)
        live_record(media, tmp_path, payload, 1)
        live_record(media, tmp_path, payload, 2)
        result = wait_delivery(media, 'ready')
        row = media.store.get(result['record_id'])
        assert row['variant'] == 'experiment' and row['state'] == 'incomplete'
        assert row['metadata']['assembled']
        probe = subprocess.run(['ffprobe', '-v', 'error', '-count_frames', '-select_streams', 'v:0',
                                '-show_entries', 'stream=nb_read_frames', '-of', 'json', row['path']],
                               check=True, capture_output=True, text=True)
        assert int(json.loads(probe.stdout)['streams'][0]['nb_read_frames']) == 24
    finally:
        close(media)


@pytest.mark.integration
def test_corrupt_live_requests_original_and_builds_real_playable_fallback(tmp_path):
    """Only a failed local decode opens the held original upload, then correct it once."""
    media = ground(tmp_path)
    queue = LocalQueue(tmp_path / 'cache', 'uav002', 'local', str(media.root), 3600, 0)
    payload = notice()
    try:
        media.session(payload)
        bad = live_record(media, tmp_path, payload, corrupt=True)
        assert media.store.get(bad)['state'] == 'error'
        source = video(tmp_path / 'original.mp4')
        record_id = queue.enqueue(source, 'video', 'session-one', payload, held=True)
        queue.tick()
        assert queue.records()[0]['state'] == 'held'
        wait_delivery(media, 'fallback')
        queue.set_delivery('session-one', 'fallback')
        queue.tick()
        media.store.ingest_pending()
        result = wait_delivery(media, 'ready')
        delivered = media.store.get(result['record_id'])
        assert delivered['variant'] == 'rebuilt' and Path(delivered['path']).is_file()
        queue.set_delivery('session-one', result['state'])
        assert next(r for r in queue.records() if r['id'] == record_id)['state'] == 'retained'
    finally:
        queue.close()
        close(media)


@pytest.mark.parametrize('cause', ['manual', 'timeout'])
@pytest.mark.integration
def test_failure_stops_retry_and_processing_across_restart(tmp_path, cause):
    """Manual intervention or elapsed landing deadline freezes this round, not the next."""
    media = ground(tmp_path, timeout=1)
    payload = notice()
    try:
        if cause == 'timeout':
            media.session(dict(payload, landed_at=payload['landed_at'] - 2))
        else:
            media.session(dict(payload, upload_records=[
                dict(session_id='session-one', kind='video', state='needs_attention', error='Permission denied')]))
        wait_delivery(media, 'failed')
        assert ('uav002', 'session-one') in media.store.stopped_sessions
        restored = media.store.create_record('uav002', 'session-one', variant='original', metadata=payload)
        source = media.root / 'internal' / 'restored.mp4'
        source.write_bytes(b'late restored original')
        media.store.update(restored, state='original_ready', original_path=str(source))
        with pytest.raises(ValueError, match='终止'):
            media.rebuild(restored)
        media.session(notice(session='session-two', mission=18))
        assert media.delivery_status('uav002', 'session-two')['state'] == 'waiting'
    finally:
        close(media)
    media = ground(tmp_path)
    try:
        assert media.delivery_status('uav002', 'session-one')['state'] == 'failed'
        media.session(payload)
        assert not media.sessions
        assert ('uav002', 'session-one') in media.store.stopped_sessions
    finally:
        close(media)


@pytest.mark.integration
def test_delayed_video_processing_cannot_release_another_grants_original(tmp_path):
    """The new notice can arrive before an older decode, history batch or upload finishes."""
    media = ground(tmp_path)
    try:
        current = dict(notice(), lease_generation=42)
        older = dict(notice(), lease_generation=41)
        media.session(dict(current, upload_records=[dict(
            id='old', session_id='session-one', kind='video', state='failed', metadata=older,
        )]))
        record = live_record(media, tmp_path, older)
        assert media.store.get(record)['metadata']['lease_generation'] == 41
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'session-one')['state'] == 'fallback'
        selected = live_record(media, tmp_path, current, number=2)
        assert wait_delivery(media, 'ready')['record_id'] == selected
    finally:
        close(media)


@pytest.mark.integration
@pytest.mark.parametrize('closed', [False, True])
def test_same_session_name_cannot_rebind_an_older_unbound_recording(tmp_path, closed):
    """A real start notice comes before the task and cannot authenticate an older file."""
    media = ground(tmp_path)
    current = dict(aircraft_id='uav002', session_id='session-one', action='start',
                   mission_sequence=0, source_id='onboard-flight', started_at=time.time())
    older = dict(current, started_at=current['started_at'] - 80)
    try:
        if closed:
            media.session(dict(older, action='end'))
        record = live_record(media, tmp_path, older)
    finally:
        close(media)
    media = ground(tmp_path)
    try:
        media.session(current)
        media.session(dict(current, source_id='delivery-gui', mission_sequence=8, lease_generation=42, action='end'))
        media._finalize_uploaded_videos()
        assert not media.store.get(record)['metadata'].get('lease_generation')
        decision = media.delivery_status('uav002', 'session-one')
        assert decision.get('lease_generation') != 42 or decision['state'] != 'ready'
    finally:
        close(media)


@pytest.mark.parametrize('previous', [{}, {'lease_generation': 41}])
def test_catalog_without_closed_session_cannot_lend_older_video_to_new_grant(tmp_path, previous):
    """A recording can survive a receiver restart before the terminal catalog is written."""
    media = ground(tmp_path)
    historical = dict(notice(), **previous)
    try:
        record = media.store.create_record('uav002', 'session-one', metadata=historical)
    finally:
        close(media)
    media = ground(tmp_path)
    try:
        media.session(dict(notice(action='start'), lease_generation=42))
        assert media.store.get(record)['metadata'] == historical
        assert 'uav002' not in media.sessions
        assert media.delivery_status('uav002', 'session-one').get('lease_generation', 0) != 42
    finally:
        close(media)


@pytest.mark.integration
def test_delayed_original_does_not_redirect_rebuild_or_block_end(tmp_path):
    """A local operator cannot rebuild a different grant's source into this recording."""
    media = ground(tmp_path)
    queue = LocalQueue(tmp_path / 'cache', 'uav002', 'local', str(media.root), 3600, 0)
    current = dict(aircraft_id='uav002', session_id='now', started_at=time.time(),
                   source_id='station', mission_sequence=8, lease_generation=42, action='start')
    older = dict(current, started_at=current['started_at'] - 80, lease_generation=41)
    try:
        media.session(current)
        active = media.store.create_record('uav002', 'now', metadata=current)
        original = queue.enqueue(video(tmp_path / 'original.mp4'), 'video', 'now', older)
        queue.tick()
        media.store.ingest_pending()
        row = next(r for r in media.inventory()['records'] if r['id'] == active)
        assert not row.get('original_id')
        with pytest.raises(ValueError, match='原片'):
            media.rebuild(active)
        with pytest.raises(ValueError, match='原片'):
            media.rebuild(original)
        media.session(dict(current, action='end', ended_at=time.time(), landed_at=time.time()))
        assert 'uav002' not in media.sessions
        assert media.delivery_status('uav002', 'now')['landed_at']
    finally:
        queue.close()
        close(media)


def test_delayed_worker_failure_cannot_stop_another_grant(tmp_path):
    """Late disk and decode failures remain visible on the affected record alone."""
    media = ground(tmp_path)
    current = dict(aircraft_id='uav002', session_id='now', started_at=time.time(),
                   source_id='station', mission_sequence=8, lease_generation=42, action='start')
    older = dict(current, started_at=current['started_at'] - 80, lease_generation=41)
    try:
        media.session(current)
        record = media.store.create_record('uav002', 'now', metadata=older)
        snapshot = RecordingFragment('uav002', 'now', record, str(tmp_path / 'old.mkv'),
                                     1, 2, None, older, {}, ())
        with patch.object(media, '_run_media_job', side_effect=PermissionError(13, 'denied')):
            media._validate_recording(snapshot)
        assert media.store.get(record)['state'] == 'error'
        assert 'uav002' in media.sessions
        assert media.delivery_status('uav002', 'now')['state'] == 'waiting'
    finally:
        close(media)


def test_unbound_old_end_cannot_close_a_new_recording_of_the_same_name(tmp_path):
    """A stale end can predate mission binding and reach the server after a restart."""
    media = ground(tmp_path)
    try:
        current = dict(aircraft_id='uav002', session_id='now', started_at=time.time(),
                       source_id='station', mission_sequence=8, lease_generation=42, action='start')
        media.session(current)
        media.session(dict(aircraft_id='uav002', session_id='now', started_at=current['started_at'] - 80,
                           source_id='onboard-flight', mission_sequence=0, action='end'))
        assert 'uav002' in media.sessions
        assert media.delivery_status('uav002', 'now')['ended_at'] is None
        media.session(dict(current, action='end'))
        assert 'uav002' not in media.sessions
    finally:
        close(media)


def test_late_failure_cannot_stop_or_claim_a_different_grant(tmp_path):
    """Restart with two earlier failures and then receive a third owner's same ticket."""
    media = ground(tmp_path)
    failure = dict(source_id='delivery-gui', mission_sequence=8, error='legacy')
    try:
        media.fail_delivery(failure)
        media.fail_delivery(dict(failure, lease_generation=41, error='previous'))
    finally:
        close(media)
    media = ground(tmp_path)
    current = dict(notice('new', action='start'), lease_generation=42)
    try:
        media.session(current)
        media.session(dict(notice('new', mission=0, action='start'), source_id='onboard-flight'))
        media.session(dict(notice('new'), lease_generation=41))
        media.session(notice('new'))
        assert media.sessions['uav002'].metadata['mission_sequence'] == 8
        assert media.delivery_status('uav002', 'new')['lease_generation'] == 42
        with pytest.raises(ValueError, match='任务'):
            media.fail_delivery(dict(failure, aircraft_id='uav002', session_id='new', lease_generation=41))
        with pytest.raises(ValueError, match='任务'):
            media.fail_delivery(dict(action='fail', aircraft_id='uav002', session_id='new', error='old client'))
        media.session(dict(notice('old'), lease_generation=41))
        media.session(notice('archive'))
        assert media.delivery_status('uav002', 'old')['error'] == 'previous'
        assert media.delivery_status('uav002', 'archive')['error'] == 'legacy'
        assert ('uav002', 'new') not in media.store.stopped_sessions
        media.fail_delivery(dict(failure, lease_generation=42, error='current'))
        assert media.delivery_status('uav002', 'new')['error'] == 'current'
    finally:
        close(media)


def test_failure_before_any_notice_stops_late_session(tmp_path):
    """A GUI timeout without a media directory remains terminal when the aircraft reconnects."""
    media = ground(tmp_path)
    try:
        media.fail_delivery(dict(source_id='delivery-gui', mission_sequence=8, error='落地超时'))
        media.session(notice())
        assert media.delivery_status('uav002', 'session-one')['state'] == 'failed'
        assert ('uav002', 'session-one') in media.store.stopped_sessions
        assert not media.sessions
        assert not media.store.records()
    finally:
        close(media)


def test_failed_latest_notice_still_updates_other_session_availability(tmp_path):
    """A closed latest session must still relay loss of an older original to the receiver."""
    media = ground(tmp_path)
    try:
        media.session(notice())
        media.session(notice(session='session-two', mission=18))
        media.fail_delivery(dict(source_id='delivery-gui', mission_sequence=18, error='人工结束'))
        media.session(dict(notice(session='session-two', mission=18), upload_records=[
            dict(session_id='session-one', kind='video', state='cache_deleted', cache_state='deleted')]))
        assert wait_delivery(media, 'failed')['error'] == '两端均无可用原片，也无可播放地面录像'
    finally:
        close(media)


@pytest.mark.integration
def test_failed_delivery_terminates_running_processing_job(tmp_path):
    """A final decision interrupts an actual worker process rather than merely hiding its result."""
    media = ground(tmp_path)
    errors = []
    worker = None
    try:
        media.session(notice())
        record = media.store.create_record('uav002', 'session-one', variant='rebuilt')

        def run():
            """Exercise the same process ownership used for decoding and fallback encoding."""
            try:
                media._run_media_job([sys.executable, '-c', 'import time; time.sleep(60)'], record, 60)
            except RuntimeError as exc:
                errors.append(str(exc))

        worker = threading.Thread(target=run)
        worker.start()
        deadline = time.monotonic() + 3
        while record not in dict(media._archive.running()) and time.monotonic() < deadline:
            time.sleep(.01)
        assert record in dict(media._archive.running())
        media.fail_delivery(dict(source_id='delivery-gui', mission_sequence=8, error='等待超时'))
        worker.join(timeout=3)
        assert not worker.is_alive() and errors and not media._archive.running()
        assert media.store.get(record)['state'] == 'error'
    finally:
        if worker and worker.is_alive():
            media.fail_delivery(dict(source_id='delivery-gui', mission_sequence=8, error='测试清理'))
            worker.join(timeout=3)
        close(media)


def test_recording_stop_does_not_start_landing_timeout(tmp_path):
    """A mid-flight stream stop can request fallback but cannot expire before landing."""
    media = ground(tmp_path, timeout=1)
    payload = notice()
    payload.pop('landed_at')
    try:
        with patch('video_service.ground_media.time', wraps=time) as clock:
            ended_at = clock.time.return_value = time.time() - 60
            media.session(payload)
        assert media.delivery_status('uav002', 'session-one')['ended_at'] == ended_at
        assert wait_delivery(media, 'fallback')['state'] == 'fallback'
        # A durable landing event may arrive after the camera session was already closed.
        media.session({**payload, 'action': 'start', 'landed_at': time.time() - 2})
        assert wait_delivery(media, 'failed')['state'] == 'failed'
    finally:
        close(media)
