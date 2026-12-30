"""Check media history and session notices over isolated loopback HTTP."""

from contextlib import closing, contextmanager
from datetime import datetime
from http.server import ThreadingHTTPServer
import json
import sqlite3
import threading
import time
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from tests.video.support import calibration_file, replace_upload
from video_service.ground_media import GroundMedia, MediaHandler
from video_service.media_store import file_hash
from video_service.media_transfer import UploadQueue
from video_service.onboard_media import OnboardMedia


@contextmanager
def receiver(tmp_path):
    """Run the real control handler without any media processes or external services."""
    media = GroundMedia(dict(root=str(tmp_path / 'ground'), public_host='127.0.0.1',
                             intrinsics=str(calibration_file(tmp_path))))
    with closing(media.store), closing(media), ThreadingHTTPServer(('127.0.0.1', 0), MediaHandler) as server:
        server.media = media
        worker = threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        worker.start()
        try:
            yield media, f'http://127.0.0.1:{server.server_port}'
        finally:
            server.shutdown()
            worker.join(timeout=3)


def post(url, data, endpoint='session', *, batches=True):
    """The optional history token must not change old JSON responses."""
    headers = {'Content-Type': 'application/json'}
    if batches and endpoint == 'session' and 'upload_records' not in data:
        headers['X-Media-Upload-Batches'] = '1'
    request = Request(f'{url}/api/{endpoint}', json.dumps(data).encode(), headers)
    with urlopen(request, timeout=3) as response:
        assert json.load(response) == {'ok': True}
        return response.headers.get('X-Media-Upload-Token')


def upload(key, **values):
    """Use the aircraft summary format, including the original recording identity."""
    return dict(dict(id=key, session_id='old', aircraft_id='uav002', kind='image', metadata={},
                     state='queued', cache_state='retained', created_at=1, error=''), **values)


def batch(url, token, *rows):
    """Send a fragment separately so replays cannot reopen or close any recording."""
    post(url, dict(aircraft_id='uav002', token=token, upload_records=list(rows)), 'uploads')


@pytest.mark.integration
def test_legacy_history_stays_out_of_recordings_and_replaces_the_previous_snapshot(tmp_path):
    """A complete old-format snapshot is still authoritative and has one owner."""
    notice = dict(aircraft_id='uav002', session_id='current', source_id='gui', mission_sequence=12,
                  action='start', upload_records=[upload('first')])
    with receiver(tmp_path) as (media, url):
        assert not post(url, notice)
        metadata = media.sessions['uav002'].metadata
        assert 'upload_records' not in metadata and metadata['mission_sequence'] == 12
        assert [row['id'] for row in media.inventory()['records']] == ['first']
        assert not post(url, dict(notice, action='end', upload_records=[upload('second')]))
        recording, = media.store.records()
        assert 'upload_records' not in recording['metadata']
        assert recording['metadata']['source_id'] == 'gui'
        assert {row['id'] for row in media.inventory()['records']} == {recording['id'], 'second'}


@pytest.mark.integration
def test_partial_and_repeated_batches_merge_by_id_without_rolling_back_newer_reports(tmp_path):
    """Missing batches preserve known records, including across a fresh snapshot."""
    notice = dict(aircraft_id='uav002', session_id='current', action='update')
    with receiver(tmp_path) as (media, url):
        post(url, dict(notice, upload_records=[upload('prior')]))
        first = post(url, notice)
        assert first
        batch(url, first, upload('second'))
        assert not post(url, notice, batches=False)  # Foreground capture between fragments.
        batch(url, first, upload('second'))
        batch(url, first, upload('first'))
        second = post(url, notice)
        assert second and second != first
        batch(url, second, upload('first', state='cache_deleted', cache_state='deleted'))
        for token, rows in [(first, [upload('first')]),
                            (second, [upload('bad'), upload('foreign', aircraft_id='uav003')])]:
            with pytest.raises(HTTPError) as rejected:
                batch(url, token, *rows)
            assert rejected.value.code == 400
        records = media.inventory()['records']
        assert len(records) == 3
        assert {row['id']: row['cache_state'] for row in records} == {
            'prior': 'retained', 'first': 'deleted', 'second': 'retained'}
        assert media.sessions['uav002'].metadata == notice
        post(url, dict(notice, upload_records=[]))
        with pytest.raises(HTTPError) as rejected:
            batch(url, second, upload('other'))
        assert rejected.value.code == 400
        assert not media.inventory()['records']


@pytest.mark.integration
def test_restart_and_failed_latest_session_still_receive_an_older_missing_original(tmp_path):
    """A restarted receiver must accept fresh history even for an already failed notice."""
    old = dict(aircraft_id='uav002', session_id='old', action='end')
    latest = dict(old, session_id='latest')
    loss = upload('original', kind='video', state='cache_deleted', cache_state='deleted')
    with receiver(tmp_path) as (media, url):
        post(url, old)
        media.fail_delivery(dict(latest, error='latest failed'))
        token = post(url, latest)
        assert token
        batch(url, token, upload('original', kind='video'))
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'old')['state'] == 'fallback'

    with receiver(tmp_path) as (media, url):
        with pytest.raises(HTTPError) as rejected:
            batch(url, token, loss)
        assert rejected.value.code == 400
        fresh = post(url, latest)
        assert fresh and fresh != token
        batch(url, fresh, loss)
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'old')['error'] == '两端均无可用原片，也无可播放地面录像'
        assert media.delivery_status('uav002', 'latest')['error'] == 'latest failed'
        assert not media.sessions


@pytest.mark.integration
def test_each_aircraft_keeps_its_own_token_and_rejects_an_invalid_fragment_atomically(tmp_path):
    """A foreign token or malformed update must not poison shared inventory or delivery."""
    with receiver(tmp_path) as (media, url):
        token = post(url, dict(aircraft_id='uav002', session_id='current'))
        other = post(url, dict(aircraft_id='uav003', session_id='current'))
        assert token and other and token != other
        batch(url, token, upload('original', kind='video'))
        for invalid_token, row in [(other, upload('foreign')),
                                   (token, upload('original', session_id='another', kind='video')),
                                   (token, upload('bad', state=['malformed']))]:
            with pytest.raises(HTTPError) as rejected:
                batch(url, invalid_token, upload('uncommitted'), row)
            assert rejected.value.code == 400
        record, = media.inventory()['records']
        assert (record['id'], record['session_id']) == ('original', 'old')
        assert set(media.sessions) == {'uav002', 'uav003'}


@contextmanager
def sender(tmp_path, url, aircraft='uav002'):
    """Use the real SQLite queue and notices with camera, SSH and timers disabled."""
    camera = Mock()
    camera.status.return_value = {'state': 'stopped'}
    settings = dict(cache_directory=str(tmp_path / 'air'), ground_api=url,
                    upload_target='unused', upload_root='/offline')
    with patch.object(UploadQueue, 'start'), patch.object(OnboardMedia, '_loop', lambda self: None):
        service = OnboardMedia(camera, settings, aircraft)
        service._thread.join(timeout=3)
    with closing(service):
        yield service


@pytest.mark.integration
def test_same_recording_advances_ticket_only_within_the_original_grant(tmp_path):
    """A replacement waypoint task keeps the same recording. Old notices cannot roll it back."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        assert service.begin('onboard-flight')
        session = service.session['session_id']
        assert service.update_mission('station', 1, 41, stamp_ns=time.time_ns())
        service._notify('update')
        earlier = dict(service.session, aircraft_id='uav002')
        assert service.update_mission('station', 2, 41, stamp_ns=time.time_ns())
        service._notify('update')
        assert media.delivery_status('uav002', session)['mission_sequence'] == 2
        post(url, earlier)
        assert not service.update_mission('station', 1, 41, stamp_ns=time.time_ns())
        source = tmp_path / 'new.mp4'
        source.write_bytes(b'new recording')
        service.controller.status.return_value = dict(state='stopped', last_recording_file=str(source))
        service.finish()
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', session)['state'] == 'fallback'
        service._poll_delivery()
        video, = [row for row in service.queue.records() if row['kind'] == 'video']
        assert video['metadata']['mission_sequence'] == 2 and video['state'] == 'queued'


@pytest.mark.integration
def test_generation_aware_http_failure_cannot_fall_back_to_legacy_action(tmp_path):
    """An old receiver ignores extra JSON fields. Use an action it cannot mistake for fail."""
    from ground_station_core.ground_media_reader import GroundMediaReader

    with receiver(tmp_path) as (media, url):
        reader = GroundMediaReader(lambda *_: None, config_path=tmp_path / 'settings.json')
        identity = dict(aircraft_id='uav002', session_id='now', source_id='station',
                        mission_sequence=1, lease_generation=42)
        post(url, identity)
        reader.fail_delivery(dict(identity, error='current'))
        pending, = reader._pending_failures.values()
        assert pending['action'] == 'fail_mission'

        def legacy(handler):
            payload = json.loads(handler.rfile.read(int(handler.headers['Content-Length'])))
            if payload.get('action') != 'fail':
                return handler._json({'error': 'Unsupported delivery action'}, 400)
            handler._json(handler.server.media.fail_delivery(payload))

        with patch.object(MediaHandler, 'do_POST', legacy):
            assert reader._flush_failures(url)
        assert list(reader._pending_failures.values()) == [pending]
        with pytest.raises(HTTPError) as rejected:
            post(url, dict(identity, action='fail', error='old action'), 'delivery')
        assert rejected.value.code == 400
        assert media.delivery_status('uav002', 'now')['state'] == 'waiting'
        assert not reader._flush_failures(url)
        assert not reader._pending_failures
        assert media.delivery_status('uav002', 'now')['error'] == 'current'


@pytest.mark.integration
@pytest.mark.parametrize('stale', [{}, {'lease_generation': 41}, {'lease_generation': 42, 'mission_sequence': 2}])
def test_unrelated_http_decision_never_releases_the_new_original(tmp_path, stale):
    """The session path alone cannot authorize deleting a newer task's original file."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        source = tmp_path / 'new.mp4'
        source.write_bytes(b'new recording')
        task = dict(source_id='station', mission_sequence=1, lease_generation=42)
        service.queue.enqueue(source, 'video', 'now', task, held=True)
        service.queue.retain_seconds = 0
        with patch.object(media, 'delivery_status', return_value={
                'source_id': 'station', 'mission_sequence': 1, 'state': 'ready', **stale}):
            service._poll_delivery()
        service.queue._cleanup()
        assert source.exists() and service.queue.records()[0]['state'] == 'held'
        assert '任务' in service.error
        with pytest.raises(ValueError, match='任务'):
            service.queue.set_delivery('now', 'ready')
        with patch.object(media, 'delivery_status', return_value=dict(task, state='ready')):
            service._poll_delivery()
        assert service.queue.records()[0]['state'] == 'retained'


def sync_history(service, send=urlopen):
    """Run one periodic notification and several worker ticks without sleeping."""
    ticks = iter([False] * 5 + [True])
    with patch.object(service._shutdown, 'wait', side_effect=lambda _: service._shutdown.is_set() or next(ticks)), \
            patch('video_service.onboard_media.time', wraps=time) as clock, \
            patch('video_service.onboard_media.urlopen', side_effect=send) as requests:
        clock.monotonic.return_value = 100
        service._loop()
    return [call.args[0] for call in requests.call_args_list]


def seed_history(queue):
    """Reproduce the oversized photo history with real summary fields and UTF-8 text."""
    for number in range(4096):
        queue._insert(upload(f'{number:032x}', state='cache_deleted', created_at=number,
                             size=1000, sha256='f' * 64, metadata={'photo_no': f'拍照"{number}\n'},
                             path='', acknowledged_at=number + 1))


@pytest.mark.integration
def test_oversized_history_uses_bounded_posts_and_survives_an_interrupted_snapshot(tmp_path):
    """A partial transfer preserves received IDs and a fresh retry fills every gap."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        seed_history(service.queue)
        expected = service.queue.summary()
        assert len(json.dumps(expected).encode()) > 1024 * 1024
        with patch('video_service.onboard_media.urlopen', wraps=urlopen) as immediate:
            service.begin('gui')
            assert immediate.call_count == 1
        session = service.session['session_id']
        assert media.sessions['uav002'].session_id == session

        def disconnect(request, **options):
            if request.selector == '/api/uploads' and media.inventory()['records']:
                raise OSError('link interrupted')
            return urlopen(request, **options)

        sync_history(service, disconnect)
        assert 'link interrupted' in service.error
        assert 0 < len(media.inventory()['records']) < len(expected)
        warnings = []

        def retry(request, **options):
            if request.selector == '/api/uploads':
                warnings.append(service.error)
            return urlopen(request, **options)

        requests = sync_history(service, retry)
        assert warnings and all('link interrupted' in warning for warning in warnings)
        assert not service.error
        assert all(len(request.data) <= 1024 * 1024 for request in requests)
        assert sum(request.selector == '/api/uploads' for request in requests) >= 2
        records = media.inventory()['records']
        assert len(records) == len(expected)
        assert {row['id']: row['metadata'] for row in records} == {
            row['id']: row['metadata'] for row in expected}
        assert all(row['cache_state'] == 'deleted' for row in records)
        assert media.sessions['uav002'].session_id == session


@pytest.mark.integration
def test_single_oversize_record_does_not_hide_later_original_loss(tmp_path):
    """Reject one unrepresentable row visibly, preserving it locally and reporting later IDs."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        post(url, dict(aircraft_id='uav002', session_id='old', action='end'))
        service.begin('gui')
        service.queue._insert(upload('huge', state='cache_deleted', metadata={'text': '图' * 400000}))
        service.queue._insert(upload('later', kind='video', state='cache_deleted', created_at=2))
        requests = sync_history(service)
        assert all(len(request.data) <= 1024 * 1024 for request in requests)
        assert 'huge' in service.error
        assert len(service.queue.summary()[0]['metadata']['text']) == 400000
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'old')['state'] == 'failed'
        assert service.session['session_id'] == media.sessions['uav002'].session_id


@pytest.mark.integration
@pytest.mark.parametrize('event', ['cache_only', 'session_end', 'session_start', 'session_landed'])
def test_restart_recovers_only_a_real_session_and_keeps_known_ends_closed(tmp_path, event):
    """A late cache receipt has no lifecycle meaning, even after a worker restart."""
    with receiver(tmp_path) as (media, url):
        with sender(tmp_path, url) as service:
            if event != 'cache_only':
                metadata = dict(started_at=1)
                if event == 'session_end':
                    metadata['ended_at'] = 2
                if event == 'session_landed':
                    metadata['landed_at'] = 3
                service.queue.enqueue_event(event, 'real', metadata)
            if event != 'session_end':
                service.queue.enqueue_event('cache_deleted', 'archived', {'record_id': 'old-photo'})

        with sender(tmp_path, url) as service:
            requests = sync_history(service)
            assert not service.error
            if event == 'cache_only':
                assert not requests and not media.sessions
            elif event == 'session_end':
                assert not media.sessions and media.delivery_status('uav002', 'real')['ended_at']
            else:
                assert media.sessions['uav002'].session_id == 'real'
                if event == 'session_landed':
                    assert media.delivery_status('uav002', 'real')['landed_at'] == 3


@pytest.mark.integration
def test_restart_on_legacy_receiver_never_invents_a_session_from_archived_media(tmp_path):
    """Cache events are not sessions, and a replay of a known end must stay closed."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        seed_history(service.queue)
        service.queue.enqueue_event('session_end', 'finished', {'started_at': 1, 'ended_at': 2})
        service.queue.enqueue_event('cache_deleted', 'archived', {'record_id': 'old-photo'})

    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        # A legacy receiver ignores capability negotiation and treats each list as complete.
        with patch.object(media, 'notify_session', side_effect=lambda data, batches: media.session(data)):
            requests = sync_history(service)
        assert len(requests) == 1 and requests[0].selector == '/api/session'
        notice = json.loads(requests[0].data)
        assert notice['session_id'] == 'finished' and notice['action'] == 'end'
        assert 'upload_records' not in notice
        assert not media.sessions and media.delivery_status('uav002', 'finished')['ended_at']
        assert '分批' in service.error
        sync_history(service)
        assert not service.error and not media.sessions
        assert len(media.inventory()['records']) == 4097


@pytest.mark.integration
def test_shutdown_between_batches_drops_pending_bytes_without_replaying_the_old_session(tmp_path):
    """Only the periodic worker sends fragments and a stop prevents the next request."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        seed_history(service.queue)
        service.begin('before')
        before = service.session['session_id']

        def switch_after_first_batch(request, **options):
            response = urlopen(request, **options)
            if request.selector == '/api/uploads':
                service.finish()
                service.begin('next')
                service._shutdown.set()
            return response

        requests = sync_history(service, switch_after_first_batch)
        assert [request.selector for request in requests] == [
            '/api/session', '/api/uploads', '/api/session', '/api/session']
        assert media.delivery_status('uav002', before)['ended_at']
        assert media.sessions['uav002'].session_id == service.session['session_id'] != before
        assert 0 < len(media.inventory()['records']) < 4096


@pytest.mark.integration
def test_exact_one_mib_legacy_body_fits_then_one_more_byte_negotiates_batches(tmp_path):
    """Count the real escaped metadata and session envelope at the HTTP boundary."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        service.begin('gui')
        row = upload('padded', state='cache_deleted', metadata={'text': '图"\n'})
        service.queue._insert(row)
        initial, = sync_history(service)
        row['metadata']['text'] += 'x' * (1024 * 1024 - len(initial.data))
        replace_upload(service.queue, row)
        full, = sync_history(service)
        assert len(full.data) == 1024 * 1024 and full.selector == '/api/session'
        row['metadata']['text'] += 'x'
        replace_upload(service.queue, row)
        requests = sync_history(service)
        assert [r.selector for r in requests] == ['/api/session', '/api/uploads']
        assert all(len(r.data) <= 1024 * 1024 for r in requests)
        assert not service.error and media.inventory()['records'][0]['metadata'] == row['metadata']


@pytest.mark.integration
def test_previous_delivery_failure_cannot_hide_current_history_warnings(tmp_path, caplog):
    """Report a changed notice once, keep both causes visible and recover independently."""
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        service.queue.unavailable_video('previous')
        service.queue.set_delivery('previous', 'failed', '上一轮缺片')
        seed_history(service.queue)
        service.begin('current')
        caplog.clear()

        def legacy(data, batches):
            return media.session(data)

        with patch.object(media, 'notify_session', side_effect=legacy):
            for _ in range(3):
                sync_history(service)
                assert '分批' in service.error and service.error.count('上一轮缺片') == 1
        assert sum('分批' in message for message in caplog.messages) == 1

        service.queue._insert(upload('huge', state='cache_deleted', metadata={'text': '图' * 400000}))
        for _ in range(3):
            sync_history(service)
            assert 'huge' in service.error and '分批' not in service.error
            assert service.error.count('上一轮缺片') == 1
        assert sum('huge' in message for message in caplog.messages) == 1

        replace_upload(service.queue, upload('huge', state='cache_deleted'))
        sync_history(service)
        assert service.error == '上一轮缺片'
        with patch.object(media, 'notify_session', side_effect=legacy):
            sync_history(service)
        assert sum('分批' in message for message in caplog.messages) == 2
        assert '分批' in service.error and '上一轮缺片' in service.error


@pytest.mark.integration
@pytest.mark.parametrize('count', [1, 37])
def test_shared_cache_never_advertises_foreign_rows_or_blocks_local_video_loss(tmp_path, count):
    """Use the same SQLite cache across profiles, with both full and fragmented histories."""
    photo = tmp_path / 'simulation.jpg'
    photo.write_bytes(b'simulation photo')
    with closing(UploadQueue(tmp_path / 'air', 'simulation', 'unused', '/offline')) as previous:
        foreign_id = previous.enqueue(photo, 'image', 'sim-prev')
        foreign, = previous.records()

    with receiver(tmp_path) as (media, url), sender(tmp_path, url, 'uav001') as service:
        post(url, dict(aircraft_id='uav001', session_id='old', action='end'))
        service.begin('cur')
        session = service.session['session_id']
        for number in range(count):
            image = tmp_path / f'{number}.jpg'
            image.write_bytes(b'local photo')
            service.queue.enqueue(image, 'image', session, {'note': 'x' * 32768})
        legacy = upload('legacy', state='cache_deleted', session_id='older')
        legacy.pop('aircraft_id')
        service.queue._insert(legacy)
        service.queue.unavailable_video('old')
        requests = sync_history(service)
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav001', 'old')['state'] == 'failed'
        assert media.sessions['uav001'].session_id == session
        posts = [request for request in requests if isinstance(request, Request)]
        assert any(request.selector == '/api/uploads' for request in posts) == (count == 37)
        rows = [row for request in posts for row in json.loads(request.data).get('upload_records', [])]
        assert len(rows) == count + 2 and {row['aircraft_id'] for row in rows} == {'uav001'}
        assert 'legacy' in {row['id'] for row in rows}
        assert foreign_id not in {row['id'] for row in media.inventory()['records']}
        stored = {row['id']: row for row in service.queue.records()}
        assert stored[foreign_id] == foreign and stored['legacy'] == legacy
        assert photo.read_bytes() == b'simulation photo'


@pytest.mark.integration
def test_shared_cache_uses_local_session_and_skips_foreign_and_ambiguous_polls(tmp_path, caplog):
    """A decision keyed only by session must never release the wrong aircraft's original."""
    cache = tmp_path / 'air'
    with closing(UploadQueue(cache, 'uav001', 'unused', '/offline')) as current:
        current.enqueue_event('session_start', 'local', {'started_at': 5})
        current.unavailable_video('local-video')
        current.unavailable_video('shared')
    with closing(UploadQueue(cache, 'simulation', 'unused', '/offline')) as previous:
        previous.enqueue_event('session_end', 'sim-prev', {'ended_at': 3})
        previous.unavailable_video('sim-video')
        previous.unavailable_video('shared')

    with receiver(tmp_path) as (media, url), sender(tmp_path, url, 'uav001') as service:
        for session in ('local-video', 'sim-video', 'shared'):
            media.session(dict(aircraft_id='uav001', session_id=session, action='end'))
        media._finalize_uploaded_videos()
        requests = sync_history(service)
        polls = [request for request in requests if isinstance(request, str)]
        assert polls == [url + '/api/delivery?aircraft_id=uav001&session_id=local-video']
        states = {(record['aircraft_id'], record['session_id']): record['state']
                  for record in service.queue.records() if record['kind'] == 'video'}
        assert states == {('uav001', 'local-video'): 'queued', ('uav001', 'shared'): 'held',
                          ('simulation', 'sim-video'): 'held', ('simulation', 'shared'): 'held'}
        assert media.sessions['uav001'].session_id == 'local'
        assert '其他飞机' in service.error
        assert sum('其他飞机' in message for message in caplog.messages) == 1


@pytest.mark.integration
@pytest.mark.parametrize('event', ['session_start', 'session_end', 'session_landed'])
def test_unlabelled_lifecycle_never_creates_a_round_from_archive_metadata(tmp_path, event):
    """Legacy summaries remain compatible but cannot start, close or land an unknown flight."""
    photo = tmp_path / 'old.jpg'
    photo.write_bytes(b'old image')
    with closing(UploadQueue(tmp_path / 'air', 'simulation', 'unused', '/offline')) as previous:
        previous.enqueue_event(event, 'old', {'started_at': 1})
        key = previous.enqueue(photo, 'image', 'old')
        for row in previous.records():
            row.pop('aircraft_id')
            replace_upload(previous, row)

    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        assert service._last_session is None
        assert not sync_history(service) and not media.sessions
        assert '归属' in service.error
        service.begin('local')
        request, = sync_history(service)
        assert media.sessions['uav002'].session_id == service.session['session_id'] != 'old'
        summary, = json.loads(request.data)['upload_records']
        assert summary['id'] == key and summary['aircraft_id'] == 'uav002'
        assert 'aircraft_id' not in service.queue.records()[0]


@pytest.mark.integration
@pytest.mark.parametrize('witness', [False, True])
def test_restart_uses_latest_recoverable_session(tmp_path, witness):
    """A later unlabelled event needs same-session evidence and cannot erase earlier retries."""
    with closing(UploadQueue(tmp_path / 'air', 'uav002', 'unused', '/offline')) as previous:
        previous.enqueue_event('session_start', 'local', {'started_at': 1})
        previous.enqueue_event('session_start', 'later', {'started_at': 2})
        event = previous.records()[-1]
        event.pop('aircraft_id')
        replace_upload(previous, event)
        if witness:
            photo = tmp_path / 'later.jpg'
            photo.write_bytes(b'local image')
            previous.enqueue(photo, 'image', 'later')

    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        sync_history(service)
        expected = 'later' if witness else 'local'
        assert media.sessions['uav002'].session_id == expected
        assert {'local', 'later'} <= service._session_ids


@pytest.mark.parametrize('damaged', ['event', 'witness', 'after-restart', 'before-notice', None])
def test_landing_after_recovery_cannot_grant_ownership_to_a_damaged_round(tmp_path, damaged):
    """An inferred landing must not turn an unverifiable event into proof for a legacy file."""
    cache = tmp_path / 'air'
    path = tmp_path / 'legacy.mp4'
    path.write_bytes(b'legacy video')
    with closing(UploadQueue(cache, 'uav002', 'unused', '/offline')) as old:
        key = old.enqueue(path, 'video', 'old', held=True)
        original, = old.records()
        original.pop('aircraft_id')
        original.pop('source_identity')
        replace_upload(old, dict(original, sha256=file_hash(path)))
        metadata = dict(source_id='gui', started_at=1, ended_at=2, mission_sequence=9)
        witness = old.enqueue_event('session_end', 'old', metadata)
        if damaged == 'witness':
            event = old.records()[-1]
            event.pop('aircraft_id')
            replace_upload(old, event)
            old.unavailable_video('old')
            extra = old.records()[-1]
            old._save(extra, error='untrusted row')
            witness = extra['id']
        if damaged in {'event', 'witness'}:
            with old.db:
                old.db.execute("UPDATE uploads SET id='mismatched' WHERE id=?", (witness,))

    with sender(tmp_path, 'unused') as service:
        queue = service.queue
        queue.retain_seconds = 0
        assert queue.delivery_sessions() == ([] if damaged in {'event', 'witness'} else ['old'])
        if damaged in {'after-restart', 'before-notice'}:
            assert service._last_session['session_id'] == 'old'
            with closing(sqlite3.connect(cache / 'uploads.sqlite3')) as writer, writer:
                writer.execute("UPDATE uploads SET id='mismatched' WHERE id=?", (witness,))
        baseline = dict(queue.db.execute('SELECT id, data FROM uploads'))
        if damaged == 'before-notice':
            with patch.object(service, '_post') as posted:
                service._notify('update')
                posted.assert_not_called()
        service.mark_landed()
        queue.set_delivery('old', 'ready')
        queue._cleanup()
        if not damaged:
            assert not path.exists()
            assert service._last_session['landed_at']
            assert any(row.get('event') == 'session_landed' for row in queue.records())
            return
        assert path.is_file() and path.read_bytes() == b'legacy video'
        assert service._last_session is None and '归属' in service.error
        assert not queue.db.execute('SELECT * FROM delivery').fetchall()
        assert dict(queue.db.execute('SELECT id, data FROM uploads')) == baseline
        assert not sync_history(service, Mock())
        assert 'untrusted row' not in service.error
        with patch.object(service, '_post') as posted:
            service._notify('update', {'session_id': 'current'})
        # The valid unlabelled summary remains visible; the malformed witness does not.
        assert [row['id'] for row in json.loads(posted.call_args.args[1])['upload_records']] == [key]


def test_broken_end_cannot_reopen_the_same_start_or_hide_another_retry(tmp_path):
    """Keep an older valid retry available even if the latest round has a broken end."""
    with closing(UploadQueue(tmp_path / 'air', 'uav002', 'unused', '/offline')) as old:
        old.enqueue_event('session_start', 'independent', {'started_at': 1})
        old.enqueue_event('session_start', 'latest', {'started_at': 2})
        end = old.enqueue_event('session_end', 'latest', {'started_at': 2, 'ended_at': 3})
        with old.db:
            old.db.execute("UPDATE uploads SET id='bad-end' WHERE id=?", (end,))
    with sender(tmp_path, 'unused') as service:
        assert service._last_session['session_id'] == 'independent'
        assert {'latest', 'independent'} <= service._session_ids and '归属' in service.error


@pytest.mark.integration
def test_new_round_reserves_preexisting_orphan_decision_id(tmp_path):
    """Do not choose a session ID still occupied only by an old decision."""
    candidate = 'mission-20261027-123456'
    with closing(UploadQueue(tmp_path / 'air', 'simulation', 'unused', '/offline')) as previous:
        with previous.db:
            previous.db.execute('INSERT INTO delivery VALUES (?, ?, ?)', (candidate, 'ready', ''))
    with receiver(tmp_path) as (media, url), sender(tmp_path, url) as service:
        with patch('video_service.onboard_media.datetime') as clock:
            clock.now.return_value = datetime(2026, 10, 27, 12, 34, 56)
            assert service.begin('current')
        assert service.session['session_id'] == 'mission-20261027-123457'
        assert media.sessions['uav002'].session_id == service.session['session_id']
        assert list(service.queue.db.execute('SELECT * FROM delivery')) == [(candidate, 'ready', '')]


@pytest.mark.parametrize('starts', [0, 1, 2])
@pytest.mark.parametrize('already_ready', [False, True])
def test_legacy_delivery_cannot_cover_two_rounds_with_the_same_id(tmp_path, starts, already_ready):
    """Two old services could independently start the same ID. One round may also have two files."""
    paths = [tmp_path / f'{number}.mp4' for number in (1, 2)]
    session = 'mission-20261027-123456'
    with closing(UploadQueue(tmp_path / 'air', 'uav002', 'unused', '/offline')) as old:
        old.enqueue_event('session_start', 'other', {'started_at': 1.})
        for number, path in enumerate(paths):
            path.write_bytes(f'recording {number}'.encode())
            metadata = dict(session_id=session, source_id=f'gui-{number}', started_at=2. + number / 10,
                            mission_sequence=number + 1)
            if number < starts:
                old.enqueue_event('session_start', session, metadata)
            key = old.enqueue(path, 'video', session, metadata, held=True)
            row = next(r for r in old.records() if r['id'] == key)
            row.pop('source_identity')
            replace_upload(old, dict(row, state='retained' if already_ready else (
                'awaiting_ack' if not number else 'retry'), sha256=file_hash(path),
                acknowledged_at=5. if already_ready else None))
            if number < starts:
                old.enqueue_event('session_end', session, dict(metadata, ended_at=4. + number))
        with old.db:
            old.db.execute("INSERT INTO delivery VALUES (?, ?, '')", (session, 'ready' if already_ready else 'fallback'))

    with sender(tmp_path, 'unused') as service:
        queue = service.queue
        queue.retain_seconds = 0
        pending = queue.delivery_sessions()
        queue.set_delivery(session, 'ready')
        queue._cleanup()
        if starts == 2:
            assert [path.read_bytes() for path in paths] == [b'recording 0', b'recording 1']
            assert not pending and '归属' in service.error
            assert service._last_session['session_id'] == 'other'
            assert session in queue.reserved_sessions()
            assert not any(r['session_id'] == session for r in queue._work_records())
            assert not queue.summary(session, for_notice=True)
            assert len(queue.summary(session)) == 2
        else:
            assert pending == ([] if already_ready else [session])
            assert not any(path.exists() for path in paths)


def test_second_start_invalidates_the_open_queues_delivery_evidence(tmp_path):
    """A legacy start can arrive after retention was approved, before the file is reclaimed."""
    path = tmp_path / 'pending.mp4'
    path.write_bytes(b'original')
    with closing(UploadQueue(tmp_path / 'air', 'uav002', 'unused', '/offline', retain_seconds=0)) as queue:
        queue.enqueue_event('session_start', 'same', {'source_id': 'first'})
        queue.enqueue(path, 'video', 'same', held=True)
        queue.set_delivery('same', 'ready')
        queue.enqueue_event('session_start', 'same', {'source_id': 'next'})
        queue._cleanup()
        assert path.read_bytes() == b'original'


def test_open_services_cannot_reuse_a_same_second_delivery(tmp_path):
    """A second process can finish and deliver a round after both caches have opened."""
    path = tmp_path / 'new.mp4'
    path.write_bytes(b'new recording')
    with sender(tmp_path, 'unused') as first, sender(tmp_path, 'unused') as second, \
            patch.object(first, '_post'), patch.object(second, '_post'), \
            patch('video_service.onboard_media.datetime') as clock:
        clock.now.return_value = datetime(2026, 10, 27, 12, 34, 56)
        assert first.begin('one')
        previous = first.session['session_id']
        first.finish()
        first.queue.set_delivery(previous, 'ready')
        assert second.begin('two')
        current = second.session['session_id']
        second.controller.status.return_value = dict(state='stopped', recording_state='ready',
                                                     last_recording_file=str(path))
        second.finish()
        second.queue.retain_seconds = 0
        second.queue._cleanup()
        assert path.is_file() and path.read_bytes() == b'new recording'
        assert previous == 'mission-20261027-123456' and current == 'mission-20261027-123457'
        assert second.queue.delivery_sessions() == [current]
        starts = [row for row in second.queue.records() if row.get('event') == 'session_start']
        assert [row['metadata']['session_id'] for row in starts] == [previous, current]


@pytest.mark.parametrize('collision', ['original', 'decision'])
def test_start_claim_observes_another_writer_at_the_transaction_boundary(tmp_path, collision):
    """A late legacy row or unbound decision must never become part of a new flight."""
    path = tmp_path / 'old.mp4'
    path.write_bytes(b'legacy')
    candidate = 'mission-20261027-123456'
    with sender(tmp_path, 'unused') as service, patch.object(service, '_post'), \
            closing(UploadQueue(tmp_path / 'air', 'uav002', 'unused', '/offline')) as other, \
            patch('video_service.onboard_media.datetime') as clock:
        clock.now.return_value = datetime(2026, 10, 27, 12, 34, 56)
        writes = []

        def before_start(sql):
            if not sql.startswith('BEGIN') or writes:
                return
            if collision == 'original':
                other.enqueue(path, 'video', candidate, held=True)
                row, = other.records()
                row.pop('aircraft_id')
                row.pop('source_identity')
                replace_upload(other, dict(row, sha256=file_hash(path)))
            else:
                with other.db:
                    other.db.execute('INSERT INTO delivery VALUES (?, ?, ?)', (candidate, 'ready', ''))
            writes.append(True)

        service.queue.db.set_trace_callback(before_start)
        assert service.begin('current')
        service.queue.db.set_trace_callback(None)
        assert writes and service.session['session_id'] == 'mission-20261027-123457'
        assert not service.queue.delivery_sessions()
        service.queue.set_delivery(candidate, 'ready')
        service.queue.retain_seconds = 0
        service.queue._cleanup()
        assert path.read_bytes() == b'legacy'
        service.finish()


def test_failed_session_start_claim_does_not_publish_or_reserve_in_memory(tmp_path):
    """A database failure leaves the previous state intact and the same second available."""
    with sender(tmp_path, 'unused') as service, patch.object(service, '_post') as posted, \
            patch('video_service.onboard_media.datetime') as clock:
        clock.now.return_value = datetime(2026, 10, 27, 12, 34, 56)
        service.queue.db.execute("CREATE TRIGGER fail BEFORE INSERT ON uploads "
                                 "BEGIN SELECT RAISE(ABORT, 'synthetic fault'); END")
        with pytest.raises(sqlite3.IntegrityError, match='synthetic fault'):
            service.begin('current')
        service.queue.db.execute('DROP TRIGGER fail')
        assert not service.session and not service._last_session and not service._session_ids
        posted.assert_not_called()
        assert service.begin('retry') and service.session['session_id'] == 'mission-20261027-123456'
        service.finish()
