"""Check media history and session notices over isolated loopback HTTP."""

from contextlib import closing, contextmanager
from http.server import ThreadingHTTPServer
import json
import threading
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from tests.video.support import calibration_file
from video_service.ground_media import GroundMedia, MediaHandler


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
        metadata = media.sessions['uav002']['metadata']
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
        assert media.sessions['uav002']['metadata'] == notice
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
