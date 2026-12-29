"""Exercise remote media publication and retries against a real local FTP server."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from ftplib import error_perm
from pathlib import Path
import threading
import time
from unittest.mock import Mock, patch

import pytest
from pyftpdlib.authorizers import DummyAuthorizer
from pyftpdlib.handlers import FTPHandler
from pyftpdlib.servers import FTPServer

from video_service.remote_ftp import RemoteFTP
from video_service.ground_media import GroundMedia
from tests.video.support import calibration_file


@pytest.mark.integration
def test_ground_delivery_waits_for_remote_publication_and_recovers_receipts(tmp_path, ftp_server):
    """Gate real delivery paths on FTP success while retaining local files and restart receipts."""
    remote, port, handler = ftp_server
    settings = dict(root=str(tmp_path / 'ground'), intrinsics=str(calibration_file(tmp_path)),
                    public_host='127.0.0.1', remote_ftp=dict(enabled=True, host='127.0.0.1',
                    port=port, user='media-user', password='local-test-password', timeout=3))
    media = GroundMedia(settings)
    try:
        records = []
        for kind, suffix in [('video', '.mp4'), ('image', '.jpg')]:
            source = tmp_path / (kind + suffix)
            source.write_bytes((kind + '-finalized').encode() * 100)
            records.append(media.store.register_processed(source, 'uav002', 'mission-one',
                                                          kind=kind))
        video_id, photo_id = records
        media.session(dict(aircraft_id='uav002', session_id='mission-one', source_id='test-gui',
                           mission_sequence=1, action='end', landed_at=time.time()))
        assert all(not row['ftp_path'] for row in media.inventory()['records'])
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'mission-one')['state'] == 'uploading'
        media._publish_remote()
        photo = next(row for row in media.inventory()['records'] if row['id'] == photo_id)
        assert photo['ftp_path'].endswith('.jpg')
        assert (remote / photo['ftp_path'].lstrip('/')).is_file()
        handler.reject_rename = True
        media._publish_remote()
        assert not media._remote_path(media.store.get(video_id))
        assert media.store.get(video_id)['state'] == 'ready'
        assert '公网 FTP' in media.inventory()['error']
        with patch('video_service.ground_media.time') as clock:
            clock.monotonic.return_value = time.monotonic() + 5
            media._publish_remote()
        media._finalize_uploaded_videos()
        delivery = media.delivery_status('uav002', 'mission-one')
        assert delivery['state'] == 'ready' and delivery['record_id'] == video_id
        assert media._remote_path(media.store.get(video_id)).endswith('.mp4')
    finally:
        media.close()
        media.store.close()
    recovered = GroundMedia(settings)
    try:
        assert recovered.delivery_status('uav002', 'mission-one')['state'] == 'ready'
        assert recovered._remote_path(recovered.store.get(video_id)).endswith('.mp4')
    finally:
        recovered.close()
        recovered.store.close()


@pytest.fixture
def ftp_server(tmp_path):
    """Serve an isolated writable FTP root, including a bad private PASV address."""
    root = tmp_path / 'remote'
    root.mkdir()
    authorizer = DummyAuthorizer()
    authorizer.add_user('media-user', 'local-test-password', str(root), perm='elradfmwMT')

    class Handler(FTPHandler):
        """Allow one real protocol failure to verify retained files and retry behavior."""

        reject_rename = False
        wrong_size = False
        masquerade_address = '10.123.45.67'

        def ftp_RNTO(self, path):
            """Reject an explicitly requested rename without replacing the existing file."""
            if type(self).reject_rename:
                type(self).reject_rename = False
                self.respond('550 Temporary publication failure')
                return
            return super().ftp_RNTO(path)

        def ftp_SIZE(self, path):
            """Report an incomplete upload once to exercise the publication size check."""
            if type(self).wrong_size:
                type(self).wrong_size = False
                self.respond('213 0')
                return
            return super().ftp_SIZE(path)

    Handler.authorizer = authorizer
    server = FTPServer(('127.0.0.1', 0), Handler)
    port = server.socket.getsockname()[1]
    worker = threading.Thread(target=server.serve_forever,
                              kwargs={'timeout': .05, 'handle_exit': False}, daemon=True)
    worker.start()
    try:
        yield root, port, Handler
    finally:
        server.close_all()
        worker.join(timeout=3)


@pytest.mark.integration
def test_old_failure_and_relay_retry_spare_another_aircraft_upload(tmp_path, ftp_server):
    """Two new recorders and a prior FTP transfer share a ticket but own separate files."""
    remote, port, _ = ftp_server
    settings = dict(root=str(tmp_path / 'ground'), intrinsics=str(calibration_file(tmp_path)),
                    public_host='127.0.0.1', remote_ftp=dict(enabled=True, host='127.0.0.1',
                    port=port, user='media-user', password='local-test-password', timeout=3))
    media = GroundMedia(settings)
    first = dict(aircraft_id='uav002', session_id='old', source_id='gui', mission_sequence=8, action='end')
    other = dict(first, aircraft_id='uav003')
    entered, release = threading.Event(), threading.Event()
    upload = media._remote_ftp.upload

    def blocked(public, path):
        entered.set()
        assert release.wait(5)
        return upload(public, path)

    with closing(media.store), closing(media), ThreadPoolExecutor(max_workers=1) as worker:
        media.session(first)
        media.session(other)
        source = tmp_path / 'old.mkv'
        source.write_bytes(b'confirmed recording')
        published = media.store.register_processed(source, 'uav003', 'old')
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav003', 'old')['state'] == 'uploading'
        media._remote_ftp.upload = blocked
        pending = worker.submit(media._publish_remote)
        healthy, retry = Mock(), Mock()
        for relay in (healthy, retry):
            relay.poll.return_value = None
            relay.wait.return_value = 0
        try:
            assert entered.wait(5)
            for notice in (first, other):
                media.session(dict(notice, session_id='new', action='start'))
            media._spawn = Mock(side_effect=[OSError('relay unavailable'), healthy, retry])
            media._paths = Mock(return_value={'uav002/raw': {}, 'uav003/raw': {}})
            with patch.object(media.stop, 'wait', side_effect=[False, True]):
                media._stream_loop()
            failed, = [row for row in media.store.records()
                       if (row['aircraft_id'], row['session_id']) == ('uav002', 'new')]
            assert failed['state'] == 'error' and 'relay unavailable' in failed['error']
            media._start_stream(media.sessions['uav002'])
            media.session(dict(first, session_id='new', action='update', upload_records=[
                dict(session_id='old', kind='video', state='unavailable', cache_state='missing')]))
            media._finalize_uploaded_videos()
            assert media.store.stopped_sessions == {('uav002', 'old')}
            assert media.sessions['uav002'].relay is retry and media.sessions['uav003'].relay is healthy
            media.store.max_bytes = 1
            assert failed['id'] in media.store.cleanup()
            assert media.store.get(published)['state'] == 'ready'
            for session in media.sessions.values():
                assert media.store.get(session.record_id)['state'] == 'recording'
                session.relay.send_signal.assert_not_called()
        finally:
            release.set()
            pending.result(timeout=5)
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav003', 'old')['record_id'] == published
        path = media._remote_path(media.store.get(published))
        assert (remote / path.lstrip('/')).read_bytes() == b'confirmed recording'
        media.fail_delivery(dict(first, session_id='new', error='cancelled'))
        assert media.sessions['uav003'].relay is healthy
        healthy.send_signal.assert_not_called()
    for relay in (healthy, retry):
        relay.wait.assert_called_once()

    recovered = GroundMedia(settings)
    with closing(recovered.store), closing(recovered):
        recovered._finalize_uploaded_videos()
        assert recovered.store.stopped_sessions == {('uav002', 'old'), ('uav002', 'new')}
        assert recovered.delivery_status('uav003', 'old')['record_id'] == published
        assert recovered.delivery_status('uav003', 'new')['state'] == 'fallback'
        assert recovered._remote_path(recovered.store.get(published)) == path


@pytest.mark.integration
@pytest.mark.parametrize('use_url', [False, True])
def test_upload_preserves_public_path_and_bytes(tmp_path, ftp_server, use_url):
    """Publish a nested media file with URL or explicit credentials through passive FTP."""
    remote, port, _ = ftp_server
    public = tmp_path / 'public'
    source = public / 'uav002' / 'session-one' / 'photo%20one.jpg'
    source.parent.mkdir(parents=True)
    source.write_bytes(b'finalized-media' * 10000)
    config = {'url': f'ftp://media-user:local-test-password@127.0.0.1:{port}/'} if use_url else {
        'host': '127.0.0.1', 'port': port, 'user': 'media-user',
        'password': 'local-test-password'}
    config['timeout'] = 3
    published = RemoteFTP(config).upload(public, source)
    assert published == '/uav002/session-one/photo%20one.jpg'
    assert (remote / published.lstrip('/')).read_bytes() == source.read_bytes()
    assert list((remote / 'uav002' / 'session-one').iterdir()) == [
        remote / 'uav002' / 'session-one' / source.name]


@pytest.mark.integration
def test_receipt_prefix_does_not_repeat_upload_directory(tmp_path, ftp_server):
    """Use a receipt path prefix without appending it to the FTP working directory."""
    remote, port, _ = ftp_server
    (remote / 'tenant').mkdir()
    public = tmp_path / 'public'
    source = public / 'uav002' / 'session-one' / 'recording.mp4'
    source.parent.mkdir(parents=True)
    source.write_bytes(b'finalized-video')
    uploader = RemoteFTP({'host': '127.0.0.1', 'port': port, 'user': 'media-user',
                          'password': 'local-test-password', 'timeout': 3,
                          'directory': '/tenant', 'path_prefix': '/tenant'})
    published = uploader.upload(public, source)
    assert published == '/tenant/uav002/session-one/recording.mp4'
    assert (remote / published.lstrip('/')).read_bytes() == source.read_bytes()
    assert not (remote / 'tenant' / 'tenant').exists()


@pytest.mark.integration
def test_mismatched_receipt_root_does_not_repeat_large_uploads(tmp_path, ftp_server):
    """Reject an incorrect account root before sending bytes that cannot have usable receipts."""
    remote, port, _ = ftp_server
    (remote / 'tenant').mkdir()
    public = tmp_path / 'public'
    public.mkdir()
    source = public / 'recording.mp4'
    source.write_bytes(b'finalized-video')
    uploader = RemoteFTP({'host':'127.0.0.1', 'port':port, 'user':'media-user',
                          'password':'local-test-password', 'directory':'/tenant', 'timeout':3})
    with pytest.raises(OSError, match='receipt root'):
        uploader.upload(public, source)
    assert not list((remote / 'tenant').iterdir())


@pytest.mark.integration
@pytest.mark.parametrize('fault, error, message', [
    ('reject_rename', error_perm, 'publication failure'),
    ('wrong_size', OSError, 'size does not match'),
])
def test_failed_publication_is_visible_and_retry_replaces_file(
        tmp_path, ftp_server, fault, error, message):
    """An incomplete upload or failed rename retains old/local media and retries cleanly."""
    remote, port, handler = ftp_server
    public = tmp_path / 'public'
    source = public / 'uav002' / 'session-one' / 'recording.mp4'
    source.parent.mkdir(parents=True)
    source.write_bytes(b'old-finalized-video')
    uploader = RemoteFTP({'host': '127.0.0.1', 'port': port, 'user': 'media-user',
                          'password': 'local-test-password', 'timeout': 3})
    uploader.upload(public, source)
    destination = remote / 'uav002' / 'session-one' / source.name
    source.write_bytes(b'new-finalized-video' * 100)
    setattr(handler, fault, True)
    with pytest.raises(error, match=message):
        uploader.upload(public, source)
    assert destination.read_bytes() == b'old-finalized-video'
    assert source.read_bytes() == b'new-finalized-video' * 100
    assert len(list(destination.parent.iterdir())) == 1
    uploader.upload(public, source)
    assert destination.read_bytes() == source.read_bytes()


def test_upload_rejects_files_outside_public_root(tmp_path):
    """Private originals cannot acquire public relative paths or start a connection."""
    source = tmp_path / 'internal' / 'original.mp4'
    source.parent.mkdir()
    source.write_bytes(b'private-original')
    with pytest.raises(ValueError):
        RemoteFTP({'host': 'unused.invalid'}).upload(tmp_path / 'public', source)


def test_receipt_prefix_rejects_parent_traversal():
    """Receipt paths cannot escape their configured public directory prefix."""
    with pytest.raises(ValueError, match='path prefix'):
        RemoteFTP({'host': 'unused.invalid', 'path_prefix': '/tenant/../other'})


@pytest.mark.parametrize('outcome', ['ready', 'error', 'stop', 'restart'])
def test_remote_upload_protects_only_the_file_in_use(tmp_path, outcome):
    """Keep local downloads live and let cleanup skip the upload without blocking."""
    settings = dict(root=str(tmp_path / 'ground'), intrinsics=str(calibration_file(tmp_path)),
                    public_host='127.0.0.1', max_bytes=1,
                    remote_ftp=dict(enabled=True, host='127.0.0.1'))
    media = GroundMedia(settings)
    entered = threading.Event()
    release = threading.Event()

    def upload(public_root, path):
        entered.set()
        if not release.wait(5):
            raise TimeoutError('store operations blocked behind the network')
        if outcome == 'error':
            raise OSError('injected upload failure')
        return '/' + Path(path).relative_to(public_root).as_posix()

    with closing(media.store), closing(media), ThreadPoolExecutor(max_workers=1) as worker:
        photo = tmp_path / 'photo.jpg'
        photo.write_bytes(b'published photo')
        active = media.store.register_processed(photo, 'uav002', 'flight', kind='image')
        video = tmp_path / 'video.mp4'
        video.write_bytes(b'other media')
        other = media.store.register_processed(video, 'uav003', 'flight')
        media._remote_ftp.upload = upload
        transfer = worker.submit(media._publish_remote)
        try:
            assert entered.wait(5)
            row = next(row for row in media.inventory()['records'] if row['id'] == active)
            assert row['state'] == 'ready' and row['download_url']
            assert row['remote_ftp_state'] == 'uploading' and not row['ftp_path']
            if outcome == 'ready':
                with pytest.raises(ValueError, match='active'):
                    media.store.delete(active)
            else:
                assert media.store.cleanup() == [other]
                assert media.store.storage()['over_limit']
            assert Path(row['path']).read_bytes() == b'published photo'
            assert not transfer.done()
            if outcome in {'stop', 'restart'}:
                media.stop.set()
        finally:
            release.set()
            transfer.result(timeout=5)

        receipt = media.store.get(active)['metadata']['remote_ftp']
        assert receipt['state'] == ('uploading' if media.stop.is_set() else outcome)
        if outcome != 'restart':
            assert media.store.delete(active)
            return

    # A persisted "uploading" receipt is not an active transfer after restart.
    recovered = GroundMedia(settings)
    with closing(recovered.store), closing(recovered):
        assert recovered.store.cleanup() == [active]


def test_upload_receipt_cannot_revert_late_mission_binding(tmp_path):
    """Mission identity may arrive after claiming the file or while network I/O runs."""
    media = GroundMedia(dict(root=str(tmp_path / 'ground'), intrinsics=str(calibration_file(tmp_path)),
                             public_host='127.0.0.1', remote_ftp=dict(enabled=True, host='127.0.0.1')))
    with closing(media.store), closing(media):
        source = tmp_path / 'video.mp4'
        source.write_bytes(b'video')
        key = dict(aircraft_id='uav002', session_id='flight')
        record_id = media.store.register_processed(source, 'uav002', 'flight')
        record = media.store.update(record_id, metadata=dict(source_id='onboard-flight', mission_sequence=0))
        media.session(dict(key, action='end'))

        def upload(root, path):
            return '/' + Path(path).relative_to(root).as_posix()

        media._remote_ftp.upload = upload
        with media.store.hold_for_upload(record) as claimed:
            assert claimed
            media.session(dict(key, action='update', source_id='gui', mission_sequence=9))
            assert media.store.get(record_id)['metadata']['mission_sequence'] == 9
            media._upload_remote(record)
        current = media.store.get(record_id)['metadata']
        assert (current['source_id'], current['mission_sequence']) == ('gui', 9)
        assert current['remote_ftp']['state'] == 'ready'


def test_deletion_before_upload_claim_does_not_queue_a_missing_file(tmp_path):
    """A deletion that wins the catalog lock needs no FTP retry or error receipt."""
    media = GroundMedia(dict(root=str(tmp_path / 'ground'), intrinsics=str(calibration_file(tmp_path)),
                             public_host='127.0.0.1', remote_ftp=dict(enabled=True, host='127.0.0.1')))
    with closing(media.store), closing(media):
        source = tmp_path / 'video.mp4'
        source.write_bytes(b'video')
        record_id = media.store.register_processed(source, 'uav002', 'flight')

        def delete_after_selection(aircraft, session):
            media.store.delete(record_id)
            return False

        media._session_failed = delete_after_selection
        media._remote_ftp.upload = Mock()
        media._publish_remote()
        row = media.store.get(record_id)
        assert row['state'] == 'deleted' and 'remote_ftp' not in row['metadata']
        media._remote_ftp.upload.assert_not_called()
        assert not media.inventory()['error']


def test_retry_is_per_file_and_receipts_follow_the_destination_on_restart(tmp_path):
    """A failed photo may retry at five seconds. The next file may proceed immediately."""
    settings = dict(root=str(tmp_path / 'ground'), intrinsics=str(calibration_file(tmp_path)),
                    public_host='localhost', remote_ftp=dict(enabled=True, host='offline.invalid'))
    media = GroundMedia(settings)
    with closing(media.store), closing(media), patch('video_service.ground_media.time') as clock:
        photo = tmp_path / 'photo.jpg'
        photo.write_bytes(b'fixture')
        first = media.store.register_processed(photo, 'a', 'flight', kind='image')
        video = tmp_path / 'video.mp4'
        video.write_bytes(b'fixture')
        other = media.store.register_processed(video, 'b', 'flight')
        upload = media._remote_ftp.upload = Mock(side_effect=[OSError('offline'), '/b/video.mp4', '/a/photo.jpg'])
        clock.monotonic.return_value = 10.0
        media._publish_remote()
        assert media.inventory()['error'] == '公网 FTP 上传失败，将重试：offline'
        media._publish_remote()
        assert media._remote_path(media.store.get(other)) == '/b/video.mp4'
        assert not media.inventory()['error']
        clock.monotonic.return_value = 14.99
        media._publish_remote()
        assert upload.call_count == 2 and not media._remote_path(media.store.get(first))
        clock.monotonic.return_value = 15.0
        media._publish_remote()
        assert media._remote_path(media.store.get(first)) == '/a/photo.jpg'

    settings['remote_ftp']['directory'] = '/different'
    recovered = GroundMedia(settings)
    with closing(recovered.store), closing(recovered):
        assert not any(row['ftp_path'] for row in recovered.inventory()['records'])
        assert not recovered._remote_path(recovered.store.get(first))
