"""Exercise remote media publication and retries against a real local FTP server."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from ftplib import error_perm
from pathlib import Path
import threading
import time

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
        delivery = dict(aircraft_id='uav002', session_id='mission-one', source_id='test-gui',
                        mission_sequence=1, state='waiting', ended_at=time.time(),
                        landed_at=time.time(), error='', record_id='')
        media._deliveries['uav002/mission-one'] = delivery
        assert all(not row['ftp_path'] for row in media.inventory()['records'])
        media._finalize_uploaded_videos()
        assert delivery['state'] == 'uploading'
        media._publish_remote()
        photo = next(row for row in media.inventory()['records'] if row['id'] == photo_id)
        assert photo['ftp_path'].endswith('.jpg')
        assert (remote / photo['ftp_path'].lstrip('/')).is_file()
        handler.reject_rename = True
        media._publish_remote()
        assert not media._remote_path(media.store.get(video_id))
        assert media.store.get(video_id)['state'] == 'ready'
        assert '公网 FTP' in media.inventory()['error']
        media._remote_ftp_retry.clear()
        media._publish_remote()
        media._finalize_uploaded_videos()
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
        media._ended.add(('uav002', 'flight'))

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
        media._publish_remote()
        row = media.store.get(record_id)
        assert row['state'] == 'deleted' and 'remote_ftp' not in row['metadata']
        assert not media._remote_ftp_retry and not media.inventory()['error']
