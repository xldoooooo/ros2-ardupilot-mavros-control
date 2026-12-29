"""Exercise one ground relay poll at a time without network or camera processes."""

from contextlib import closing
import threading
import time
from unittest.mock import Mock, patch

import pytest

from tests.video.support import calibration_file
from video_service.ground_media import GroundMedia


@pytest.fixture
def media(tmp_path):
    """Use the real local catalog but no live relay, stream discovery or decoder."""
    service = GroundMedia({'root': str(tmp_path / 'ground'), 'public_host': '127.0.0.1',
                           'intrinsics': str(calibration_file(tmp_path))})
    service._paths = Mock(return_value={'uav002/raw': {}, 'uav003/raw': {}})
    service._spawn = Mock()
    service.workers.submit = Mock()
    with patch('video_service.ground_media.time', wraps=time) as clock, closing(service.store), closing(service):
        clock.time.return_value = 1000.0
        yield service


def poll_once(media):
    """Follow the monitor's normal error handling without waiting for a real timer."""
    with patch.object(media.stop, 'wait', side_effect=[False, True]):
        media._stream_loop()


def test_no_stream_catalog_receives_a_snapshot_of_the_last_accepted_notice(media):
    """Closing without a relay must preserve nested fields from both start and update."""
    key = dict(aircraft_id='uav002', session_id='flight')
    start = dict(key, action='start', markers=[{'id': 1}], upload_records=[])
    update = dict(key, action='update', detail={'tags': ['first']})
    media.session(start)
    media.session(update)
    session = media.sessions['uav002']
    start['markers'].clear()
    update['detail']['tags'].append('late')
    with patch.object(media.store, 'create_record', wraps=media.store.create_record) as reserve:
        media.session(dict(key, action='end'))
    record, = media.store.records()
    assert record['metadata'] == dict(key, action='end', markers=[{'id': 1}], detail={'tags': ['first']})
    reserve.call_args.kwargs['metadata']['detail']['tags'].clear()
    assert session.metadata['detail']['tags'] == ['first']


@pytest.mark.parametrize('failure', ['relay_command', '_spawn'])
def test_relay_start_failure_releases_every_record_for_original_fallback(media, failure):
    """Failed attempts leave diagnostics, never a phantom recording awaiting decoding."""
    notice = dict(aircraft_id='uav002', session_id='flight', source_id='gui', mission_sequence=8)
    media.session(dict(notice, action='start'))
    with patch.object(media, failure, side_effect=OSError('injected start failure')) as start:
        for _ in range(3):
            media.sessions['uav002'].next_retry = 0
            poll_once(media)
        assert start.call_count == 3
    attempts = media.store.records()
    assert len(attempts) == 3
    assert all(row['state'] == 'error' and 'injected start failure' in row['error'] for row in attempts)
    assert media.sessions['uav002'].record_id is None
    media.session(dict(notice, action='end'))
    media.workers.submit.assert_not_called()
    media._finalize_uploaded_videos()
    assert media.delivery_status('uav002', 'flight')['state'] == 'fallback'
    with patch.object(media, '_save_sessions') as save:
        media._finalize_uploaded_videos()
        save.assert_not_called()


def test_relay_failure_is_local_and_recovers_without_restarting_other_camera(media):
    """An unhealthy first input must not starve the second or duplicate live processes."""
    for aircraft in ('uav002', 'uav003'):
        media.session(dict(aircraft_id=aircraft, session_id='flight', action='start'))
    healthy = Mock()
    healthy.poll.return_value = None
    restored = Mock()
    restored.poll.return_value = None
    media._spawn.side_effect = [OSError('first relay failed'), healthy, restored]
    poll_once(media)
    assert [call.args[1] for call in media._spawn.call_args_list] == ['uav002-relay', 'uav003-relay']
    assert media.sessions['uav003'].relay is healthy
    assert 'first relay failed' in media.inventory()['error']

    poll_once(media)
    assert media._spawn.call_count == 2  # Do not retry every monitor tick.
    media.sessions['uav002'].next_retry = 0
    poll_once(media)
    poll_once(media)
    assert media._spawn.call_count == 3
    assert media.sessions['uav002'].relay is restored
    assert media.sessions['uav003'].relay is healthy
    assert not media.inventory()['error']
    assert sorted(row['aircraft_id'] for row in media.store.records() if row['state'] == 'recording') == [
        'uav002', 'uav003']


@pytest.mark.parametrize('delay', [3, 4])
def test_progress_and_interruptions_belong_to_the_detached_recording(media, tmp_path, delay):
    """Only this relay's first positive frame and warnings enter its finalized snapshot."""
    media.session(dict(aircraft_id='uav002', session_id='flight', action='start'))
    relay = media._spawn.return_value
    relay.pid = 123
    relay.poll.return_value = None
    relay.wait.return_value = 0
    poll_once(media)
    current = media.sessions['uav002']
    current.received_at -= delay
    progress = current.record_progress
    status = tmp_path / 'status.json'
    with patch('video_service.ground_media.status_path', return_value=status):
        progress.write_text('frame=0')
        status.write_text('{"pid":122,"warning":"previous relay"}')
        poll_once(media)
        assert current.record_started is None and not current.interruptions
        progress.write_text('frame=   15')
        status.write_text('{"pid":123,"warning":"interrupted"}')
        poll_once(media)
        poll_once(media)
    expected = ['开始通知后约4.0秒检测到录像进度，开头覆盖未保证'] if delay > 3 else []
    expected.append('interrupted')
    assert current.interruptions == expected
    with media.lock:
        media.session(dict(aircraft_id='uav002', session_id='flight', action='end'))
        task = media._processes.stopping('uav002').task
        current.interruptions.append('later warning')
        current.options['backend'] = 'cpu'
        current.metadata['mission_sequence'] = 99
    task.result(timeout=5)
    snapshot = media.workers.submit.call_args.args[1]
    assert snapshot.record_started - snapshot.received_at == delay
    assert snapshot.interruptions == tuple(expected) and snapshot.options['backend'] == 'auto'
    assert 'mission_sequence' not in snapshot.metadata
    assert current.relay is current.record_id is current.record_started is None
    assert media.store.get(snapshot.record_id)['state'] == 'processing'
    assert relay not in media.store._recording_writers


@pytest.mark.parametrize('relay', ['absent', 'retrying', 'running'])
def test_dual_loss_closes_session_once_without_assuming_landing(media, relay):
    """Loss of both inputs ends recording even before launch or during relay backoff."""
    notice = dict(aircraft_id='uav002', session_id='flight', action='start')
    media.session(notice)
    session = media.sessions['uav002']
    session.last_seen -= 31
    if relay == 'retrying':
        media._spawn.side_effect = OSError('relay unavailable')
        poll_once(media)
        assert session.next_retry > session.received_at
    elif relay == 'running':
        media._spawn.return_value.poll.return_value = None
        poll_once(media)
        assert session.relay is media._spawn.return_value

    submitted = threading.Event()
    media.workers.submit.side_effect = lambda *_: submitted.set()
    media._paths.return_value = {}
    poll_once(media)
    assert not media.sessions
    delivery = media.delivery_status('uav002', 'flight')
    assert delivery['ended_at'] and not delivery.get('landed_at')
    if relay == 'running':
        assert submitted.wait(5)
        media._spawn.return_value.wait.assert_called_once()
        media.workers.submit.assert_called_once()
    else:
        media.workers.submit.assert_not_called()

    # A durable start replay after interruption must not reopen the recording.
    recovered = GroundMedia(media.config)
    with closing(recovered.store), closing(recovered):
        recovered.session(notice)
        assert not recovered.sessions
        recovered._finalize_uploaded_videos()
        assert recovered.delivery_status('uav002', 'flight')['state'] == 'fallback'
        assert len(recovered.store.records()) == 1


@pytest.mark.parametrize('raw,age', [('present', 31), ('missing', 30), ('unknown', 31)])
def test_one_live_input_or_failed_discovery_cannot_end_recording(media, raw, age):
    """A missing stream requires stale notices and a successful path inventory."""
    media.session(dict(aircraft_id='uav002', session_id='flight', action='start'))
    media.sessions['uav002'].last_seen -= age
    if raw == 'missing':
        media._paths.return_value = {}
    elif raw == 'unknown':
        media._paths.side_effect = TimeoutError('inventory unavailable')
    poll_once(media)
    assert 'uav002' in media.sessions
    assert media.delivery_status('uav002', 'flight')['ended_at'] is None
    if raw == 'unknown':
        assert 'inventory unavailable' in media.inventory()['error']
