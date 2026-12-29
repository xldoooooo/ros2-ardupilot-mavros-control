"""Exercise media business state without a service, database, files or worker threads."""

from concurrent.futures import Future
from dataclasses import FrozenInstanceError
from unittest.mock import Mock, call

import pytest

from video_service.archive_jobs import ArchiveJobs
from video_service.recording_session import RecordingFragment, RecordingSession
from video_service.remote_publication import RemotePublication
from video_service.stream_processes import StreamProcesses
from video_service.video_delivery import DeliveryLedger, UploadHistory, choose_live, choose_original, choose_rebuilt


def test_live_recording_detaches_nested_notices_and_launch_options():
    """Reusing a notice or changing the launch payload must not alter this or the next fragment."""
    start = dict(markers=[{'id': 1}])
    update = dict(detail={'tags': ['first']})
    session = RecordingSession('a', 'flight', start, received_at=10, last_seen=10)
    session.configure('calibration', {'backend': 'intel'})
    session.receive(update, now=11)
    launch = session.prepare_launch('output')
    start['markers'].clear()
    update['detail']['tags'].append('late')
    assert launch['markers'] == [{'id': 1}] and launch['detail'] == {'tags': ['first']}
    launch['markers'][0]['id'] = 2
    launch['detail']['tags'].clear()
    launch['processing']['backend'] = 'cpu'
    retry = session.prepare_launch('output')
    assert retry['markers'] == [{'id': 1}] and retry['detail'] == {'tags': ['first']}
    assert retry['processing']['backend'] == 'intel'
    assert 'detail' not in start and session.last_seen == 11


def test_detached_recording_keeps_no_writer_or_mutable_notice_references():
    """A retry, late warning or publication must leave the original handoff untouched."""
    meta = dict(mission_sequence=0, nested=[dict(id='first')])
    session = RecordingSession('uav002', 'flight', meta, received_at=10, last_seen=10)
    session.configure('intrinsics.yaml', dict(backend='intel'))
    writer = object()
    session.attach('record', writer)
    assert session.begin_close('closed') is writer
    fragment = session.snapshot(12)
    assert session.relay is writer and not hasattr(fragment, 'relay')
    session.detach()
    session.relay_exited(1, 13)
    session.receive(dict(mission_sequence=9), 14)
    meta['nested'][0]['id'] = 'replacement'
    assert fragment.options['backend'] == 'intel' and session.options['backend'] == 'cpu'
    assert fragment.metadata['mission_sequence'] == 0
    with pytest.raises(FrozenInstanceError):
        fragment.record_id = 'next'
    with pytest.raises(TypeError):
        fragment.metadata['nested'][0]['id'] = 'mutated'
    with pytest.raises(TypeError):
        fragment.options['backend'] = 'cpu'
    interrupted = fragment.interrupted('abnormal exit')
    assert fragment.interruptions == ('closed',)
    published = interrupted.publication_metadata(2, 0, '')
    assert published['error'] == 'closed；abnormal exit'
    assert published['nested'] == [dict(id='first')]
    published['nested'].clear()
    assert len(interrupted.metadata['nested']) == 1


@pytest.mark.parametrize('seconds,margin', [(10, 3), (40, 4)])
def test_fragment_duration_margin_and_decode_result_are_independent(seconds, margin):
    """An exact duration margin is acceptable, but a decoder error prevents publication."""
    snapshot = RecordingFragment('plane', 'flight', 'clip', 'clip.mkv', 10, 99, 12,
                                 dict(started_at=9, ended_at=9 + seconds), dict(backend='cpu'), ())
    exact = snapshot.publication_metadata(seconds - margin, 0, '')
    assert exact['state'] == 'ready' and exact['startup_observed_seconds'] == 2
    short = snapshot.publication_metadata(seconds - margin - 0.1, 0, '')
    assert short['state'] == 'incomplete' and '时长与会话不符' in short['error']
    assert not snapshot.interruptions
    with pytest.raises(ValueError, match='完整解码失败：decoder error'):
        snapshot.publication_metadata(seconds, 0, 'decoder error')


def test_delivery_choices_use_only_the_supplied_record_snapshots():
    """Choose by availability and order without a service, catalog or media files."""
    short = dict(metadata=dict(duration=2))
    long = dict(metadata=dict(duration=5))
    merged = dict(metadata=dict(duration=1, assembled=True))
    clips = [short, long]
    assert choose_live(clips, []).action == 'fallback'
    assert choose_live(clips, clips).fragments == [short, long]
    assert choose_live([*clips, merged], clips).record is long
    assert choose_live([*clips, merged], [*clips, merged]).record is merged

    pending = dict(state='processing')
    failed = dict(state='error')
    assert choose_rebuilt([failed, pending], []).action == 'wait'
    assert choose_rebuilt([short, long, pending], clips).record is long
    assert choose_rebuilt([failed], []).error == '原片处理失败，需要人工处理'

    uploads = [dict(session_id='old', kind='video', state='failed'),
               dict(session_id='live', kind='photo', cache_state='deleted')]
    assert choose_original([], uploads, 'live').action == 'wait'
    uploads.append(dict(session_id='live', kind='video', state='needs_attention'))
    assert choose_original([], uploads, 'live').error == '机载原片无法交付，需要人工处理'
    assert choose_original(clips, uploads, 'live').record is long


def test_delivery_ledger_claims_partial_failures_once_and_keeps_the_original_error():
    """Known aircraft scopes a mission failure, including on restart before binding."""
    mission = dict(source_id='gui', mission_sequence=8)
    ledger = DeliveryLedger()
    ledger.fail(('a', ''), dict(mission, error='first'), 10)
    catalog = ledger.catalog()
    assert set(catalog) == {'mission:a::gui:8'}
    restored = DeliveryLedger()
    assert list(restored.restore(catalog)) == []
    assert restored.receive(('b', 'one'), mission) is None
    assert restored.receive(('a', 'one'), dict(mission, mission_sequence=0)) is None
    failure = restored.receive(('a', 'one'), mission)
    assert failure['error'] == 'first'
    row, changed = restored.fail(('a', 'one'), failure, 12)
    assert changed and row['state'] == 'failed'
    row['error'] = 'caller edit'
    repeated, changed = restored.fail(('a', 'one'), dict(mission, error='second'), 13)
    assert not changed and repeated['error'] == 'first'
    assert restored.receive(('a', 'two'), mission) is None
    with pytest.raises(ValueError, match='匹配到多个'):
        restored.fail(('', ''), mission, 14)


def test_delivery_snapshots_cannot_reopen_or_redirect_the_selected_record():
    """The ledger alone owns the closed identities, landing time and FTP transition."""
    key = 'uav002', 'flight'
    mission = dict(source_id='gui', mission_sequence=8)
    ledger = DeliveryLedger()
    ledger.receive(key, mission)
    assert not ledger.catalog() and not list(ledger.pending())
    ledger.finish(key, mission, 5)
    ledger.receive(key, dict(mission, landed_at=10))
    ledger.receive(key, dict(mission, landed_at=12))
    assert ledger.ended(key) and ledger.status(key)['landed_at'] == 10
    pending, = ledger.pending()
    with pytest.raises(TypeError):
        pending['state'] = 'ready'
    assert ledger.request_original(key) and not ledger.request_original(key)
    assert ledger.await_upload(key) and not ledger.await_upload(key)
    ledger.complete(key, 'chosen')
    ledger.catalog()['uav002/flight']['delivery']['record_id'] = 'replacement'
    ledger.status(key)['state'] = 'failed'
    ledger.inventory()[0]['record_id'] = ''
    selected, changed = ledger.fail(key, dict(mission, error='late'), 15)
    assert not changed and selected['state'] == 'ready' and selected['record_id'] == 'chosen'
    assert not list(ledger.pending())


def test_archive_handoffs_retry_only_unacknowledged_results_and_keep_their_first_order():
    """One aircraft can retry independently, including after the decoder pool has closed."""
    queue = ArchiveJobs()
    first = RecordingFragment('a', 'old', 'one', 'first.mkv', 10, 11, None, {}, {}, ())
    next_flight = RecordingFragment('a', 'new', 'two', 'next.mkv', 12, 14, None, {}, {}, ())
    other = RecordingFragment('b', 'old', 'three', 'other.mkv', 9, 13, None, {}, {}, ())
    assert queue.defer(first, '', 'busy')
    assert queue.defer(next_flight, 'failed decode', 'busy')
    assert queue.defer(other, 'failed stop', 'busy')
    assert not queue.defer(first, '', 'busy')
    assert 'queue unavailable' in queue.defer(first, '', 'queue unavailable')
    assert [item.snapshot for item in queue.pending()] == [first, next_flight, other]
    assert [item.snapshot for item in queue.pending(first.identity)] == [first]
    queue.acknowledged(next_flight.record_id)
    assert [item.snapshot for item in queue.pending(errors_only=True)] == [other]
    assert [item.snapshot for item in queue.pending()] == [first, other]


def test_stream_stop_and_decode_snapshots_survive_reaping_during_iteration():
    """Reclaim a completed stop without forgetting the adjacent aircraft or a running decode."""
    queue = ArchiveJobs()
    streams = StreamProcesses()
    relay_a, relay_b, decoder = object(), object(), object()
    streams.track_stop('a', relay_a, object())
    streams.track_stop('b', relay_b, object())
    queue.started('clip', decoder)
    aircraft = streams.closing_aircraft()
    running = queue.running()
    released = []
    streams.release('a', relay_a, released.append)
    assert released == [relay_a]
    assert aircraft == ('a', 'b') and streams.closing_aircraft() == ('b',)
    assert streams.stopping('b').relay is relay_b
    streams.stops_drained()
    assert not streams.closing_aircraft() and queue.running() == running
    queue.finished('clip')
    assert not queue.running() and running == (('clip', decoder),)


def test_reaping_requires_a_completed_task_and_a_confirmed_exit():
    """A pending stop reserves one path. Late exit releases its file exactly once."""
    streams = StreamProcesses()
    writer, task = Mock(), Future()
    writer.poll.side_effect = [OSError('unavailable'), None, -9]
    streams.register(writer, relay_group=False)
    streams.track_stop('a', writer, task)
    released = []
    assert not streams.reap_if_stopped('a', released.append)
    assert streams.reap_if_stopped('b', released.append)
    writer.poll.assert_not_called()
    task.set_result(None)
    assert not streams.reap_if_stopped('a', released.append)
    assert not streams.reap_if_stopped('a', released.append)
    assert writer in streams and not released
    assert streams.reap_if_stopped('a', released.append)
    assert streams.reap_if_stopped('a', released.append)
    assert not streams and not streams.closing_aircraft() and released == [writer]


def test_shutdown_retries_only_unconfirmed_processes_with_their_original_signal_scope():
    """An unavailable plain server must not block release of a confirmed isolated relay."""
    streams = StreamProcesses()
    server, writer = object(), object()
    streams.register(server, relay_group=False)
    streams.register(writer, relay_group=True)
    stop = Mock(side_effect=[OSError('server busy'), '', ''])
    released = []
    streams.stop_remaining(stop, released.append, relay_timeout=25)
    assert server in streams and writer not in streams and released == [writer]
    streams.stop_remaining(stop, released.append, relay_timeout=25)
    assert not streams and released == [writer]
    assert stop.call_args_list == [call(server), call(writer, 25, relay_group=True), call(server)]


def test_upload_history_is_authoritative_only_after_a_complete_valid_batch():
    """A new notice can replace the history without passing it into the live recording."""
    history = UploadHistory()
    row = dict(aircraft_id='a', session_id='flight', id='clip', kind='video',
               state='queued', cache_state='available', metadata={})
    history.authorize('a', 'first')
    history.merge('a', 'first', [row], str)
    with pytest.raises(ValueError, match='所属飞机'):
        history.merge('a', 'first', [dict(row, state='failed'), dict(row, aircraft_id='b')], str)
    assert history.original_choice(('a', 'flight'), []).action == 'wait'
    missing = dict(row, cache_state='deleted')
    notice = history.take_notice('a', dict(session_id='next', upload_records=[missing]))
    assert notice == {'session_id': 'next'}
    with pytest.raises(ValueError, match='过期'):
        history.merge('a', 'first', [row], str)
    assert history.original_choice(('a', 'flight'), []).action == 'fail'
    assert history.original_choice(('b', 'flight'), []).action == 'wait'
    records = [dict(id='clip', state='ready')]
    history.include_in(records)
    assert records == [dict(id='clip', state='ready', cache_state='deleted', upload_state='queued')]


@pytest.mark.parametrize('batched', [False, True])
def test_upload_history_owns_received_rows_and_returns_detached_inventories(batched):
    """Reusing a notice or editing a response must not redirect an original request."""
    history = UploadHistory()
    row = dict(aircraft_id='a', session_id='flight', id='clip', kind='video',
               state='queued', cache_state='available', metadata={'tags': [{'id': 7}]})
    rows = [row]
    if batched:
        history.authorize('a', 'token')
        history.merge('a', 'token', rows, str)
    else:
        history.take_notice('a', dict(upload_records=rows))

    row['cache_state'] = 'deleted'
    row['metadata']['tags'][0]['id'] = 8
    assert history.original_choice(('a', 'flight'), []).action == 'wait'
    rows.clear()
    inventory = []
    history.include_in(inventory)
    received, = inventory
    assert received['metadata']['tags'] == [{'id': 7}]
    received['metadata']['tags'].clear()
    received['state'] = 'failed'
    second = []
    history.include_in(second)
    assert second[0]['metadata']['tags'] == [{'id': 7}]
    assert second[0]['state'] == 'queued' and second[0]['cache_state'] == 'available'


def test_remote_publication_confirms_legacy_receipts_against_destination_and_file():
    """A successful receipt remains usable only at the same endpoint for the same file."""
    target = RemotePublication('test.invalid', 2121, 'user', '/media', '/public')
    # Generated with the deployed JSON fingerprint for this synthetic destination.
    destination = '4b76972455a1ba3011556df7517e25cf9565cecf6be844d19da909e3346de966'
    attempt = dict(target.uploading(), size=123, mtime_ns=1000)
    assert attempt['destination'] == destination and target.confirmed(attempt) is None
    ready = target.published('first', attempt, '/public/a b/clip.mp4')
    assert attempt['state'] == 'uploading'
    assert RemotePublication('other.invalid').confirmed(ready) is None
    published = target.confirmed(ready)
    assert not published.matching_path(124, 1000) and not published.matching_path(123, 999)
    path = published.matching_path(123, 1000)
    assert path == '/public/a b/clip.mp4'
    assert target.inventory_fields(ready, path)['download_directory'] == 'ftp://test.invalid:2121/public/a%20b/'
    assert not target.inventory_fields(ready, '')['download_directory']


def test_remote_publication_separates_retry_deadlines_from_worker_warnings():
    """A successful poll clears only its warning, even if a file remains deferred."""
    queue = RemotePublication('test.invalid')
    old = dict(id='photo', kind='image', created_at=1)
    recent = dict(id='new', kind='photo', created_at=2)
    clip = dict(id='clip', kind='video', created_at=4)
    assert queue.ordered([clip, old, recent]) == [recent, old, clip]
    failed = queue.failed('new', queue.uploading(), 'offline', 2)
    assert failed['state'] == 'error' and failed['error'] == 'offline'
    queue.queue_result('catalog')
    assert queue.warnings() == ('公网 FTP 队列错误：catalog', '公网 FTP 上传失败，将重试：offline')
    queue.queue_result()
    assert queue.warnings() == ('', '公网 FTP 上传失败，将重试：offline')
    assert queue.due('clip', 2) and not queue.due('new', 6) and queue.due('new', 7)
    queue.published('clip', queue.uploading(), '/clip.mp4')
    assert queue.warnings() == ('', '') and not queue.due('new', 6)
