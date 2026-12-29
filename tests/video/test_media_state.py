"""Exercise media business state without a service, database, files or worker threads."""

from dataclasses import FrozenInstanceError

import pytest

from video_service.recording_session import RecordingFragment, RecordingSession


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
