"""Exercise delivery failure isolation across aircraft, session boundaries and restarts."""

from contextlib import closing, contextmanager
import json
from unittest.mock import Mock

import pytest

from tests.video.support import calibration_file
from video_service.ground_media import GroundMedia
from video_service.media_transfer import UploadQueue


@contextmanager
def receiver(tmp_path):
    """Reopen the same temporary catalog without starting network or recording workers."""
    media = GroundMedia({'root': str(tmp_path / 'ground'),
                         'intrinsics': str(calibration_file(tmp_path))})
    with closing(media.store), closing(media):
        yield media


@pytest.mark.parametrize('old_ticket,new_ticket,other_ticket', [
    pytest.param(0, 0, 0, id='unbound'),
    pytest.param(8, 8, 9, id='same-ticket-new-session'),
    pytest.param(8, 9, 8, id='same-ticket-other-aircraft'),
    pytest.param(8, 9, 10, id='distinct'),
])
def test_missing_original_stops_only_its_own_session(tmp_path, old_ticket, new_ticket, other_ticket):
    """A late failure must spare both the next flight and another aircraft's relay."""
    # Automatic recordings share this source and start with no mission binding (ticket 0).
    source = 'delivery-gui' if old_ticket else 'onboard-flight'
    old = dict(aircraft_id='uav002', session_id='old', source_id=source,
               mission_sequence=old_ticket, action='end')
    with receiver(tmp_path) as media:
        media.session(old)
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'old')['state'] == 'fallback'

        active = [('uav002', 'new', new_ticket), ('uav003', 'other', other_ticket)]
        relays = {}
        for aircraft, session, ticket in active:
            media.session(dict(old, aircraft_id=aircraft, session_id=session,
                               mission_sequence=ticket, action='start'))
            process = Mock()
            process.poll.return_value = None
            media.sessions[aircraft]['relay'] = process
            relays[aircraft] = process

        # A later notice for the active session carries the old recording's missing cache entry.
        with closing(UploadQueue(tmp_path / 'cache', 'uav002', 'unused', str(media.root))) as queue:
            queue.unavailable_video('old', old)
            media.session(dict(old, session_id='new', mission_sequence=new_ticket,
                               action='update', upload_records=queue.summary()))
        media._finalize_uploaded_videos()

        assert media.delivery_status('uav002', 'old')['state'] == 'failed'
        assert {key: p.terminate.call_count for key, p in relays.items()} == {'uav002': 0, 'uav003': 0}
        assert media.store.stopped_sessions == {('uav002', 'old')}
        for aircraft, session, _ in active:
            assert media.delivery_status(aircraft, session)['state'] == 'waiting'
            assert media.sessions[aircraft]['relay'] is relays[aircraft]


@pytest.mark.parametrize('aircraft', ['uav002', ''], ids=['complete', 'legacy-no-aircraft'])
def test_explicit_session_failure_does_not_fall_back_to_matching_ticket(tmp_path, aircraft):
    """Keep the known session even if the legacy GUI has not supplied an aircraft ID."""
    notice = dict(aircraft_id='uav002', session_id='current', source_id='gui', mission_sequence=8)
    with receiver(tmp_path) as media:
        media.session(notice)
        media.fail_delivery(dict(notice, aircraft_id=aircraft, session_id='old', error='old recording unavailable'))
        media.session(dict(notice, session_id='old'))
        assert media.delivery_status('uav002', 'old')['state'] == 'failed'
        assert media.delivery_status('uav002', 'current')['state'] == 'waiting'
        assert media.sessions['uav002']['session_id'] == 'current'


def test_failure_without_session_needs_one_identifiable_mission(tmp_path):
    """An unbound ticket or several possible owners must not trigger a blanket stop."""
    mission = dict(source_id='gui', mission_sequence=8)
    with receiver(tmp_path) as media:
        for aircraft in ('uav002', 'uav003'):
            media.session(dict(mission, aircraft_id=aircraft, session_id='recording'))
        with pytest.raises(ValueError):
            media.fail_delivery(mission)
        assert set(media.sessions) == {'uav002', 'uav003'}
        media.fail_delivery(dict(mission, aircraft_id='uav002'))
        assert media.store.stopped_sessions == {('uav002', 'recording')}
        assert set(media.sessions) == {'uav003'}

        media.session(dict(aircraft_id='uav001', session_id='initial', source_id='onboard-flight',
                           mission_sequence=0))
        for unbound in (0, '0'):
            with pytest.raises(ValueError):
                media.fail_delivery(dict(aircraft_id='uav001', source_id='onboard-flight',
                                         mission_sequence=unbound))
        assert media.sessions['uav001']['session_id'] == 'initial'


def test_failure_before_notice_keeps_aircraft_scope_and_binds_only_once(tmp_path):
    """Two offline failures with equal tickets remain distinct on disk and after receipt."""
    mission = dict(source_id='gui', mission_sequence=8)
    with receiver(tmp_path) as media:
        for aircraft in ('uav002', 'uav003'):
            media.fail_delivery(dict(mission, aircraft_id=aircraft, error=f'lost {aircraft}'))
    with receiver(tmp_path) as media:
        media.session(dict(mission, aircraft_id='uav001', session_id='other'))
        assert media.delivery_status('uav001', 'other')['state'] == 'waiting'
        for aircraft in ('uav002', 'uav003'):
            media.session(dict(mission, aircraft_id=aircraft, session_id='first'))
            assert media.delivery_status(aircraft, 'first')['error'] == f'lost {aircraft}'
        assert media.store.stopped_sessions == {('uav002', 'first'), ('uav003', 'first')}
    with receiver(tmp_path) as media:
        media.session(dict(mission, aircraft_id='uav002', session_id='second'))
        assert media.delivery_status('uav002', 'first')['state'] == 'failed'
        assert media.delivery_status('uav002', 'second')['state'] == 'waiting'


def test_legacy_failure_already_attached_to_a_session_is_not_reused(tmp_path):
    """An old catalog can contain both the pending failure and its resolved session."""
    failed = dict(aircraft_id='', session_id='', source_id='gui', mission_sequence=8,
                  state='failed', ended_at=1, error='old failure', record_id='')
    catalog = tmp_path / 'ground' / 'sessions.json'
    catalog.parent.mkdir()
    catalog.write_text(json.dumps({
        'mission:gui:8': dict(aircraft_id='', session_id='', delivery=failed),
        'uav002/old': dict(aircraft_id='uav002', session_id='old',
                           delivery=dict(failed, aircraft_id='uav002', session_id='old')),
    }))
    with receiver(tmp_path) as media:
        media.session(dict(aircraft_id='uav003', session_id='new', source_id='gui', mission_sequence=8))
        assert media.delivery_status('uav003', 'new')['state'] == 'waiting'
        assert media.store.stopped_sessions == {('uav002', 'old')}


def test_ready_video_is_not_revoked_by_late_notice_for_a_reused_ticket(tmp_path):
    """A completed delivery and the selected file survive failure of another recording."""
    notice = dict(aircraft_id='uav002', session_id='ready', source_id='gui',
                  mission_sequence=8, action='end')
    with receiver(tmp_path) as media:
        media.session(notice)
        source = tmp_path / 'completed.mp4'
        source.write_bytes(b'finalized recording')
        selected = media.store.register_processed(source, 'uav002', 'ready', metadata=notice)
        media._finalize_uploaded_videos()
        assert media.delivery_status('uav002', 'ready')['state'] == 'ready'
        media.session(dict(notice, session_id='broken'))
        media.fail_delivery(dict(notice, session_id='broken', error='unavailable'))
        media.session(notice)
        result = media.delivery_status('uav002', 'ready')
        assert (result['state'], result['record_id']) == ('ready', selected)
        assert media.store.stopped_sessions == {('uav002', 'broken')}
