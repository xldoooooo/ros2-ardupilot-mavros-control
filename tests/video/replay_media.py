"""Replay M1 through the aircraft upload summary and the ground delivery scheduler."""

from contextlib import closing
from unittest.mock import Mock

import pytest

from tests.video.support import calibration_file
from video_service.ground_media import GroundMedia
from video_service.media_transfer import UploadQueue


@pytest.mark.parametrize('old_ticket,new_ticket,other_ticket', [
    pytest.param(0, 0, 0, id='unbound'),
    pytest.param(8, 9, 8, id='same-ticket-other-aircraft'),
    pytest.param(8, 9, 10, id='distinct'),
])
def test_missing_original_stops_only_its_own_session(tmp_path, old_ticket, new_ticket, other_ticket):
    """A late failure must spare both the next flight and another aircraft's relay."""
    media = GroundMedia({'root': str(tmp_path / 'ground'),
                         'intrinsics': str(calibration_file(tmp_path))})
    # Automatic recordings share this source and start with no mission binding (ticket 0).
    source = 'delivery-gui' if old_ticket else 'onboard-flight'
    old = dict(aircraft_id='uav002', session_id='old', source_id=source,
               mission_sequence=old_ticket, action='end')
    try:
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
    finally:
        media.close()
        media.store.close()
