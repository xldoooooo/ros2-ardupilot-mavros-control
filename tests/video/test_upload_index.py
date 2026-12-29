"""Exercise upload ownership and invalidation without a database or a transfer worker."""

from video_service.upload_index import UploadIndex


def scan(index, rows, *, keys=None, changes=10, in_transaction=False):
    """Supply storage keys in the same order as the decoded rows."""
    if keys is None:
        keys = [row['id'].encode() for row in rows]
    check = index.check_keys(rows, keys)
    index.rebuild(rows, check, version=7, changes=changes, in_transaction=in_transaction)


def test_notice_and_enqueue_permissions_are_distinct_from_transfer():
    """Retried local registration must not authorize a shared path or an unlabelled archive."""
    local = dict(id='a', aircraft_id='one', session_id='first', path='shared', created_at=1, state='held')
    foreign = dict(local, id='b', aircraft_id='two', session_id='second', created_at=2)
    archive = dict(id='c', session_id='legacy', path='other', created_at=3, state='held')
    index = UploadIndex('one')
    scan(index, [local, foreign, archive])
    assert index.foreign_sessions == {'second'}
    assert index.reserved_sessions(['orphan']) == {'first', 'second', 'legacy', 'orphan'}
    assert index.includes_notice(local) and index.includes_notice(archive)
    assert not index.includes_notice(foreign)
    assert index.matches_upload(local, 'shared', 'first')
    assert not index.matches_upload(foreign, 'shared', 'second')
    assert not index.matches_upload(archive, 'other', 'legacy')
    assert not any(index.authorized(row) for row in (local, foreign, archive))


def test_mismatched_key_isolates_both_ids_without_releasing_a_live_reference():
    """An ambiguous key disables direct lookup. Rollback also invalidates the owner scan."""
    current = dict(id='a', aircraft_id='one', session_id='s', path='clip', created_at=1, state='uploading')
    sibling = dict(current, id='b', created_at=2, state='held')
    deleted = dict(current, created_at=3, state='cache_deleted')
    index = UploadIndex('one')
    scan(index, [current, sibling, deleted], keys=[b'a', b'b', b'bad'])
    assert index.owner_version == 7 and index.lookup_version is None
    assert index.ambiguous_key('a') and index.ambiguous_key('bad')
    assert not index.allows_write(current, recovering=False)
    assert index.allows_write(current, recovering=True)
    assert index.authorized(sibling) and index.shared_source('clip')
    scan(index, [sibling], changes=12, in_transaction=True)
    assert index.owner_version is None and index.lookup_version is None
    assert not index.shared_source('clip')


def test_rebuild_keeps_ownership_when_the_caller_clears_its_key_check():
    """Neither an ambiguous record nor a valid sibling may inherit cleanup permission."""
    broken = dict(id='json', aircraft_id='one', session_id='s', path='clip', created_at=1, state='retained')
    sibling = dict(broken, id='other', created_at=2)
    rows = [broken, sibling]
    index = UploadIndex('one')
    check = index.check_keys(rows, [b'sql', b'other'])
    index.rebuild(rows, check, version=7, changes=10, in_transaction=False)
    check.bad_ids.clear()
    check.unverified_paths.clear()
    assert not index.allows_cleanup(broken) and not index.allows_cleanup(sibling)
    assert index.ambiguous_key('sql') and index.ambiguous_key('json')
    assert not index.authorized(broken) and index.authorized(sibling)


def test_second_start_requires_new_evidence_even_for_the_same_profile():
    """Ordinary progress preserves the fast lookup, a second registration forces a scan."""
    start = dict(id='a', aircraft_id='one', session_id='s', kind='event', event='session_start',
                 created_at=1, state='queued', metadata={'station': 'a'})
    index = UploadIndex('one')
    scan(index, [start])
    updated = dict(start, state='acknowledged')
    index.record_written(updated, new=False)
    index.decision_written()
    assert index.known_changes == 12 and index.owner_version == index.lookup_version == 7
    assert index.owns_event(updated, start)
    assert not index.owns_event(updated, dict(start, metadata={'station': 'b'}))
    later = dict(start, id='b', created_at=2)
    index.record_written(later, new=True)
    assert index.known_changes == 12
    scan(index, [updated, later], changes=13)
    assert not index.owns_event(updated, start)
    assert not index.includes_notice(later) and not index.accepts_decision('s')
