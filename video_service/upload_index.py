"""Verify upload ownership and cache the evidence for one aircraft's queue.

The queue supplies decoded rows and storage keys under its lock. This index never
opens files, reads SQLite or keeps references to the uploads themselves.
"""

from __future__ import annotations

import logging
from typing import NamedTuple


class KeyCheck(NamedTuple):
    """Keep key errors provisional until sorting succeeds in the legacy reader."""

    lookup_safe: bool
    bad_ids: set[str]
    unverified_paths: set[str]


class UploadIndex:
    """Track session claims, ambiguous keys and files shared by live records."""

    def __init__(self, aircraft_id):
        """Bind the profile at queue startup. Call rebuild before the first lookup."""
        self.aircraft_id = aircraft_id
        self._blocked_sessions = set()
        self._duplicate_starts = set()
        self._unverified_paths = frozenset()
        self._unverified_ids = frozenset()

    @staticmethod
    def _indexable(record):
        """Queue-generated IDs are ASCII and timestamps can be sorted together."""
        return (isinstance(record, dict) and isinstance(record.get('id'), str)
                and record['id'].isascii() and isinstance(record.get('created_at'), (int, float)))

    @classmethod
    def check_keys(cls, records, keys):
        """Pair JSON IDs with raw storage keys before creation-time sorting separates them."""
        valid, unverified, bad_ids = True, set(), set()
        for record, key in zip(records, keys):
            if cls._indexable(record) and record['id'].encode() == key:
                continue
            valid = False
            # Quarantine both sides of a mismatched mapping, including deleted history.
            if key is not None and key.isascii():
                bad_ids.add(key.decode('ascii'))
            if isinstance(record, dict) and isinstance(record.get('id'), str):
                bad_ids.add(record['id'])
            # Separate rows can look like one path reference after deduplication by ID.
            if isinstance(record, dict) and record.get('state') != 'cache_deleted':
                path = record.get('path')
                if isinstance(path, str) and path:
                    unverified.add(path)
        return KeyCheck(valid, bad_ids, unverified)

    def rebuild(self, records, check: KeyCheck, *, version, changes, in_transaction):
        """Publish one complete, sorted scan. A rollback cannot undo total_changes."""
        # The caller owns the temporary sets. Its later edits must not release a protected file.
        bad_ids = frozenset(check.bad_ids)
        unverified_paths = frozenset(check.unverified_paths)
        if ((bad_ids and bad_ids != self._unverified_ids)
                or (unverified_paths and unverified_paths != self._unverified_paths)):
            logging.warning('媒体队列主键无法核对，已暂停受影响记录的传输、写回和清理')
        self._unverified_ids = bad_ids
        self._unverified_paths = unverified_paths
        self._identify_owners(records)
        # An uncommitted view is usable now but must never be reused after a rollback.
        self.owner_version = None if in_transaction else version
        self.lookup_version = self.owner_version if check.lookup_safe else None
        self.known_changes = changes

    def _identify_owners(self, records):
        """Reuse the verified queue scan. The decision table is keyed only by session."""
        self._source_ids = {}
        self._video_missions = {}
        self._registered_sessions = set()
        self._unverified_sessions = set()
        starts, duplicates = set(), set()
        for record in records:
            self._track_record(record, loading=True)
            # Each begin() writes one row. Retries update that same ID, while a second
            # start ID can represent an independent flight in pre-reservation queues.
            session = record.get('session_id')
            if (record.get('kind') == 'event' and record.get('event') == 'session_start'
                    and isinstance(session, str) and self.verified_id(record)):
                if session in starts:
                    duplicates.add(session)
                starts.add(session)
        if duplicates - self._duplicate_starts:
            logging.warning('旧媒体队列存在重复开始的航次，已保留原片并暂停这些航次的自动交付和清理')
        self._duplicate_starts = duplicates
        # Do not hash malformed fields before the legacy reader reports the first bad row.
        foreign = {r['session_id'] for r in records if isinstance(r.get('session_id'), str)
                   and r.get('aircraft_id') not in (None, '', self.aircraft_id)}
        self.foreign_sessions = frozenset(foreign)
        # An unlabelled original or event alone is not evidence for the current profile.
        if foreign or any(not r.get('aircraft_id') and (r.get('path') or r.get('event')) for r in records):
            local = {r['session_id'] for r in records if isinstance(r.get('session_id'), str)
                     and r.get('aircraft_id') == self.aircraft_id and self.verified_id(r)}
            foreign.update(self._registered_sessions - local)
        blocked = foreign | duplicates
        if not blocked:
            # A single profile needs no session/path index. Do not pre-empt legacy row errors.
            self._blocked_sessions = set()
            self._blocked_paths = set()
            return
        if foreign - self._blocked_sessions:
            logging.warning('媒体缓存有外机或归属不明的会话，已暂停这些会话的传输和清理')
        self._blocked_sessions = blocked
        # enqueue() stores resolved paths. A new recording may reuse an older profile's
        # filename before that profile's retention timer expires.
        self._blocked_paths = {r['path'] for r in records if isinstance(r.get('session_id'), str)
                               and r['session_id'] in blocked and isinstance(r.get('path'), str)
                               and r['path'] and r.get('state') != 'cache_deleted'}

    @staticmethod
    def _video_mission(metadata):
        """Empty means legacy. Unknown or incomplete generation evidence cannot release an original."""
        if not isinstance(metadata, dict):
            return None
        generation = metadata.get('lease_generation', 0)
        if type(generation) is not int or not 0 <= generation < 2**64:
            return None
        if not generation:
            return ()
        source, ticket = metadata.get('source_id'), metadata.get('mission_sequence')
        if not isinstance(source, str) or not source or type(ticket) is not int or ticket <= 0:
            return None
        return source, ticket, generation

    def _track_record(self, record, *, loading=False):
        """Track registered sessions and every live reference to their originals."""
        if isinstance(record.get('session_id'), str):
            sessions = self._registered_sessions if self.verified_id(record) else self._unverified_sessions
            sessions.add(record['session_id'])
            if record.get('kind') == 'video':
                session = record['session_id']
                mission = self._video_mission(record.get('metadata', {})) if self.verified_id(record) else None
                if self._video_missions.setdefault(session, mission) != mission:
                    self._video_missions[session] = None
        path, key = record.get('path'), record.get('id')
        if not isinstance(path, str) or not path or not isinstance(key, str):
            return
        if record.get('state') != 'cache_deleted':
            self._source_ids.setdefault(path, set()).add(key)
        elif not loading and path in self._source_ids:
            self._source_ids[path].discard(key)
            if not self._source_ids[path]:
                del self._source_ids[path]

    def record_written(self, record, *, new):
        """Advance the local change count only if no ownership evidence needs a fresh scan."""
        # A pre-reservation writer can add a second start even on this connection.
        recheck_start = (new and record.get('event') == 'session_start'
                         and self.registered(record['session_id']))
        self._track_record(record)
        # A newly labelled sibling can establish ownership for an unlabelled original.
        if (not recheck_start and self._indexable(record)
                and (not self._blocked_sessions or record['session_id'] not in self._blocked_sessions)):
            self.known_changes += 1

    def decision_written(self):
        """A delivery update cannot change an upload's ownership."""
        self.known_changes += 1

    def verified_id(self, record):
        """Only a unique, matching storage key can identify an upload for automatic work."""
        key = record.get('id')
        return isinstance(key, str) and key not in self._unverified_ids

    def profile_allows(self, record):
        """Check profile, round and path only. A worker must also verify the storage key."""
        if record.get('aircraft_id') not in (None, '', self.aircraft_id):
            return False
        if not self._blocked_sessions:
            return True
        session, path = record.get('session_id'), record.get('path')
        return not (isinstance(session, str) and session in self._blocked_sessions
                    or isinstance(path, str) and self.blocked_path(path))

    def authorized(self, record):
        """Session recovery and automatic transfers require the same evidence."""
        return self.verified_id(record) and self.profile_allows(record)

    def allows_write(self, record, *, recovering):
        """Recovery alone may reset a canonical upload despite a duplicate embedded ID."""
        return self.authorized(record) or (
            recovering and self.profile_allows(record) and isinstance(record.get('id'), str))

    def matches_upload(self, record, path, session_id):
        """A blocked local upload may still be the same file when enqueue is retried."""
        return (self.verified_id(record) and record.get('path') == path
                and record['session_id'] == session_id and record['state'] != 'cache_deleted'
                and (record.get('aircraft_id') == self.aircraft_id or self.profile_allows(record)))

    def includes_notice(self, record):
        """Legacy summaries may be shown without granting automatic transfer privileges."""
        session = record.get('session_id')
        if not self.verified_id(record) or (isinstance(session, str) and session in self._duplicate_starts):
            return False
        aircraft = record.get('aircraft_id')
        return aircraft == self.aircraft_id or (not aircraft and session not in self.foreign_sessions)

    def owns_event(self, current, event):
        """Progress may change after recovery, but not the recorded event identity."""
        return self.authorized(current) and all(current.get(k) == event.get(k) for k in (
            'id', 'session_id', 'aircraft_id', 'kind', 'event', 'metadata', 'created_at'))

    def reserved_sessions(self, decisions):
        """Reserve even unverifiable sessions and orphaned legacy decisions."""
        return self._registered_sessions.union(self._unverified_sessions, decisions)

    def registered(self, session_id):
        return session_id in self._registered_sessions

    def accepts_decision(self, session_id, *, decision=None, local_failure=False):
        """Only a registered, unambiguous session can receive a delivery decision."""
        if session_id in self._blocked_sessions:
            return False
        if not self.registered(session_id):
            logging.warning('没有对应的队列记录，已忽略交付决定：%s', session_id)
            return False
        if local_failure:
            return True  # The caller already verified the failed upload in this transaction.
        mission = self._video_missions.get(session_id, ())
        evidence = {} if decision is None else decision
        if (mission is None or mission != self._video_mission(evidence)
                or evidence.get('aircraft_id', self.aircraft_id) != self.aircraft_id
                or evidence.get('session_id', session_id) != session_id):
            raise ValueError(f'地面交付决定与原片任务不一致，已保留原片：{session_id}')
        return True

    def ambiguous_key(self, key):
        return key in self._unverified_ids

    def blocked_path(self, path):
        return path in self._blocked_paths

    def allows_cleanup(self, record):
        """A duplicate key can conceal another live reference to the same original."""
        return self.authorized(record) and record.get('path') not in self._unverified_paths

    def shared_source(self, path):
        return len(self._source_ids.get(path, ())) > 1
