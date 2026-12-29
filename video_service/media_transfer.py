"""Persistent aircraft uploads with resumable SSH transfer and ground-confirmed retention."""

from contextlib import contextmanager
import errno
import json
import logging
import os
from pathlib import Path, PurePosixPath
import shlex
import signal
import sqlite3
import subprocess
import threading
import time
import uuid

from .media_store import atomic_json, file_hash, safe_component, safe_media_filename

# A legacy pathname alone cannot establish which original now occupies it.
UNVERIFIED_SOURCE = '旧版缓存缺少原片校验信息或校验不符，已保留文件，请人工核对'
# Progress updates may never substitute another session, aircraft or payload identity.
PROGRESS_FIELDS = {'state', 'attempts', 'retry_at', 'error', 'acknowledged_at', 'size', 'sha256',
                   'source_mtime_ns', 'source_identity'}


class UploadQueue:
    """Run media transfer independently of capture and flight-control lifecycles."""

    def __init__(self, cache_root: Path, aircraft_id: str, ssh_target: str, remote_root: str,
                 retain_seconds: float = 86400, bwlimit_kib: int = 2048):
        """Recover persistent queue entries; callers explicitly start the background worker."""
        self.root = Path(cache_root).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.aircraft_id = safe_component(aircraft_id)
        if not ssh_target or ssh_target.startswith('-') or any(c.isspace() for c in ssh_target):
            raise ValueError('SSH upload target must be a host alias or user@host')
        if not PurePosixPath(remote_root).is_absolute():
            raise ValueError('Ground media root must be an absolute path')
        self.ssh_target = ssh_target
        self.remote_root = str(PurePosixPath(remote_root))
        self.retain_seconds = max(0, float(retain_seconds))
        self.bwlimit_kib = max(0, int(bwlimit_kib))
        self.lock = threading.RLock()
        self.tick_lock = threading.Lock()
        self.stop = threading.Event()
        self.wake = threading.Event()
        self.worker = None
        self.current_process = None
        self._active_record_id = None
        self._active_upload = None
        self.db = sqlite3.connect(self.root / 'uploads.sqlite3', check_same_thread=False)
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.execute('CREATE TABLE IF NOT EXISTS uploads (id TEXT PRIMARY KEY, data TEXT NOT NULL)')
        self.db.execute('CREATE TABLE IF NOT EXISTS delivery (session_id TEXT PRIMARY KEY, state TEXT, error TEXT)')
        self.db.commit()
        for name in ('manifests', 'acks'):
            (self.root / name).mkdir(exist_ok=True)
        self._blocked_sessions = set()
        self._duplicate_starts = set()
        self._unverified_paths = set()
        self._unverified_ids = set()
        self._legacy_mismatches = {}
        for record in self._read_records(check_index=True):
            if record['state'] == 'uploading' and self._can_process(record):
                self._save(record, state='retry', retry_at=0, recovering=True)

    def _identify_owners(self, records):
        """Reuse the verified queue scan. The decision table is keyed only by session."""
        self._source_ids = {}
        self._registered_sessions = set()
        self._unverified_sessions = set()
        starts, duplicates = set(), set()
        for record in records:
            self._track_record(record, loading=True)
            # Each begin() writes one row. Retries update that same ID, while a second
            # start ID can represent an independent flight in pre-reservation queues.
            session = record.get('session_id')
            if (record.get('kind') == 'event' and record.get('event') == 'session_start'
                    and isinstance(session, str) and self._verified_id(record)):
                if session in starts:
                    duplicates.add(session)
                starts.add(session)
        if duplicates - self._duplicate_starts:
            logging.warning('旧媒体队列存在重复开始的航次，已保留原片并暂停这些航次的自动交付和清理')
        self._duplicate_starts = duplicates
        # Do not hash malformed fields before the legacy reader reports the first bad row.
        foreign = {r['session_id'] for r in records if isinstance(r.get('session_id'), str)
                   and r.get('aircraft_id') not in (None, '', self.aircraft_id)}
        self._foreign_sessions = frozenset(foreign)
        # An unlabelled original or event alone is not evidence for the current profile.
        if foreign or any(not r.get('aircraft_id') and (r.get('path') or r.get('event')) for r in records):
            local = {r['session_id'] for r in records if isinstance(r.get('session_id'), str)
                     and r.get('aircraft_id') == self.aircraft_id and self._verified_id(r)}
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

    def _track_record(self, record, *, loading=False):
        """Track registered sessions and every live reference to their originals."""
        if isinstance(record.get('session_id'), str):
            sessions = self._registered_sessions if self._verified_id(record) else self._unverified_sessions
            sessions.add(record['session_id'])
        path, key = record.get('path'), record.get('id')
        if not isinstance(path, str) or not path or not isinstance(key, str):
            return
        if record.get('state') != 'cache_deleted':
            self._source_ids.setdefault(path, set()).add(key)
        elif not loading and path in self._source_ids:
            self._source_ids[path].discard(key)
            if not self._source_ids[path]:
                del self._source_ids[path]

    def _verified_id(self, record):
        """Only a unique, matching storage key can identify an upload for automatic work."""
        key = record.get('id')
        return isinstance(key, str) and key not in self._unverified_ids

    def _can_process(self, record):
        """Keep foreign and ambiguous history readable but out of automatic work."""
        if record.get('aircraft_id') not in (None, '', self.aircraft_id):
            return False
        if not self._blocked_sessions:
            return True
        session, path = record.get('session_id'), record.get('path')
        return not (isinstance(session, str) and session in self._blocked_sessions
                    or isinstance(path, str) and path in self._blocked_paths)

    def _unchanged(self, version):
        """total_changes tracks this connection. data_version covers commits by other queues."""
        return (self.db.total_changes == self._known_changes
                and self.db.execute('PRAGMA data_version').fetchone()[0] == version)

    def _refresh_owners(self, *, with_records=False):
        """An older connection can outlive a profile switch in the same cache."""
        with self.lock:
            if not self._unchanged(self._owner_version):
                return self._read_records(check_index=True)
        if with_records:
            return self.records()

    def _work_records(self):
        """Filter only the worker view. Callers still reserve every historical session ID."""
        return (r for r in self._refresh_owners(with_records=True) if self._authorized(r))

    def _authorized(self, record):
        """Session recovery and automatic transfers require the same evidence."""
        return self._verified_id(record) and self._can_process(record)

    def recovery_events(self):
        """Report event permissions and foreign sessions from one verified database snapshot."""
        with self.lock:
            rows = self._read_records(check_index=True)
            return [(r, self._authorized(r)) for r in rows if r['kind'] == 'event'], self._foreign_sessions

    def owns_event(self, event):
        """A recovered event can change delivery state, but not recording identity or ownership."""
        with self.lock:
            self._refresh_owners()
            row = self.db.execute('SELECT data FROM uploads WHERE id=?', (event['id'],)).fetchone()
            if not row:
                return False
            current = json.loads(row[0])
            return self._authorized(current) and all(current.get(k) == event.get(k) for k in (
                'id', 'session_id', 'aircraft_id', 'kind', 'event', 'metadata', 'created_at'))

    @staticmethod
    def _indexable(record):
        """Queue-generated IDs are ASCII and timestamps can be sorted together."""
        return (isinstance(record, dict) and isinstance(record.get('id'), str)
                and record['id'].isascii() and isinstance(record.get('created_at'), (int, float)))

    @contextmanager
    def _writer(self):
        """Keep identity and delivery checks in the same short transaction as the write."""
        with self.lock:
            if self.db.in_transaction:
                raise RuntimeError('Cannot save an upload in an open transaction')
            if self._owner_version is None:
                self._refresh_owners()
            with self.db:
                self.db.execute('BEGIN IMMEDIATE')
                self._refresh_owners()
                yield

    def _insert(self, record, *, from_event=None, claim_session=False):
        """Register a new ID without replacing any earlier upload or reviving a reserved round."""
        with self._writer():
            if claim_session and record['session_id'] in self.reserved_sessions():
                return False
            if from_event is not None and (
                    from_event['session_id'] != record['session_id'] or not self.owns_event(from_event)):
                return False
            if not self._verified_id(record):
                raise sqlite3.IntegrityError('Ambiguous media record ID')
            self._apply_delivery(record)
            self._write_record(record, new=True)
            return True

    def _matches_snapshot(self, record):
        """Verify the exact attempt, accepting different JSON formatting from older writers."""
        row = self.db.execute('SELECT data FROM uploads WHERE id=?', (record['id'],)).fetchone()
        return row is not None and (row[0] == json.dumps(record, ensure_ascii=False)
                                    or json.loads(row[0]) == record)

    def _save(self, record, *, recovering=False, **changes):
        """Only advance the snapshot that was read before the transfer, ACK or decision."""
        if changes.keys() - PROGRESS_FIELDS:
            raise ValueError('Cannot change an upload identity')
        with self._writer():
            # A restart may reset a canonical uploading row with an ambiguous duplicate,
            # but only when its SQL target still matches the complete original snapshot.
            if not self._authorized(record) and not (
                    recovering and self._can_process(record) and isinstance(record.get('id'), str)):
                return False
            if not self._matches_snapshot(record):
                logging.warning('媒体队列记录已变化，已忽略过期写入：%s', record['id'])
                return False
            updated = dict(record, **changes)
            self._apply_delivery(updated)
            self._write_record(updated)
        record.update(updated)
        return True

    def _apply_delivery(self, record):
        """Let the latest terminal decision override any stale worker snapshot."""
        delivery = self.db.execute('SELECT state, error FROM delivery WHERE session_id=?',
                                   (record['session_id'],)).fetchone()
        if not delivery:
            return None
        if self._verified_id(record) and record['session_id'] not in self._registered_sessions:
            raise RuntimeError(f"已有归属不明的交付决定，不能复用会话号 {record['session_id']}")
        if record['kind'] == 'event' or record['state'] == 'cache_deleted' or not self._can_process(record):
            return None
        if delivery[0] == 'failed':
            record.update(state='needs_attention', error=delivery[1], retry_at=0)
        elif delivery[0] == 'ready' and record['kind'] == 'video':
            record.update(state='retained', error='', retry_at=0,
                          acknowledged_at=record.get('acknowledged_at') or time.time())
        return delivery[0]

    def _write_record(self, record, *, new=False):
        """Write inside the caller's locked transaction, without an implicit intermediate commit."""
        data = json.dumps(record, ensure_ascii=False)
        if new:
            self.db.execute('INSERT INTO uploads VALUES (?, ?)', (record['id'], data))
        else:
            self.db.execute('UPDATE uploads SET data=? WHERE id=?', (data, record['id']))
        # A pre-reservation writer can add a second start even on this connection.
        recheck_start = (new and record.get('event') == 'session_start'
                         and record['session_id'] in self._registered_sessions)
        self._track_record(record)
        # A newly labelled sibling can establish ownership for an unlabelled original.
        if (not recheck_start and self._indexable(record)
                and (not self._blocked_sessions or record['session_id'] not in self._blocked_sessions)):
            self._known_changes += 1

    def records(self, *, for_notice=False):
        """Read all history by default. Legacy notices may include unlabelled summaries only."""
        if not for_notice:
            return self._read_records()
        with self.lock:
            rows = self._read_records(check_index=True)
            notices = []
            for row in rows:
                session = row.get('session_id')
                if not self._verified_id(row) or (isinstance(session, str) and session in self._duplicate_starts):
                    continue
                aircraft = row.get('aircraft_id')
                if aircraft == self.aircraft_id or (not aircraft and session not in self._foreign_sessions):
                    notices.append(row)
            return notices

    def _read_records(self, *, check_index=False):
        """Verify keys at recovery or after untracked writes, without a second full scan."""
        with self.lock:
            if check_index:
                version = self.db.execute('PRAGMA data_version').fetchone()[0]
                changes = self.db.total_changes
                # Unreadable TEXT, BLOB and NULL keys must not override the embedded JSON ID.
                rows = self.db.execute(
                    "SELECT data, CASE WHEN typeof(id)='text' THEN CAST(id AS BLOB) END FROM uploads"
                ).fetchall()
            else:
                rows = self.db.execute('SELECT data FROM uploads').fetchall()
        records = [json.loads(row[0]) for row in rows]
        if check_index:
            # Only called during construction or under the outer queue lock.
            valid, unverified, bad_ids = True, set(), set()
            for row, record in zip(rows, records):
                if self._indexable(record) and record['id'].encode() == row[1]:
                    continue
                valid = False
                # Quarantine both sides of a mismatched mapping, including deleted history.
                if row[1] is not None and row[1].isascii():
                    bad_ids.add(row[1].decode('ascii'))
                if isinstance(record, dict) and isinstance(record.get('id'), str):
                    bad_ids.add(record['id'])
                # Distinct SQL rows can look like one path reference after deduplication by id.
                if isinstance(record, dict) and record.get('state') != 'cache_deleted':
                    path = record.get('path')
                    if isinstance(path, str) and path:
                        unverified.add(path)
        records.sort(key=lambda row: row['created_at'])
        if check_index:
            if ((bad_ids and bad_ids != self._unverified_ids)
                    or (unverified and unverified != self._unverified_paths)):
                logging.warning('媒体队列主键无法核对，已暂停受影响记录的传输、写回和清理')
            self._unverified_ids = bad_ids
            self._unverified_paths = unverified
            self._identify_owners(records)
            # total_changes does not decrease on rollback. Never reuse an uncommitted view.
            self._owner_version = None if self.db.in_transaction else version
            self._index_version = self._owner_version if valid else None
            self._known_changes = changes
        return records

    def _active_record(self):
        """Read the active row afresh, preserving full-scan errors on unverified queues."""
        with self.lock:
            key = self._active_record_id
            valid_key = key is None or (isinstance(key, str) and key.isascii())
            if self._index_version is not None and valid_key:
                row = None
                if key is not None:
                    # Defer UTF-8 decoding until the snapshot is verified. Otherwise a damaged
                    # active row could mask the first unreadable TEXT in the original scan.
                    row = self.db.execute('SELECT CAST(data AS BLOB) FROM uploads WHERE id=?', (key,)).fetchone()
                # Verify after the read so a commit during the lookup is also observed.
                if self._unchanged(self._index_version):
                    return json.loads(row[0]) if row else None
            records = self._read_records(check_index=True)
            return next((record for record in records if record['id'] == key), None)

    def summary(self, session_id=None, *, for_notice=False):
        """Expose small upload snapshots for ground session notices without local paths."""
        rows = []
        for record in self.records(for_notice=for_notice):
            if record['kind'] == 'event' or session_id is not None and record['session_id'] != session_id:
                continue
            row = {key: record.get(key) for key in ('id', 'aircraft_id', 'session_id', 'kind',
                   'state', 'size', 'sha256', 'metadata', 'error', 'created_at', 'acknowledged_at')}
            row['cache_state'] = ('deleted' if record['state'] == 'cache_deleted' else
                                  'retained' if Path(record['path']).is_file() else 'missing')
            rows.append(row)
        return rows

    def enqueue(self, path, kind, session_id, metadata=None, held=False):
        """Persist a finalized file reference quickly; hashing happens on the worker."""
        kind = 'image' if kind == 'photo' else kind
        if kind not in {'image', 'video'}:
            raise ValueError('Upload kind must be image or video')
        path = Path(path).resolve()
        if not path.is_file():
            raise FileNotFoundError(path)
        # A new recorder can reuse the name before its own queue entry is committed.
        source = path.stat()
        session_id = safe_component(session_id)
        with self.lock:
            # Repeated enqueue of the same finalized pathname is one business file.
            for record in self._refresh_owners(with_records=True):
                if (self._verified_id(record) and record.get('path') == str(path)
                        and record['session_id'] == session_id and record['state'] != 'cache_deleted'
                        and (record.get('aircraft_id') == self.aircraft_id or self._can_process(record))):
                    return record['id']
            if str(path) in self._blocked_paths:
                logging.warning('媒体路径与其他飞机的记录冲突，暂停该文件的传输和清理：%s', path)
            record_id = uuid.uuid4().hex
            self._insert(dict(id=record_id, aircraft_id=self.aircraft_id, session_id=session_id,
                              kind=kind, path=str(path), metadata=metadata or {}, state='held' if held else 'queued',
                              created_at=time.time(), attempts=0, retry_at=0, error='',
                              size=source.st_size, source_mtime_ns=source.st_mtime_ns,
                              source_identity=self._source_identity(source), sha256='', acknowledged_at=None))
        self.wake.set()
        return record_id

    def hold_pending_videos(self):
        """Require a fresh ground decision for originals recovered by the onboard service."""
        for record in self._work_records():
            if record['kind'] == 'video' and record['state'] in {'queued', 'retry', 'uploading', 'awaiting_ack'}:
                self._save(record, state='held', retry_at=0)

    def unavailable_video(self, session_id, metadata=None):
        """Persist a missing-source placeholder until ground decides whether fallback is needed."""
        self._insert(dict(id=uuid.uuid4().hex, aircraft_id=self.aircraft_id,
                          session_id=safe_component(session_id), kind='video', path='',
                          metadata=metadata or {}, state='held', created_at=time.time(),
                          attempts=0, retry_at=0, error='', size=0, sha256='', acknowledged_at=None))

    def reserved_sessions(self):
        """Keep new rounds distinct from uploads and any unbound legacy decisions."""
        with self.lock:
            self._refresh_owners()
            decisions = self.db.execute('SELECT session_id FROM delivery')
            return self._registered_sessions.union(self._unverified_sessions, (row[0] for row in decisions))

    def delivery_sessions(self):
        """Return unfinished video sessions, newest first, without polling historical deliveries."""
        with self.lock:
            decisions = dict(self.db.execute('SELECT session_id, state FROM delivery').fetchall())
            pending = {}
            for record in self._work_records():
                if record['kind'] != 'video' or decisions.get(record['session_id']) == 'ready':
                    continue
                unfinished = record['state'] in {'held', 'queued', 'retry', 'uploading',
                                                  'awaiting_ack', 'needs_attention'}
                awaiting_decision = (record['state'] == 'acknowledged'
                                     and decisions.get(record['session_id']) in {'waiting', 'fallback', 'uploading'})
                if unfinished or awaiting_decision:
                    pending[record['session_id']] = record['created_at']
        return sorted(pending, key=pending.get, reverse=True)

    def set_delivery(self, session_id, state, reason='', *, failed_upload=None):
        """Persist delivery decisions and stop only the affected session's active transfer."""
        # Ground FTP publication is pending. Only fallback releases a held original.
        if state not in {'waiting', 'fallback', 'uploading', 'ready', 'failed'}:
            raise ValueError(f'Unknown video delivery state: {state}')
        with self.lock:
            if self.db.in_transaction:
                raise RuntimeError('Cannot apply a delivery decision in an open transaction')
            with self.db:
                # Both the previous decision and the session owner can change on another connection.
                self.db.execute('BEGIN IMMEDIATE')
                previous = self.db.execute('SELECT state FROM delivery WHERE session_id=?',
                                           (session_id,)).fetchone()
                # Local and ground terminal decisions never resume work after a restart.
                if previous and previous[0] in {'ready', 'failed'}:
                    return
                self._refresh_owners()
                if failed_upload is not None and (
                        failed_upload['session_id'] != session_id or not self._authorized(failed_upload)
                        or not self._matches_snapshot(failed_upload)):
                    return
                if session_id in self._blocked_sessions:
                    return
                if session_id not in self._registered_sessions:
                    logging.warning('没有对应的队列记录，已忽略交付决定：%s', session_id)
                    return
                self.db.execute('INSERT OR REPLACE INTO delivery VALUES (?, ?, ?)',
                                (session_id, state, str(reason)))
                self._known_changes += 1
            if state == 'failed':
                logging.error('Media delivery stopped: session=%s reason=%s', session_id, reason)
            for record in self._work_records():
                if record['session_id'] != session_id or record['kind'] == 'event':
                    continue
                if state == 'fallback' and record['kind'] == 'video' and record['state'] == 'held':
                    self._save(record, state='queued', retry_at=0)
                else:
                    self._save(record)
            active = self._active_record()
            should_stop = (active and self._authorized(active)
                           and active['session_id'] == session_id and
                           (state == 'failed' or state == 'ready' and active['kind'] == 'video'))
            if should_stop and self.current_process and self.current_process.poll() is None:
                self._stop_process(self.current_process)
        self.wake.set()

    def _check_active(self, *, transferring=False):
        """Observe persisted cancellation before launching commands or publishing a manifest."""
        if self.stop.is_set():
            raise RuntimeError('Upload queue is stopping')
        if self._active_record_id:
            active = self._active_record()
            if active and active['state'] in {'needs_attention', 'retained', 'cache_deleted'}:
                raise RuntimeError('Session media upload stopped by delivery decision')
            if transferring and self._active_record_id in self._unverified_ids:
                raise RuntimeError('Media upload blocked by ambiguous storage key')
            if active and not self._can_process(active):
                raise RuntimeError('Active media does not belong exclusively to this aircraft')
            if transferring and self._active_upload is not None and active != self._active_upload:
                raise RuntimeError('Media upload changed during transfer')

    @staticmethod
    def _needs_attention(error):
        """Separate actionable configuration/source faults from recoverable network failures."""
        if isinstance(error, OSError) and error.errno in {errno.ENOENT, errno.EACCES, errno.EPERM,
                                                       errno.ENOSPC, errno.EROFS, errno.ENOTDIR}:
            return True
        message = str(error).lower()
        return any(text in message for text in (
            'permission denied', 'authentication failed', 'host key verification failed',
            'no space left on device', 'disk quota exceeded', 'read-only file system',
            'no such file or directory', 'not a directory', 'bad configuration option',
            'unknown option', 'identity file', 'source changed', 'media changed'))

    def enqueue_event(self, event, session_id, metadata=None, *, from_event=None, claim_session=False):
        """Persist a session notification through the same atomic manifest protocol."""
        record_id = uuid.uuid4().hex
        record = dict(id=record_id, aircraft_id=self.aircraft_id,
                      session_id=safe_component(session_id), kind='event', event=str(event),
                      path='', metadata=metadata or {}, state='queued', created_at=time.time(),
                      attempts=0, retry_at=0, error='', size=0, sha256='', acknowledged_at=None)
        if not self._insert(record, from_event=from_event, claim_session=claim_session):
            return None
        self.wake.set()
        return record_id

    def _run(self, args, timeout=900):
        """Run a bounded transfer command, allowing close to terminate its child."""
        with self.lock:
            self._check_active(transferring=True)
            process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                       text=True, start_new_session=True)
            self.current_process = process
        try:
            _, error = process.communicate(timeout=timeout)
            if process.returncode:
                raise OSError(error.strip() or f'{args[0]} exited {process.returncode}')
        except subprocess.TimeoutExpired:
            self._stop_process(process, force=True)
            process.communicate()
            raise OSError(f'{args[0]} timed out') from None
        finally:
            self.current_process = None

    @staticmethod
    def _stop_process(process, force=False):
        """Stop the transfer group so rsync cannot leave an SSH child uploading."""
        try:
            os.killpg(process.pid, signal.SIGKILL if force else signal.SIGTERM)
        except ProcessLookupError:
            pass

    def _ssh(self, command):
        """Execute an SSH command without interactive password prompts."""
        self._run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10',
                   '-o', 'ServerAliveInterval=15', '-o', 'ServerAliveCountMax=3',
                   self.ssh_target, command], timeout=60)

    def _rsync(self, source, destination):
        """Resume partial copies while limiting the aircraft's upload bandwidth."""
        # Checksum comparison also repairs a same-size corrupt receiver file on retry.
        args = ['rsync', '-rs', '--partial', '--checksum', '--timeout=60',
                '-e', 'ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=15 -o ServerAliveCountMax=3']
        if self.bwlimit_kib:
            args.append(f'--bwlimit={self.bwlimit_kib}')
        self._run(args + ['--', str(source), str(destination)])

    def _remote(self, *parts):
        """Build a configured remote pathname from validated identity components."""
        return str(PurePosixPath(self.remote_root).joinpath(*parts))

    @staticmethod
    def _source_identity(info):
        """A replacement can preserve size and mtime. ctime also covers in-place overwrites."""
        return [info.st_dev, info.st_ino, info.st_ctime_ns]

    def _expected_source(self, record):
        """Verify pre-identity uploads by their saved digest, outside any queue transaction."""
        if 'source_identity' in record or not record.get('sha256'):
            return record.get('source_identity')
        source = Path(record['path'])
        info = source.stat()
        if info.st_size != record['size'] or info.st_mtime_ns != record.get('source_mtime_ns'):
            return None
        identity = self._source_identity(info)
        # A changed, expired video must not be rehashed every two seconds.
        evidence = (identity, record['sha256'])
        if self._legacy_mismatches.get(record['id']) == evidence:
            return None
        if file_hash(source) != record['sha256']:
            self._legacy_mismatches[record['id']] = evidence
            return None
        self._legacy_mismatches.pop(record['id'], None)
        return identity

    @classmethod
    def _verify_source(cls, record, info, identity):
        """Recheck the verified file immediately before use, including after a legacy hash."""
        if not identity:
            raise OSError(UNVERIFIED_SOURCE)
        if (info.st_size != record['size'] or info.st_mtime_ns != record.get('source_mtime_ns')
                or cls._source_identity(info) != identity):
            if record.get('sha256'):
                raise OSError('Finalized upload source changed after its first attempt')
            raise OSError('Finalized upload source changed after enqueue')

    def _upload(self, record):
        """Copy the complete payload first and publish its manifest with remote rename."""
        if not self._authorized(record):
            raise RuntimeError('Media does not belong exclusively to this aircraft')
        if not self._save(record, state='uploading', attempts=record['attempts'] + 1, error=''):
            return
        self._check_active(transferring=True)
        if record['kind'] != 'event':
            if not record['path'] or not Path(record['path']).is_file():
                raise FileNotFoundError(errno.ENOENT, 'Aircraft original/source is unavailable', record['path'])
            identity = self._expected_source(record)
            if not identity:
                self._save(record, state='needs_attention', error=UNVERIFIED_SOURCE, retry_at=0)
                return
        inbox = self._remote('inbox', self.aircraft_id)
        ack = self._remote('ack', self.aircraft_id)
        self._ssh(f'mkdir -p -- {shlex.quote(inbox)} {shlex.quote(ack)}')
        # A legacy row can be sent without writing inferred ownership back to SQLite.
        labelled = record if record.get('aircraft_id') else dict(record, aircraft_id=self.aircraft_id)
        manifest = {key: labelled[key] for key in ('id', 'aircraft_id', 'session_id', 'kind',
                                                  'metadata', 'created_at')}
        if record['kind'] == 'event':
            manifest['event'] = record['event']
        else:
            source = Path(record['path'])
            before = source.stat()
            self._verify_source(record, before, identity)
            sha256 = record['sha256'] or file_hash(source)
            after = source.stat()
            if (before.st_size != after.st_size or before.st_mtime_ns != after.st_mtime_ns
                    or self._source_identity(before) != self._source_identity(after)):
                raise OSError('Media changed while hashing; enqueue only finalized files')
            filename = record['id'] + source.suffix.lower()
            safe_component(filename)
            if not self._save(record, size=after.st_size, sha256=sha256,
                              source_mtime_ns=after.st_mtime_ns, source_identity=identity):
                return
            manifest.update(size=record['size'], sha256=sha256, filename=filename,
                            original_filename=safe_media_filename(source.name))
            self._rsync(source, f'{self.ssh_target}:{inbox}/{filename}')
            final = source.stat()
            if (final.st_size != after.st_size or final.st_mtime_ns != after.st_mtime_ns
                    or self._source_identity(final) != self._source_identity(after)):
                raise OSError('Media changed during upload; manifest withheld')
        local = self.root / 'manifests' / (record['id'] + '.json')
        self._check_active(transferring=True)
        atomic_json(local, manifest)
        remote = f'{inbox}/{record["id"]}.json'
        self._rsync(local, f'{self.ssh_target}:{remote}.tmp')
        self._ssh(f'mv -f -- {shlex.quote(remote + ".tmp")} {shlex.quote(remote)}')
        self._save(record, state='awaiting_ack', error='', retry_at=time.time() + 30)

    def _read_acks(self):
        """Pull small ground receipts and start retention only after a matching ACK."""
        waiting = [row for row in self._work_records() if row['state'] == 'awaiting_ack']
        if not waiting:
            return
        remote = self._remote('ack', self.aircraft_id) + '/'
        try:
            # Do not interpret a receipt cached before ground capacity eviction as a fresh ACK.
            for record in waiting:
                (self.root / 'acks' / (record['id'] + '.json')).unlink(missing_ok=True)
            self._rsync(f'{self.ssh_target}:{remote}', str(self.root / 'acks') + '/')
        except (OSError, RuntimeError) as error:
            for record in waiting:
                self._save(record, error=f'Ground acknowledgement unavailable: {error}')
            return
        for record in waiting:
            path = self.root / 'acks' / (record['id'] + '.json')
            try:
                ack = json.loads(path.read_text())
                if (ack['id'] != record['id'] or ack.get('sha256', '') != record['sha256']
                        or int(ack.get('size', 0)) != record['size']):
                    raise ValueError('Ground acknowledgement does not match original')
                self._save(record, state='acknowledged', acknowledged_at=time.time(), error='')
            except FileNotFoundError:
                continue
            except (ValueError, KeyError, TypeError, OSError) as error:
                self._save(record, error=str(error))

    def _cleanup(self):
        """Delete originals only after ground delivery or upload ACK and configured retention."""
        for record in self._work_records():
            if (record['state'] not in {'acknowledged', 'retained'}
                    or time.time() - record['acknowledged_at'] < self.retain_seconds):
                continue
            if self._delete_if_current(record) and record['kind'] != 'event':
                self.enqueue_event('cache_deleted', record['session_id'], {'record_id': record['id']})

    def _delete_if_current(self, record):
        """Reserve the SQLite writer only for the final recheck, unlink and record update."""
        with self.lock:
            if self.db.in_transaction:
                return False
        issue = ''
        try:
            identity = self._expected_source(record) if record['path'] else None
        except OSError as error:
            issue = str(error)
            identity = None
        with self.lock:
            # Never commit a caller's transaction. A rollback cannot restore an unlinked file.
            if self.db.in_transaction:
                return False
            if self._owner_version is None:
                # Rebuild once outside the write transaction, not once per expired original.
                self._refresh_owners()
            with self.db:
                self.db.execute('BEGIN IMMEDIATE')
                self._refresh_owners()
                if not self._authorized(record) or record.get('path') in self._unverified_paths:
                    return False
                row = self.db.execute('SELECT data FROM uploads WHERE id=?', (record['id'],)).fetchone()
                if not row or json.loads(row[0]) != record:
                    return False
                previous_error = record.get('error')
                try:
                    if record['path']:
                        # Earlier releases could persist an ACK after a terminal failure.
                        decision = self._apply_delivery(record)
                        if decision == 'failed':
                            self._write_record(record)
                            return False
                        if record['state'] == 'retained' and decision != 'ready':
                            raise OSError('缺少有效的地面交付确认，已保留原片')
                        if len(self._source_ids.get(record['path'], ())) > 1:
                            raise OSError('另有媒体记录引用同一路径，已保留原片')
                        source = Path(record['path'])
                        info = source.stat()
                        if issue:
                            raise OSError(issue)
                        self._verify_source(record, info, identity)
                        source.unlink(missing_ok=True)
                except FileNotFoundError:
                    pass
                except OSError as error:
                    message = f'Cannot clean acknowledged cache: {error}'
                    if previous_error != message:
                        record['error'] = message
                        self._write_record(record)
                    return False
                record.update(state='cache_deleted', error='')
                self._write_record(record)
                return True

    def tick(self):
        """Perform one transfer iteration; run this on a worker, never a capture callback."""
        if not self.tick_lock.acquire(blocking=False):
            return
        try:
            self._read_acks()
            self._cleanup()
            for record in self._work_records():
                if record['state'] == 'awaiting_ack' and record['retry_at'] <= time.time():
                    self._save(record, state='retry', retry_at=0)
            ready = [row for row in self._work_records() if row['state'] in {'queued', 'retry'}
                     and row['retry_at'] <= time.time()]
            ready.sort(key=lambda row: (0 if row['kind'] == 'event' else 1 if row['kind'] in {'image', 'photo'} else 2,
                                        row['created_at']))
            if ready and not self.stop.is_set():
                record = ready[0]
                self._active_record_id = record['id']
                self._active_upload = record
                try:
                    self._upload(record)
                except (OSError, ValueError, RuntimeError) as error:
                    if not self._can_process(record):
                        return
                    if record['kind'] != 'event' and self._needs_attention(error):
                        self.set_delivery(record['session_id'], 'failed', str(error), failed_upload=record)
                    else:
                        self._save(record, state='retry', error=str(error),
                                   retry_at=time.time() + min(300, 2 ** min(record['attempts'], 8)))
                finally:
                    self._active_record_id = None
                    self._active_upload = None
        finally:
            self.tick_lock.release()

    def _loop(self):
        """Keep asynchronous work and network errors away from flight callbacks."""
        while not self.stop.is_set():
            try:
                self.tick()
            except Exception as error:
                # A visible worker error must not terminate the independent media worker.
                print(f'Media upload worker: {error}', flush=True)
            self.wake.wait(2)
            self.wake.clear()

    def start(self):
        """Start the single background transfer worker idempotently."""
        if self.worker and self.worker.is_alive():
            return
        self.stop.clear()
        self.worker = threading.Thread(target=self._loop, name='media-upload', daemon=True)
        self.worker.start()

    def close(self):
        """Stop pending network activity and close SQLite after the worker exits."""
        self.stop.set()
        self.wake.set()
        process = self.current_process
        if process and process.poll() is None:
            self._stop_process(process)
        if self.worker:
            self.worker.join(timeout=5)
        if not self.worker or not self.worker.is_alive():
            with self.lock:
                self.db.close()
