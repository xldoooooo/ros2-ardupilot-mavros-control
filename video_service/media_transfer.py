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
from .upload_index import UploadIndex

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
        self._index = UploadIndex(self.aircraft_id)
        # Only cache notice decisions, never the media metadata or mutable rows.
        self._notice_revision = None
        self._all_visible = False
        self._notice_error = ''
        self._legacy_mismatches = {}
        for record in self._read_records(check_index=True):
            if record['state'] == 'uploading' and self._index.profile_allows(record):
                self._save(record, state='retry', retry_at=0, recovering=True)

    def _unchanged(self, version):
        """total_changes tracks this connection. data_version covers commits by other queues."""
        return (self.db.total_changes == self._index.known_changes
                and self.db.execute('PRAGMA data_version').fetchone()[0] == version)

    def _refresh_owners(self, *, with_records=False):
        """An older connection can outlive a profile switch in the same cache."""
        with self.lock:
            if not self._unchanged(self._index.owner_version):
                return self._read_records(check_index=True)
        if with_records:
            return self.records()

    def _work_records(self):
        """Filter only the worker view. Callers still reserve every historical session ID."""
        return (r for r in self._refresh_owners(with_records=True) if self._index.authorized(r))

    def recovery_events(self):
        """Report event permissions and foreign sessions from one verified database snapshot."""
        with self.lock:
            rows = self._read_records(check_index=True)
            events = [(r, self._index.authorized(r)) for r in rows if r['kind'] == 'event']
            return events, self._index.foreign_sessions

    def owns_event(self, event):
        """A recovered event can change delivery state, but not recording identity or ownership."""
        with self.lock:
            self._refresh_owners()
            row = self.db.execute('SELECT data FROM uploads WHERE id=?', (event['id'],)).fetchone()
            if not row:
                return False
            current = json.loads(row[0])
            return self._index.owns_event(current, event)

    @contextmanager
    def _writer(self):
        """Keep identity and delivery checks in the same short transaction as the write."""
        with self.lock:
            if self.db.in_transaction:
                raise RuntimeError('Cannot save an upload in an open transaction')
            if self._index.owner_version is None:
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
            if not self._index.verified_id(record):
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
            if not self._index.allows_write(record, recovering=recovering):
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
        if self._index.verified_id(record) and not self._index.registered(record['session_id']):
            raise RuntimeError(f"已有归属不明的交付决定，不能复用会话号 {record['session_id']}")
        if record['kind'] == 'event' or record['state'] == 'cache_deleted' or not self._index.profile_allows(record):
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
        self._index.record_written(record, new=new)

    def _notices_current(self):
        """Only reuse a complete scan of the same committed local and external revisions."""
        return (not self.db.in_transaction
                and self._notice_revision == (self.db.total_changes, self._index.owner_version)
                and self._index.owner_version is not None and self._unchanged(self._index.owner_version))

    def first_notice_error(self):
        """Keep the one-second error poll independent of the length of an unchanged history."""
        with self.lock:
            if not self._notices_current():
                self.records(for_notice=True)
            return self._notice_error

    def records(self, *, for_notice=False):
        """Read all history by default. Legacy notices may include unlabelled summaries only."""
        if not for_notice:
            return self._read_records()
        with self.lock:
            if self._all_visible and self._notices_current():
                rows = self._read_records()
                # A second connection can change ownership during SELECT.
                if self._notices_current():
                    return rows
            rows = self._read_records(check_index=True)
            visible = [row for row in rows if self._index.includes_notice(row)]
            self._notice_error = next((str(r['error']) for r in visible if r.get('error')), '')
            self._all_visible = len(visible) == len(rows)
            self._notice_revision = (self._index.known_changes, self._index.owner_version)
            return visible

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
            check = self._index.check_keys(records, (row[1] for row in rows))
        records.sort(key=lambda row: row['created_at'])
        if check_index:
            # Only called during construction or under the outer queue lock.
            self._index.rebuild(records, check, version=version, changes=changes,
                                in_transaction=self.db.in_transaction)
        return records

    def _active_record(self):
        """Read the active row afresh, preserving full-scan errors on unverified queues."""
        with self.lock:
            key = self._active_record_id
            valid_key = key is None or (isinstance(key, str) and key.isascii())
            if self._index.lookup_version is not None and valid_key:
                row = None
                if key is not None:
                    # Defer UTF-8 decoding until the snapshot is verified. Otherwise a damaged
                    # active row could mask the first unreadable TEXT in the original scan.
                    row = self.db.execute('SELECT CAST(data AS BLOB) FROM uploads WHERE id=?', (key,)).fetchone()
                # Verify after the read so a commit during the lookup is also observed.
                if self._unchanged(self._index.lookup_version):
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
                if self._index.matches_upload(record, str(path), session_id):
                    return record['id']
            if self._index.blocked_path(str(path)):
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
            return self._index.reserved_sessions(row[0] for row in decisions)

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

    def set_delivery(self, session_id, state, reason='', *, failed_upload=None, decision=None):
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
                        failed_upload['session_id'] != session_id or not self._index.authorized(failed_upload)
                        or not self._matches_snapshot(failed_upload)):
                    return
                if not self._index.accepts_decision(
                        session_id, decision=decision, local_failure=failed_upload is not None and state == 'failed'):
                    return
                self.db.execute('INSERT OR REPLACE INTO delivery VALUES (?, ?, ?)',
                                (session_id, state, str(reason)))
                self._index.decision_written()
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
            should_stop = (active and self._index.authorized(active)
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
            if transferring and self._index.ambiguous_key(self._active_record_id):
                raise RuntimeError('Media upload blocked by ambiguous storage key')
            if active and not self._index.profile_allows(active):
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
        if not self._index.authorized(record):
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
            if self._index.owner_version is None:
                # Rebuild once outside the write transaction, not once per expired original.
                self._refresh_owners()
            with self.db:
                self.db.execute('BEGIN IMMEDIATE')
                self._refresh_owners()
                if not self._index.allows_cleanup(record):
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
                        if self._index.shared_source(record['path']):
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
                    if not self._index.profile_allows(record):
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
