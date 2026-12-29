"""Independent ground media API, corrected-stream recording and read-only FTP service."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import fcntl
import errno
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import math
import os
from pathlib import Path
import re
import select
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Literal, NamedTuple
import uuid
from urllib.parse import parse_qs, quote, urlparse
from urllib.request import urlopen

# Resolve the source checkout even when launched directly by systemd.
PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
from video_service.media_store import MediaStore, atomic_json, safe_component
from video_service.camera_app.relay_status import status_path
from video_service.relay_config import gpu_arguments, project_path
from video_service.public_stream import PublicStreamRelay
from video_service.remote_ftp import RemoteFTP

# A landed inspection must finish video delivery within this configurable interval.
DEFAULT_DELIVERY_TIMEOUT_SECONDS = 600.0
# Retry failed FTP transfers without holding up local processing or flight notices.
REMOTE_FTP_RETRY_SECONDS = 5.0
# A failed launch and an interrupted relay use the same per-aircraft retry interval.
RELAY_RETRY_SECONDS = 3.0
# Only a confirmed absent raw stream makes stale aircraft notices a reason to close.
NOTICE_LOSS_SECONDS = 30.0
# Live relays need the worker's 20 s close and 2 s reap windows plus supervisor exit.
RELAY_STOP_SECONDS = 25
# A forced stop must not leave a validator waiting forever for a stuck driver.
RELAY_REAP_SECONDS = 2


def load_settings(path=None):
    """Resolve host settings independently of the working directory and tool installation prefix."""
    path = project_path(path or os.environ.get('GROUND_MEDIA_CONFIG', 'config/ground/media.json'))
    value = json.loads(path.read_text())
    value['root'] = str(project_path(value['root']))
    value['intrinsics'] = str(project_path(value.get('intrinsics', 'config/video/Wasintek/intrinsics.yaml')))
    # Keep the former system install location as a fallback for service environments with a narrow PATH.
    executable = value.get('mediamtx') or shutil.which('mediamtx') or '/usr/local/bin/mediamtx'
    value['mediamtx'] = str(project_path(executable)) if '/' in executable or '$' in executable else executable
    return value


def _relay_group_exists(pid):
    """Check for remaining writers without sending a terminating signal."""
    try:
        os.killpg(pid, 0)
    except ProcessLookupError:
        return False
    return True


def _relay_exit_code(process):
    """Observe supervised exits without releasing the leader PID before queued cleanup."""
    if process.returncode is not None:
        return process.returncode
    status = os.waitid(os.P_PID, process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
    return status.si_status if status else None


def _clear_relay_group(process):
    """After supervisor exit, only signal a group still holding this relay's private pipe."""
    killed = False
    if _relay_group_exists(process.pid) and process.stdin and not process.stdin.closed:
        # The worker inherits stdin. POLLERR on the write end means all our readers
        # closed it. A numeric group ID alone could now belong to an unrelated relay.
        readers = select.poll()
        readers.register(process.stdin, select.POLLERR)
        if not readers.poll(0):
            try:
                os.killpg(process.pid, signal.SIGKILL)
                killed = True
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + RELAY_REAP_SECONDS
    while _relay_group_exists(process.pid):
        if time.monotonic() >= deadline:
            raise subprocess.TimeoutExpired('relay process group', RELAY_REAP_SECONDS)
        time.sleep(0.01)
    return killed


def stop_process(process, timeout=12, *, relay_group=False):
    """Wait for a closed file, returning any interruption or raising on unconfirmed exit."""
    if not process:
        return ''
    try:
        code = process.poll()
        if code is None:
            process.send_signal(signal.SIGINT)
            try:
                code = process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                if relay_group:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                else:
                    process.kill()
                code = process.wait(timeout=RELAY_REAP_SECONDS)
        if relay_group and _clear_relay_group(process):
            return '中继退出后仍有录像进程，已强制终止'
        return f'录像中继异常退出（{code}）' if code else ''
    finally:
        if relay_group and process.stdin:
            process.stdin.close()


class _RecordingSession(dict):
    """Own one aircraft's live recording until its last fragment is detached.

    Keep the notice mapping intact. Stop and validation workers receive detached copies.
    """

    def __init__(self, aircraft, session_id, payload):
        super().__init__(aircraft_id=aircraft, session_id=session_id, metadata=dict(payload),
                         received_at=time.time(), relay=None, record_id=None,
                         next_retry=0, interruptions=[], last_seen=time.time())

    def configure(self, calibration, settings):
        """Freeze the calibration and processing options shared by live video and rebuilds."""
        self['intrinsics'] = str(calibration)
        self['options'] = {key: settings.get(key, default) for key, default in
                           [('backend', 'auto'), ('bitrate', '8M'), ('gop', 60),
                            ('chroma_location', 'left'), ('cpu_threads', 4), ('fps', None)]}
        self['options']['intrinsics'] = str(calibration)

    def receive(self, payload):
        """Refresh the notice age even for a repeated start or an end."""
        self['metadata'].update(payload)
        self['last_seen'] = time.time()

    def reserve(self, store, root, base):
        """Reserve a fresh file per launch, leaving the previous fragment independent."""
        self['output'] = base + '/rectified'
        metadata = {**self['metadata'], 'processing': self['options']}
        record_id = store.create_record(self['aircraft_id'], self['session_id'], metadata=metadata)
        self['partial'] = str(root / 'staging' / f'{record_id}.mkv')
        self['record_started'] = None
        self['record_progress'] = root / f'{record_id}-record.progress'
        return record_id

    def attach(self, store, record_id, relay):
        """Only a successful launch owns a writer and can block staging cleanup."""
        self.update(relay=relay, record_id=record_id)
        store.hold_recording(relay, record_id)

    def relay_exited(self, code):
        """Switch to software only after freezing the previous fragment's backend."""
        if code:
            self['options']['backend'] = 'cpu'
        self['next_retry'] = time.time() + RELAY_RETRY_SECONDS

    def monitor_failed(self, exc):
        """Back off failed launches while continuing to observe a live relay."""
        if not self['relay']:
            self['next_retry'] = time.time() + RELAY_RETRY_SECONDS
        error = f"{self['aircraft_id']} 录像中继异常：{exc}"
        if error not in self['interruptions']:
            self['interruptions'].append(error)
        return error

    def observe(self):
        """Record the first positive frame and warnings from this relay only."""
        if not self['record_started'] and self['record_progress'].exists():
            progress = self['record_progress'].read_text()
            if re.search(r'frame=\s*[1-9]\d*', progress):
                self['record_started'] = time.time()
                delay = self['record_started'] - self['received_at']
                if delay > 3:
                    self['interruptions'].append(f'开始通知后约{delay:.1f}秒检测到录像进度，开头覆盖未保证')
        try:
            notice = json.loads(status_path(self['output']).read_text())
            if (notice.get('pid') == self['relay'].pid and notice.get('warning')
                    and notice['warning'] not in self['interruptions']):
                self['interruptions'].append(notice['warning'])
        except (OSError, ValueError):
            pass

    @contextmanager
    def finishing(self, error):
        """Detach only after the caller has accepted responsibility for stopping the writer."""
        if error:
            self['interruptions'].append(error)
        if not self.get('relay'):
            yield None
            return
        yield {**self, 'metadata': dict(self['metadata']), 'options': dict(self['options']),
               'interruptions': list(self['interruptions']), 'finished_at': time.time()}
        # If submission failed, a repeated end notice still needs the live handle.
        self.update(relay=None, record_id=None, record_started=None)


def _recording_metadata(snapshot, duration, check):
    """Assess one fully decoded fragment without reading the current live session."""
    errors = list(snapshot['interruptions'])
    expected = max(0, snapshot['metadata'].get('ended_at', snapshot['finished_at']) -
                   snapshot['metadata'].get('started_at', snapshot['received_at']))
    if abs(duration - expected) > max(3, expected * 0.1):
        errors.append(f'时长与会话不符：视频{duration:.1f}秒 / 会话约{expected:.1f}秒')
    if check.returncode or check.stderr.strip():
        raise ValueError('本地录像损坏，完整解码失败：' + check.stderr[-500:])
    return {**snapshot['metadata'], 'duration': duration, 'expected_duration': expected,
            'startup_observed_seconds': (snapshot['record_started'] - snapshot['received_at']
                                         if snapshot.get('record_started') else None),
            'processing': snapshot['options'], 'state': 'incomplete' if errors else 'ready',
            'error': '；'.join(dict.fromkeys(errors)), 'variant': 'experiment', 'playable': True}


class _DeliveryChoice(NamedTuple):
    """One decision about records belonging to a single ended session."""

    action: Literal['wait', 'assemble', 'complete', 'fallback', 'rebuild', 'fail']
    record: dict | None = None
    fragments: list[dict] | None = None
    error: str = ''


def _recording_pending(records):
    """A live writer or a queued validation can still produce a playable file."""
    return any(row['state'] in {'recording', 'processing'} for row in records)


def _choose_live(live, playable):
    """Prefer a playable assembly, attempting a merge only once per session."""
    if not playable:
        return _DeliveryChoice('fallback')
    assembled = [row for row in live if row['metadata'].get('assembled')]
    if len(playable) > 1 and not assembled:
        return _DeliveryChoice('assemble', fragments=playable)
    chosen = max(playable, key=lambda row: (
        bool(row['metadata'].get('assembled')), row['metadata'].get('duration', 0)))
    return _DeliveryChoice('complete', record=chosen)


def _choose_rebuilt(rebuilt, ready):
    """Resolve an existing rebuild attempt before considering another original."""
    if ready:
        return _DeliveryChoice('complete', record=ready[-1])
    if _recording_pending(rebuilt):
        return _DeliveryChoice('wait')
    return _DeliveryChoice('fail', error=rebuilt[-1].get('error') or '原片处理失败，需要人工处理')


def _choose_original(originals, uploads, session_id):
    """Use the newest local original, otherwise consider this session's video uploads."""
    if originals:
        return _DeliveryChoice('rebuild', record=originals[-1])
    videos = [row for row in uploads if row.get('session_id') == session_id and row.get('kind') == 'video']
    stopped = next((row for row in videos if row.get('state') in {'needs_attention', 'failed'}), None)
    if stopped:
        return _DeliveryChoice('fail', error=stopped.get('error') or '机载原片无法交付，需要人工处理')
    if any(row.get('cache_state') in {'missing', 'deleted'} for row in videos):
        return _DeliveryChoice('fail', error='两端均无可用原片，也无可播放地面录像')
    return _DeliveryChoice('wait')


class GroundMedia:
    """Serve a persistent catalog and one processing pipeline per active aircraft."""

    def __init__(self, settings):
        """Open the store and recover interrupted recordings as explicitly abnormal."""
        self.config = settings
        self.root = Path(settings['root'])
        self.store = MediaStore(self.root, settings.get('max_bytes', 100 * 1024**3), Path(settings['intrinsics']))
        self.lock = threading.RLock()
        self.sessions = {}
        # Each worker clears only its own warning after a complete successful poll.
        self._stream_error = ''
        self._ingest_error = ''
        self._photo_error = ''
        self._remote_ftp_queue_error = ''
        self.stop = threading.Event()
        self.workers = ThreadPoolExecutor(max_workers=3, thread_name_prefix='media-finalize')
        # Slow recording shutdown must not queue behind long decodes or hold the API lock.
        self._relay_stops = ThreadPoolExecutor(thread_name_prefix='relay-stop')
        self._closing_relays = {}
        # A failed catalog handoff must not repeat a signal or a process wait.
        self._pending_fragments = {}
        self.mtx = None
        self.ftp = None
        self._seen_events = set()
        self._processes = {}  # Only explicitly isolated relays may receive group signals.
        self._catalog = self.root / 'sessions.json'
        self._ended = set()
        self._uploads = {}
        # Issued per aircraft by this receiver only. A restart invalidates late fragments.
        self._upload_tokens = {}
        self._deliveries = {}
        self._jobs = {}
        self.public_stream = PublicStreamRelay(settings)
        remote = settings.get('remote_ftp') or {}
        self.remote_ftp_enabled = bool(remote.get('enabled', False))
        self._remote_ftp = None
        self._remote_ftp_error = ''
        self._remote_ftp_retry = {}
        self._remote_ftp_thread = None
        self._remote_destination = ''
        if self.remote_ftp_enabled:
            try:
                self._remote_ftp = RemoteFTP(remote)
                destination = [self._remote_ftp.host, self._remote_ftp.port, self._remote_ftp.user,
                               self._remote_ftp.directory, str(self._remote_ftp.path_prefix)]
                self._remote_destination = hashlib.sha256(json.dumps(destination).encode()).hexdigest()
            except (TypeError, ValueError) as exc:
                self._remote_ftp_error = f'公网 FTP 配置无效：{exc}'
                logging.warning(self._remote_ftp_error)
        try:
            timeout = float(settings.get('delivery_timeout_seconds', DEFAULT_DELIVERY_TIMEOUT_SECONDS))
        except (TypeError, ValueError):
            timeout = DEFAULT_DELIVERY_TIMEOUT_SECONDS
            logging.warning('Invalid delivery_timeout_seconds; using 600 seconds')
        self.delivery_timeout_seconds = (timeout if math.isfinite(timeout) and timeout > 0
                                         else DEFAULT_DELIVERY_TIMEOUT_SECONDS)
        if self._catalog.exists():
            for session in json.loads(self._catalog.read_text()).values():
                key = (session['aircraft_id'], session['session_id'])
                if all(key):
                    self._ended.add(key)
                if session.get('delivery'):
                    delivery = session['delivery']
                    self._deliveries[self._delivery_key(delivery)] = delivery
                    if delivery['state'] == 'failed' and all(key):
                        self.store.stop_session(*key)
            # Older catalogs kept a pending failure even after it was bound to a session.
            for delivery in tuple(self._deliveries.values()):
                if delivery['state'] == 'failed' and delivery['aircraft_id'] and delivery['session_id']:
                    self._claim_pending_failure(delivery)
        for record in self.store.records():
            if record['kind'] == 'video' and record['state'] in ('recording', 'processing'):
                self.store.update(record['id'], state='error', error='地面媒体服务曾中断；可从已上传原片重建')

    def start(self):
        """Start network services and workers independently of preview windows."""
        self._start_mediamtx()
        if self.config.get('local_ftp_enabled', True):
            self._start_ftp()
        for target in (self._ingest_loop, self._photo_loop, self._stream_loop):
            threading.Thread(target=target, daemon=True).start()
        if self._remote_ftp is not None:
            self._remote_ftp_thread = threading.Thread(target=self._remote_ftp_loop, daemon=True,
                                                       name='remote-media-ftp')
            self._remote_ftp_thread.start()

    def _start_mediamtx(self):
        """Expose corrected streams only; raw paths are readable on loopback only."""
        port = int(self.config.get('rtsp_port', 8554))
        api_port = int(self.config.get('mediamtx_api_port', 9997))
        users = [dict(user='any', ips=['127.0.0.1', '::1'], permissions=[
            dict(action='read', path=''), dict(action='publish', path=''), dict(action='api')]),
            dict(user='any', ips=[], permissions=[
                dict(action='publish', path='~^[A-Za-z0-9_-]+/raw$'),
                dict(action='read', path='~^[A-Za-z0-9_-]+/rectified$')])]
        value = dict(logLevel='warn', rtsp=True, rtspAddress=f':{port}', rtspTransports=['tcp'],
                     rtmp=False, hls=False, webrtc=False, srt=False, moq=False, playback=False,
                     api=True, apiAddress=f'127.0.0.1:{api_port}', authMethod='internal',
                     authInternalUsers=users, writeQueueSize=1024,
                     pathDefaults=dict(source='publisher', overridePublisher=False),
                     paths={'~^[A-Za-z0-9_-]+/(raw|rectified)$': {}})
        path = self.root / 'mediamtx.json'
        atomic_json(path, value)
        # JSON is valid YAML and avoids a second generated-configuration implementation.
        self.mtx = self._spawn([self.config.get('mediamtx', '/usr/local/bin/mediamtx'), str(path)], 'mediamtx')

    def _start_ftp(self):
        """Publish only completed corrected files using a read-only anonymous FTP root."""
        from pyftpdlib.authorizers import DummyAuthorizer
        from pyftpdlib.handlers import FTPHandler
        from pyftpdlib.servers import FTPServer
        authorizer = DummyAuthorizer()
        authorizer.add_anonymous(str(self.root / 'public'), perm='elr')
        handler = type('MediaFTPHandler', (FTPHandler,), {})
        handler.authorizer = authorizer
        handler.passive_ports = range(*self.config.get('ftp_passive_ports', [30000, 30020]))
        self.ftp = FTPServer((self.config.get('listen', '0.0.0.0'), int(self.config.get('ftp_port', 2121))), handler)
        threading.Thread(target=self.ftp.serve_forever, kwargs={'timeout': 1}, daemon=True).start()

    def _spawn(self, command, name, *, relay_group=False):
        """Keep logs and process ownership local to this media service."""
        with (self.root / f'{name}.log').open('ab') as output:
            process = subprocess.Popen(command, stdin=subprocess.PIPE if relay_group else None,
                                       stdout=subprocess.DEVNULL, stderr=output,
                                       start_new_session=relay_group)
        with self.lock:
            self._processes[process] = relay_group
        return process

    def relay_command(self, source, target, progress, intrinsics=None, options=None):
        """Use current host GPU devices for both live processing and historical rebuilds."""
        options = options or self.config
        command = [sys.executable, str(PROJECT / 'video_service/ground_relay.py'),
                '--input', source, '--output', str(target), '--backend', options.get('backend', 'auto'),
                '--intrinsics', str(intrinsics or options['intrinsics']),
                '--bitrate', str(options.get('bitrate', '8M')), '--gop', str(options.get('gop', 60)),
                '--chroma-location', options.get('chroma_location', 'left'),
                '--cpu-threads', str(options.get('cpu_threads', 4)), '--progress', str(progress),
                *gpu_arguments(self.config)]
        if options.get('fps'):
            command += ['--fps', str(options['fps'])]
        return command

    def notify_session(self, payload, batches):
        """Accept an HTTP notice and offer batch support without changing the JSON reply."""
        with self.lock:
            self.session(payload)
            # An ordinary capture notice must not invalidate a background transfer.
            if batches and 'upload_records' not in payload:
                token = uuid.uuid4().hex
                self._upload_tokens[safe_component(payload['aircraft_id'])] = token
                return token

    def upload_batch(self, payload):
        """Merge one independently retryable history fragment without touching live sessions."""
        aircraft = safe_component(payload['aircraft_id'])
        rows = payload['upload_records']
        if not isinstance(rows, list) or not rows:
            raise ValueError('上传记录分批内容无效')
        with self.lock:
            if not payload.get('token') or payload['token'] != self._upload_tokens.get(aircraft):
                raise ValueError('上传记录批次已过期，请重新发送会话通知')
            # A missing fragment is not evidence of deletion. Publish only a validated batch.
            merged = {row['id']: row for row in self._uploads.get(aircraft, []) if row.get('id')}
            for row in rows:
                if (not isinstance(row, dict) or row.get('aircraft_id') != aircraft
                        or row.get('kind') not in ('image', 'photo', 'video')
                        or not isinstance(row.get('metadata'), dict)
                        or not all(isinstance(row.get(field), str) and row[field]
                                   for field in ('id', 'session_id', 'state', 'cache_state'))):
                    raise ValueError('上传记录内容或所属飞机无效')
                key = safe_component(row['id'])
                session = safe_component(row['session_id'])
                if key in merged and merged[key]['session_id'] != session:
                    raise ValueError('上传记录所属会话不一致')
                merged[key] = row
            self._uploads[aircraft] = list(merged.values())

    def session(self, payload):
        """Merge idempotent aircraft notices without restarting a closed session."""
        aircraft = safe_component(payload['aircraft_id'])
        session_id = safe_component(payload['session_id'])
        action = payload.get('action', 'update')
        key = aircraft, session_id
        with self.lock:
            if self.stop.is_set():
                return
            # Old aircraft send complete histories. Keep them out of every recording fragment.
            if 'upload_records' in payload:
                payload = dict(payload)
                self._uploads[aircraft] = payload.pop('upload_records')
                self._upload_tokens.pop(aircraft, None)
            delivery = self._deliveries.setdefault('/'.join(key), dict(
                aircraft_id=aircraft, session_id=session_id, source_id=payload.get('source_id', ''),
                mission_sequence=payload.get('mission_sequence', 0), state='waiting', error='',
                ended_at=None, record_id=''))
            if payload.get('mission_sequence'):
                delivery.update(source_id=payload['source_id'], mission_sequence=payload['mission_sequence'])
            if payload.get('landed_at') and not delivery.get('landed_at'):
                # Camera stop/stream loss can precede landing; it must not start the deadline.
                delivery['landed_at'] = float(payload['landed_at'])
            pending = self._claim_pending_failure(delivery)
            if delivery['state'] == 'failed' or (pending and delivery['state'] != 'ready'):
                self.fail_delivery(dict(delivery, error=(pending or delivery)['error']))
                return
            if payload.get('mission_sequence') and payload.get('source_id'):
                for record in self.store.records():
                    if (record['aircraft_id'], record['session_id']) == key and record['kind'] == 'video':
                        metadata = dict(record['metadata'])
                        metadata.update(source_id=payload['source_id'], mission_sequence=payload['mission_sequence'])
                        self.store.update(record['id'], metadata=metadata)
            if key in self._ended:
                self._retry_fragments(key)
                self._save_sessions()
                return
            session = self.sessions.get(aircraft)
            if session and session['session_id'] != session_id:
                if payload.get('started_at', 0) < session['metadata'].get('started_at', 0):
                    self._ended.add(key)
                    self._save_sessions()
                    return
                self._finish(session, '收到下一次会话，上一会话结束通知缺失')
                session = None
            if session is None:
                session = _RecordingSession(aircraft, session_id, payload)
                self.sessions[aircraft] = session
                try:
                    calibration = self.store.session_intrinsics(aircraft, session_id)
                except OSError as exc:
                    self.fail_delivery(dict(delivery, error=f'会话内参或保存目录需要人工处理：{exc}'))
                    return
                session.configure(calibration, self.config)
            session.receive(payload)
            if action == 'end':
                self._finish(session, payload.get('error', ''))
                self.sessions.pop(aircraft, None)
            self._save_sessions()

    def _save_sessions(self):
        """Remember closed identities across restarts to avoid replaying durable events."""
        catalog = {f'{aircraft}/{session}': dict(aircraft_id=aircraft, session_id=session)
                   for aircraft, session in self._ended}
        for key, delivery in self._deliveries.items():
            # Only ended sessions are closed on recovery; an active session may resume notices.
            if delivery.get('ended_at') or delivery['state'] in {'ready', 'failed'}:
                catalog[key] = dict(aircraft_id=delivery['aircraft_id'],
                                    session_id=delivery['session_id'], delivery=delivery)
        atomic_json(self._catalog, catalog)

    @staticmethod
    def _delivery_key(delivery):
        """Use a source/mission tombstone when the recorder never received a session notice."""
        if delivery.get('aircraft_id') and delivery.get('session_id'):
            return delivery['aircraft_id'] + '/' + delivery['session_id']
        return (f"mission:{delivery['aircraft_id']}:{delivery['session_id']}:"
                f"{delivery['source_id']}:{delivery['mission_sequence']}")

    @staticmethod
    def _has_mission(source, ticket):
        """Ticket zero is shared by all automatic recordings before mission binding."""
        return bool(source) and str(ticket).isdecimal() and int(ticket) > 0

    def _claim_pending_failure(self, delivery):
        """Bind a failure that preceded this recording exactly once, respecting any known ID."""
        if not self._has_mission(delivery.get('source_id'), delivery.get('mission_sequence')):
            return None
        pending = None
        for aircraft, session in ((delivery['aircraft_id'], ''), ('', delivery['session_id']), ('', '')):
            key = self._delivery_key(dict(delivery, aircraft_id=aircraft, session_id=session))
            match = self._deliveries.pop(key, None)
            if match and not pending:
                pending = match
        return pending

    def _failure_target(self, payload):
        """Resolve one session or remember a failure until its first matching notice."""
        aircraft = safe_component(payload['aircraft_id']) if payload.get('aircraft_id') else ''
        session = safe_component(payload['session_id']) if payload.get('session_id') else ''
        source = payload.get('source_id', '')
        ticket = payload.get('mission_sequence', 0)
        if not (aircraft and session):
            if not self._has_mission(source, ticket):
                raise ValueError('交付失败缺少飞机及会话，或来源及非零任务号')
            matches = [item for item in self._deliveries.values()
                       if item['aircraft_id'] and item['session_id']
                       and (not aircraft or item['aircraft_id'] == aircraft)
                       and (not session or item['session_id'] == session)
                       and item.get('source_id') == source
                       and str(item.get('mission_sequence')) == str(ticket)]
            if len(matches) > 1:
                raise ValueError('交付失败匹配到多个录像，请指定飞机和会话')
            if matches:
                return matches[0]
        item = dict(aircraft_id=aircraft, session_id=session, source_id=source,
                    mission_sequence=ticket, ended_at=time.time(), record_id='')
        return self._deliveries.setdefault(self._delivery_key(item), item)

    def _session_failed(self, aircraft, session):
        """Check the persisted decision before starting or publishing any more work."""
        with self.lock:
            return self._deliveries.get(f'{aircraft}/{session}', {}).get('state') == 'failed'

    def fail_delivery(self, payload):
        """Persist a terminal failure and cancel this session's active media jobs."""
        with self.lock:
            item = self._failure_target(payload)
            if item.get('state') == 'ready':
                return dict(item)
            if item.get('state') != 'failed':
                item.update(state='failed', error=str(payload.get('error') or '视频交付已终止'))
                logging.error('Video delivery failed: aircraft=%s session=%s mission=%s: %s',
                              item['aircraft_id'], item['session_id'], item['mission_sequence'], item['error'])
            if item['aircraft_id'] and item['session_id']:
                self._claim_pending_failure(item)
                self.store.stop_session(item['aircraft_id'], item['session_id'])
                self._retry_fragments((item['aircraft_id'], item['session_id']))
                active = self.sessions.get(item['aircraft_id'])
                if active and active['session_id'] == item['session_id']:
                    self._finish_fragment(active)
                    self.sessions.pop(item['aircraft_id'], None)
                self._ended.add((item['aircraft_id'], item['session_id']))
            for record_id, process in list(self._jobs.items()):
                record = self.store.get(record_id)
                if (record and record['aircraft_id'] == item['aircraft_id']
                        and record['session_id'] == item['session_id'] and process.poll() is None):
                    try:
                        os.killpg(process.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
            self._save_sessions()
            return dict(item)

    def delivery_status(self, aircraft, session):
        """Tell the aircraft whether its held original is needed or permanently stopped."""
        safe_component(aircraft)
        safe_component(session)
        with self.lock:
            item = self._deliveries.get(f'{aircraft}/{session}')
            return dict(item) if item else dict(state='waiting', error='')

    def _run_media_job(self, command, record_id, timeout):
        """Run a cancellable media command without holding the catalog lock."""
        record = self.store.get(record_id)
        with self.lock:
            if self._session_failed(record['aircraft_id'], record['session_id']):
                raise RuntimeError('视频交付已终止，不再自动处理')
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                       text=True, start_new_session=True)
            self._jobs[record_id] = process
        try:
            stdout, stderr = process.communicate(timeout=timeout)
            if self._session_failed(record['aircraft_id'], record['session_id']):
                raise RuntimeError('视频交付已终止，不再自动处理')
            return subprocess.CompletedProcess(command, process.returncode, stdout, stderr)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.communicate()
            raise
        finally:
            with self.lock:
                self._jobs.pop(record_id, None)

    def _relay_released(self, aircraft):
        """A timed-out stop must keep both the RTSP path and the staging file until exit."""
        previous = self._closing_relays.get(aircraft)
        if previous:
            relay, task = previous
            try:
                if not task.done() or relay.poll() is None:
                    return False
                if self._processes.get(relay) and _relay_group_exists(relay.pid):
                    return False
            except OSError:
                # The failed stop is already reported. Keep ownership and allow other deliveries.
                return False
            self._closing_relays.pop(aircraft)
            self._processes.pop(relay, None)
            self.store.release_recording(relay)
        return True

    def _start_stream(self, session):
        """Write encoded packets to the recording from the first frame while publishing RTSP."""
        aircraft = session['aircraft_id']
        if self.stop.is_set() or not self._relay_released(aircraft):
            return
        base = f"rtsp://127.0.0.1:{self.config.get('rtsp_port', 8554)}/{aircraft}"
        record_id = session.reserve(self.store, self.root, base)
        try:
            command = self.relay_command(base + '/raw', session['output'], session['record_progress'],
                                         session['intrinsics'], session['options'])
            relay = self._spawn(command + ['--recording', session['partial']],
                                aircraft + '-relay', relay_group=True)
        except Exception as exc:
            # No process owns this reservation. A recording row would block original fallback.
            self.store.update(record_id, state='error', error=f'去畸变中继启动失败：{exc}')
            raise
        session.attach(self.store, record_id, relay)

    def _paths(self):
        """Read ready MediaMTX paths from the loopback control API."""
        with urlopen(f"http://127.0.0.1:{self.config.get('mediamtx_api_port', 9997)}/v3/paths/list", timeout=2) as response:
            return {item['name']: item for item in json.load(response)['items'] if item.get('ready')}

    def _poll_stream(self, aircraft, session, paths, observed_at=None):
        """Check one aircraft while holding the session lock."""
        if observed_at is None:
            observed_at = time.time()
        raw_ready = f'{aircraft}/raw' in paths
        if not raw_ready and observed_at - session['last_seen'] > NOTICE_LOSS_SECONDS:
            self._finish(session, '飞机原始流和会话通知中断，结束状态未知')
            self.sessions.pop(aircraft, None)
            self._save_sessions()
            return
        if observed_at < session['next_retry']:
            return
        if not session['relay']:
            if raw_ready:
                self._start_stream(session)
            return
        relay = session['relay']
        code = _relay_exit_code(relay) if self._processes.get(relay) else relay.poll()
        if code is not None:
            self._finish_fragment(session, '去畸变进程退出，实时录像中断')
            session.relay_exited(code)
            return
        session.observe()

    def _stream_loop(self):
        """Reconnect interrupted publishers without blocking other aircraft on a single failure."""
        while not self.stop.wait(0.5):
            try:
                observed_at = time.time()
                paths = self._paths()
                if self.stop.is_set():
                    return
                self.public_stream.sync(paths)
                errors = []
                with self.lock:
                    if self.stop.is_set():
                        return
                    for aircraft, session in list(self.sessions.items()):
                        try:
                            self._poll_stream(aircraft, session, paths, observed_at)
                        except Exception as exc:
                            error = session.monitor_failed(exc)
                            errors.append(error)
                            logging.warning('Media stream monitor: %s', error)
            except Exception as exc:
                self._stream_error = str(exc)
                logging.warning('Media stream monitor: %s', exc)
            else:
                self._stream_error = '；'.join(errors)

    def _submit_fragment(self, pool, operation, *args):
        """Only a successfully submitted stop or validation may act on this fragment."""
        accepted = False

        def run(*values):
            # Thread creation can fail after enqueue. A later retry may start both items.
            with self.lock:
                if not accepted:
                    return
            operation(*values)

        with self.lock:
            task = pool.submit(run, *args)
            accepted = True
            return task

    def _finish_fragment(self, session, error=''):
        """Detach one fragment under the session lock and reserve its aircraft's RTSP path."""
        with session.finishing(error) as snapshot:
            if snapshot is None:
                return
            relay = snapshot['relay']
            group = self._processes.get(relay, False)
            try:
                task = self._submit_fragment(self._relay_stops, self._stop_fragment, snapshot, group)
            except (OSError, RuntimeError) as exc:
                if not self.stop.is_set():
                    raise OSError(f'录像中继收尾未启动：{exc}') from exc
                logging.warning('服务关闭时无法启动收尾线程，直接等待中继退出：%s', exc)
                self._stop_fragment(snapshot, group)
            else:
                self._closing_relays[session['aircraft_id']] = relay, task

    def _stop_fragment(self, snapshot, relay_group):
        """Wait outside the catalog lock, then recheck any failure received during close."""
        relay, aircraft = snapshot['relay'], snapshot['aircraft_id']
        reason = ''
        try:
            interruption = stop_process(relay, RELAY_STOP_SECONDS, relay_group=relay_group)
            if interruption:
                snapshot['interruptions'].append(interruption)
        except Exception as exc:
            # Retain the staged file and retry process cleanup at service shutdown.
            reason = f'无法确认录像中继已停止，未校验片段：{exc}'
            logging.error('%s: %s', aircraft, reason)
        with self.lock:
            if not reason:
                self._processes.pop(relay, None)
                self._closing_relays.pop(aircraft, None)
                self.store.release_recording(relay)
            if snapshot['record_id']:
                self._commit_fragment(snapshot, reason)

    def _commit_fragment(self, snapshot, reason):
        """Commit one stop result under the session lock, keeping failed handoffs retryable."""
        aircraft, session_id = snapshot['aircraft_id'], snapshot['session_id']
        record_id = snapshot['record_id']
        try:
            if not self._session_failed(aircraft, session_id):
                if reason:
                    self.store.update_recording(record_id, state='error', error=reason)
                else:
                    self.store.update_recording(record_id, state='processing')
                    self._submit_fragment(self.workers, self._validate_recording, snapshot)
        except Exception as exc:
            warning = f'{aircraft}/{session_id} 录像收尾失败，待重试：{exc}'
            previous = self._pending_fragments.get(record_id)
            if not previous or previous[2] != warning:
                logging.exception('%s: %s', record_id, warning)
            self._pending_fragments[record_id] = snapshot, reason, warning
        else:
            self._pending_fragments.pop(record_id, None)

    def _retry_fragments(self, identity=None):
        """Retry only unpublished results, never the stop or a successful submission."""
        for snapshot, reason, _ in list(self._pending_fragments.values()):
            if identity is None or identity == (snapshot['aircraft_id'], snapshot['session_id']):
                self._commit_fragment(snapshot, reason)

    def _finish(self, session, error=''):
        """Finish a session even if no corrected frame ever reached the recorder."""
        self._finish_fragment(session, error)
        if not session.get('partial'):
            record = self.store.create_record(session['aircraft_id'], session['session_id'], metadata=session['metadata'])
            self.store.update(record, state='error', error=error or '未收到可录制的去畸变视频')
        self._ended.add((session['aircraft_id'], session['session_id']))
        delivery = self._deliveries.get(f"{session['aircraft_id']}/{session['session_id']}")
        if delivery is not None:
            delivery.update(source_id=session['metadata'].get('source_id', ''),
                            mission_sequence=session['metadata'].get('mission_sequence', 0))
            if delivery.get('ended_at') is None:
                delivery['ended_at'] = time.time()

    def _publish_recording(self, path, record_id, owner, metadata):
        """Commit a validated file under the current session identity, unless delivery stopped."""
        aircraft, session = owner['aircraft_id'], owner['session_id']
        if self._session_failed(aircraft, session):
            return False
        # A large cross-device copy must not hold up notices, including cancellation.
        with self.store.publication_source(path) as prepared, self.lock:
            if self._session_failed(aircraft, session):
                return False
            # A binding can arrive after detaching the fragment, even during the decode.
            delivery = self._deliveries.get(f'{aircraft}/{session}')
            if delivery and delivery.get('mission_sequence'):
                metadata.update(source_id=delivery['source_id'], mission_sequence=delivery['mission_sequence'])
            self.store.register_processed(prepared, aircraft, session, metadata, record_id=record_id, prepared=True)
            return True

    def _validate_recording(self, session):
        """Decode the file and compare approximate duration, retaining all known interruptions."""
        record_id = session['record_id']
        try:
            path = Path(session['partial'])
            probe = self._run_media_job(['ffprobe', '-v', 'error', '-show_entries',
                                        'format=duration:stream=codec_type', '-of', 'json', str(path)],
                                       record_id, 30)
            duration = float(json.loads(probe.stdout)['format']['duration'])
            if probe.returncode or duration <= 0 or not any(
                    row.get('codec_type') == 'video' for row in json.loads(probe.stdout).get('streams', [])):
                raise ValueError('本地录像没有可播放的视频轨道')
            check = self._run_media_job(['ffmpeg', '-v', 'error', '-nostdin', '-i', str(path),
                                        '-map', '0:v:0', '-f', 'null', '-'], record_id, max(60, duration * 3))
            metadata = _recording_metadata(session, duration, check)
            if not self._publish_recording(path, record_id, session, metadata):
                return
            if metadata['state'] == 'incomplete':
                logging.warning('Deliverable live recording has gaps: session=%s: %s',
                                session['session_id'], metadata['error'])
        except Exception as exc:
            with self.lock:
                self._commit_fragment(session, f'录像保存检查失败：{exc}')
            if isinstance(exc, OSError) and exc.errno in {errno.EACCES, errno.ENOSPC, errno.EROFS}:
                self.fail_delivery(dict(aircraft_id=session['aircraft_id'], session_id=session['session_id'],
                                        error=f'本地保存需要人工处理：{exc}'))

    def _ingest_loop(self):
        """Accept verified uploads and replay durable start/end events independently of previews."""
        while not self.stop.wait(1):
            try:
                results = self.store.ingest_pending()
                ingest_error = ''
                for result in results:
                    if result['state'] == 'error':
                        ingest_error = result['error']
                for event in self.store.events():
                    if event['id'] in self._seen_events:
                        continue
                    if event['event'] in ('session_start', 'session_end', 'session_landed'):
                        self.session({**event['metadata'], 'aircraft_id': event['aircraft_id'],
                                      'session_id': event['session_id'],
                                      'action': 'end' if event['event'] == 'session_end' else 'start'})
                    self._seen_events.add(event['id'])
                self._finalize_uploaded_videos()
                self.store.cleanup()
            except Exception as exc:
                self._ingest_error = str(exc)
                logging.exception('Media ingestion failed')
            else:
                self._ingest_error = ingest_error

    def _finalize_uploaded_videos(self):
        """Deliver local recordings first; request originals only when none are playable."""
        with self.lock:
            if self.stop.is_set():
                return
            # Reclaim late exits even when this aircraft never starts another session.
            for aircraft in tuple(self._closing_relays):
                self._relay_released(aircraft)
            self._retry_fragments()
            records = self.store.records()
            for delivery in list(self._deliveries.values()):
                if delivery['state'] in {'ready', 'failed'} or delivery.get('ended_at') is None:
                    continue
                identity = delivery['aircraft_id'], delivery['session_id']
                if (delivery.get('landed_at') is not None
                        and time.time() - delivery['landed_at'] >= self.delivery_timeout_seconds):
                    self.fail_delivery(dict(delivery, error='落地后视频交付等待超时，停止自动上传和处理'))
                    continue
                videos = [row for row in records if row['kind'] == 'video'
                          and (row['aircraft_id'], row['session_id']) == identity]
                choice = self._delivery_choice(delivery, videos)
                if choice.action == 'complete':
                    self._complete_delivery(delivery, choice.record)
                elif choice.action == 'assemble':
                    self._assemble_recordings(choice.fragments, delivery)
                elif choice.action == 'fail':
                    self.fail_delivery(dict(delivery, error=choice.error))
                elif choice.action == 'rebuild':
                    try:
                        self.rebuild(choice.record['id'])
                    except (OSError, ValueError) as exc:
                        self.fail_delivery(dict(delivery, error=f'原片重建需要人工处理：{exc}'))

    def _delivery_choice(self, delivery, videos):
        """Check files in priority order, persisting fallback before probing other sources."""
        live = [row for row in videos if row['variant'] == 'experiment']
        if _recording_pending(live):
            return _DeliveryChoice('wait')
        playable = [row for row in live if row['state'] in {'ready', 'incomplete'}
                    and self.store.public_url(row)]
        choice = _choose_live(live, playable)
        if choice.action != 'fallback':
            return choice

        aircraft, session_id = delivery['aircraft_id'], delivery['session_id']
        if delivery['state'] != 'fallback':
            delivery.update(state='fallback', error='地面无可播放录像，请求机载原片')
            self._save_sessions()
            logging.warning('Requesting aircraft original: %s/%s', aircraft, session_id)
        rebuilt = [row for row in videos if row['variant'] == 'rebuilt']
        if rebuilt:
            ready = [row for row in rebuilt if row['state'] == 'ready' and self.store.public_url(row)]
            return _choose_rebuilt(rebuilt, ready)
        originals = [row for row in videos if row['variant'] == 'original'
                     and row.get('original_path') and Path(row['original_path']).is_file()]
        return _choose_original(originals, self._uploads.get(aircraft, []), session_id)

    def _complete_delivery(self, delivery, record):
        """Freeze the selected recording after its configured FTP destination is ready."""
        if self.remote_ftp_enabled and not self._remote_path(record):
            if delivery.get('state') != 'uploading':
                delivery.update(state='uploading', error='等待录像上传公网 FTP')
                self._save_sessions()
            return
        delivery.update(state='ready', error='', record_id=record['id'])
        self._save_sessions()
        logging.info('Video delivery ready: %s/%s record=%s state=%s',
                     delivery['aircraft_id'], delivery['session_id'], record['id'], record['state'])

    def _assemble_recordings(self, records, delivery):
        """Concatenate existing corrected fragments without encoding or uploading originals."""
        records = sorted(records, key=lambda row: row['created_at'])
        metadata = dict(records[0]['metadata'], assembled=True,
                        state='incomplete', error='实时录像发生中断，已合并可播放片段')
        record_id = self.store.create_record(delivery['aircraft_id'], delivery['session_id'], metadata=metadata)
        self.store.update(record_id, state='processing')
        self.workers.submit(self._assemble_worker, record_id, records, metadata)

    def _assemble_worker(self, record_id, records, metadata):
        """Validate a packet-copy assembly; retain playable individual fragments if merging fails."""
        target = self.root / 'staging' / f'{record_id}.mkv'
        listing = self.root / 'staging' / f'{record_id}.concat'
        try:
            listing.write_text(''.join("file '" + row['path'].replace("'", "'\\''") + "'\n" for row in records))
            result = self._run_media_job(['ffmpeg', '-v', 'error', '-nostdin', '-f', 'concat', '-safe', '0',
                                          '-i', str(listing), '-map', '0:v:0', '-c:v', 'copy', str(target)],
                                         record_id, self.delivery_timeout_seconds)
            if result.returncode:
                raise ValueError(result.stderr[-500:])
            check = self._run_media_job(['ffmpeg', '-v', 'error', '-nostdin', '-i', str(target),
                                         '-f', 'null', '-'], record_id, self.delivery_timeout_seconds)
            if check.returncode or check.stderr.strip():
                raise ValueError(check.stderr[-500:])
            record = self.store.get(record_id)
            self._publish_recording(target, record_id, record, metadata)
        except Exception as exc:
            self.store.update(record_id, state='error', error=f'实时片段合并失败，保留单独可播放片段：{exc}')
            logging.warning('Live fragment assembly failed: %s', exc)
        finally:
            listing.unlink(missing_ok=True)

    def _photo_loop(self):
        """Process images on a separate worker so acknowledgements remain responsive."""
        while not self.stop.wait(1):
            try:
                self.store.process_pending()
            except Exception as exc:
                self._photo_error = str(exc)
            else:
                self._photo_error = ''

    def _remote_path(self, record):
        """Return a confirmed remote path only while it matches this finalized local file."""
        if not self.store.public_url(record):
            return ''
        receipt = record.get('metadata', {}).get('remote_ftp', {})
        if receipt.get('state') != 'ready' or receipt.get('destination') != self._remote_destination:
            return ''
        try:
            stat = Path(record['path']).stat()
        except OSError:
            return ''
        if receipt.get('size') != stat.st_size or receipt.get('mtime_ns') != stat.st_mtime_ns:
            return ''
        return receipt.get('path', '')

    def _publish_remote(self):
        """Upload one pending public file, prioritizing photos and newest media over archives."""
        if self._remote_ftp is None:
            return
        records = sorted(self.store.records(), key=lambda record: (record['kind'] == 'video',
                                                                  -record['created_at']))
        for record in records:
            if self.stop.is_set():
                return
            if (not self.store.public_url(record) or record['state'] not in {'ready', 'incomplete'}
                    or self._remote_path(record)
                    or self._session_failed(record['aircraft_id'], record['session_id'])
                    or time.monotonic() < self._remote_ftp_retry.get(record['id'], 0)):
                continue
            with self.store.hold_for_upload(record) as claimed:
                if claimed:
                    self._upload_remote(record)
                    return

    def _save_remote_receipt(self, record, receipt):
        """Merge into the latest mission binding, including updates since the upload claim."""
        with self.lock, self.store.lock:
            current = self.store.get(record['id'])
            if not current or current.get('path') != record['path']:
                return False
            self.store.update(record['id'], metadata={**current['metadata'], 'remote_ftp': receipt})
            return True

    def _upload_remote(self, record):
        """Publish a reserved public file and record its receipt or retry deadline."""
        receipt = dict(state='uploading', destination=self._remote_destination, path='', error='')
        try:
            stat = Path(record['path']).stat()
            receipt.update(size=stat.st_size, mtime_ns=stat.st_mtime_ns)
            if not self._save_remote_receipt(record, receipt):
                return
            remote_path = self._remote_ftp.upload(self.root / 'public', record['path'])
            receipt.update(state='ready', path=remote_path)
            self._remote_ftp_error = ''
            self._remote_ftp_retry.pop(record['id'], None)
            logging.info('Remote FTP media ready: %s', record['id'])
        except Exception as exc:
            self._remote_ftp_error = f'公网 FTP 上传失败，将重试：{exc}'
            receipt.update(state='error', error=str(exc))
            self._remote_ftp_retry[record['id']] = time.monotonic() + REMOTE_FTP_RETRY_SECONDS
            logging.warning('Remote FTP media %s: %s', record['id'], exc)
        if not self.stop.is_set():
            self._save_remote_receipt(record, receipt)

    def _remote_ftp_loop(self):
        """Keep WAN transfers outside the ingestion, recording, and GUI threads."""
        while not self.stop.wait(1):
            try:
                self._publish_remote()
            except Exception as exc:
                self._remote_ftp_queue_error = f'公网 FTP 队列错误：{exc}'
                logging.warning('Remote FTP queue: %s', exc)
            else:
                self._remote_ftp_queue_error = ''

    def inventory(self):
        """Expose only processed download URLs while retaining private-file state in the catalog."""
        records = self.store.records()
        public = self.config['public_host']
        known = {record['id']: record for record in records}
        for uploads in list(self._uploads.values()):
            for upload in uploads:
                if upload['id'] not in known:
                    records.append({**upload, 'variant': 'original', 'path': '', 'processed_path': '',
                                    'original_path': '', 'processed_size': 0})
                else:
                    known[upload['id']]['cache_state'] = upload['cache_state']
                    known[upload['id']]['upload_state'] = upload['state']
        originals = {(row['aircraft_id'], row['session_id']): row for row in records
                     if row['kind'] == 'video' and row['variant'] == 'original'}
        for record in records:
            if record['kind'] == 'video' and record['variant'] != 'original':
                original = originals.get((record['aircraft_id'], record['session_id']))
                if original:
                    record['original_id'] = original['id']
                    record['cache_state'] = original.get('cache_state', 'unknown')
                    record['missing_reason'] = f"机载原片状态：{original['state']}"
            record.update({key: record['metadata'].get(key, '') for key in
                           ('mission_sequence', 'waypoint_index', 'photo_no', 'source_id')})
            relative = self.store.public_url(record)
            if record.get('path') and not relative and record['state'] in {'ready', 'incomplete'}:
                record.update(state='missing', error='地面处理文件缺失，下载暂不可用')
            record['download_url'] = f"http://{public}:{self.config.get('api_port', 8090)}/api/file?id={record['id']}" if relative else ''
            remote_path = self._remote_path(record) if self.remote_ftp_enabled else ''
            if self.remote_ftp_enabled:
                receipt = record.get('metadata', {}).get('remote_ftp', {})
                record['remote_ftp_state'] = 'ready' if remote_path else receipt.get('state', 'pending')
                record['remote_ftp_error'] = receipt.get('error', '')
                host = self._remote_ftp.host if self._remote_ftp else ''
                port = self._remote_ftp.port if self._remote_ftp else 21
                record['download_directory'] = (f"ftp://{host}:{port}{quote(str(Path(remote_path).parent))}/"
                                                if remote_path else '')
                record['ftp_path'] = remote_path
            else:
                record['download_directory'] = f"ftp://{public}:{self.config.get('ftp_port', 2121)}/{quote(str(Path(relative).parent))}/" if relative else ''
                record['ftp_path'] = '/' + relative if relative else ''
        with self.lock:
            streams = [dict(aircraft_id=aircraft, session_id=item['session_id'],
                            state='recording' if item.get('record_started') else 'starting',
                            url=f"rtsp://{public}:{self.config.get('rtsp_port', 8554)}/{aircraft}/rectified",
                            error='；'.join(item['interruptions'])) for aircraft, item in self.sessions.items()]
        storage = self.store.storage()
        with self.lock:
            deliveries = [dict(item) for item in self._deliveries.values()]
            fragment_error = '；'.join(warning for _, _, warning in self._pending_fragments.values())
        public_streams = self.public_stream.status()
        public_error = ('公网直播连接中断，正在重试' if any(
            item['state'] == 'retrying' for item in public_streams.values()) else '')
        return dict(records=records, storage=storage, streams=streams, deliveries=deliveries,
                    public_streams=public_streams,
                    delivery_timeout_seconds=self.delivery_timeout_seconds,
                    error='；'.join(filter(None, [self._stream_error, fragment_error, self._ingest_error,
                                                 self._photo_error, storage.get('error', ''),
                                                 self._remote_ftp_queue_error, self._remote_ftp_error,
                                                 public_error])))

    def rebuild(self, record_id):
        """Reprocess a complete original with the session's frozen calibration and settings."""
        record = self.store.get(record_id)
        if not record or record['kind'] != 'video':
            raise ValueError('请选择原始录像记录')
        if not record.get('original_path'):
            candidates = [row for row in self.store.records() if row['aircraft_id'] == record['aircraft_id']
                          and row['session_id'] == record['session_id'] and row.get('original_path') and row['kind'] == 'video']
            if not candidates:
                raise ValueError('完整原片尚未上传，暂不能重建')
            record = candidates[0]
        if not Path(record['original_path']).is_file():
            raise ValueError('原片已被容量策略清理，暂不能重建')
        if self._session_failed(record['aircraft_id'], record['session_id']):
            raise ValueError('该轮交付已终止，不再上传或处理')
        metadata = dict(record['metadata'])
        metadata['variant'] = 'rebuilt'
        # Reserve the source identity before starting work, including failed attempts.
        metadata['rebuilt_from'] = record['id']
        new_id = self.store.create_record(record['aircraft_id'], record['session_id'], metadata=metadata, variant='rebuilt')
        self.store.update(new_id, state='processing')
        original_state = record['state']
        self.store.update(record['id'], state='processing')
        self.workers.submit(self._rebuild, record, new_id, metadata, original_state)
        return new_id

    def _rebuild(self, record, record_id, metadata, original_state):
        """Keep rebuilt output private until full decoding succeeds."""
        try:
            target = self.root / 'staging' / (record_id + '.mp4')
            calibration = self.root / 'internal' / record['aircraft_id'] / record['session_id'] / 'intrinsics.yaml'
            previous = next((r for r in self.store.records() if r['session_id'] == record['session_id']
                             and r['aircraft_id'] == record['aircraft_id'] and r['metadata'].get('processing')), None)
            options = previous['metadata']['processing'] if previous else self.config
            if not calibration.is_file():
                raise ValueError('会话固定内参缺失，不能保证重建与实时版一致')
            result = self._run_media_job(self.relay_command(record['original_path'], target,
                self.root / (record_id + '.progress'), calibration, options),
                record_id, self.delivery_timeout_seconds)
            if result.returncode != 0:
                raise RuntimeError('原片去畸变失败，需要人工处理：' + result.stderr[-500:])
            check = self._run_media_job(['ffmpeg', '-v', 'error', '-nostdin', '-i', str(target),
                                         '-f', 'null', '-'], record_id, self.delivery_timeout_seconds)
            if check.returncode or check.stderr.strip():
                raise RuntimeError('重建文件不能完整解码：' + check.stderr[-500:])
            metadata.update(state='ready', variant='rebuilt', rebuilt_from=record['id'])
            self._publish_recording(target, record_id, record, metadata)
        except Exception as exc:
            self.store.update(record_id, state='error', error=str(exc))
            self.fail_delivery(dict(aircraft_id=record['aircraft_id'], session_id=record['session_id'],
                                    error=f'原片重建失败，需要人工处理：{exc}'))
            logging.exception('Task video processing failed: %s', record_id)
        finally:
            self.store.update(record['id'], state=original_state)

    def close(self):
        """Finalize owned media without touching the ROS flight-control stack."""
        self.stop.set()
        self.public_stream.close()
        if self._remote_ftp_thread is not None:
            self._remote_ftp_thread.join(timeout=self._remote_ftp.timeout + 2)
        with self.lock:
            for session in self.sessions.values():
                self._finish(session, '地面媒体服务关闭，实时会话中断')
            self.sessions.clear()
            self._save_sessions()
        # Close tasks can still enqueue validation until they have all returned.
        self._relay_stops.shutdown(wait=True)
        with self.lock:
            self._retry_fragments()
        self._closing_relays.clear()
        for process, relay_group in list(self._processes.items()):
            try:
                if relay_group:
                    stop_process(process, RELAY_STOP_SECONDS, relay_group=True)
                    self.store.release_recording(process)
                else:
                    stop_process(process)
                self._processes.pop(process, None)
            except (OSError, subprocess.TimeoutExpired) as exc:
                logging.error('媒体进程未能确认停止：%s', exc)
        self.workers.shutdown(wait=True)
        with self.lock:
            # A final decode can fail after the handoff retry. Only error writes remain safe.
            for snapshot, reason, _ in list(self._pending_fragments.values()):
                if reason:
                    self._commit_fragment(snapshot, reason)
            for record_id, (_, _, warning) in self._pending_fragments.items():
                logging.error('媒体服务关闭时录像仍未完成收尾，已保留片段 %s：%s', record_id, warning)
        if self.ftp:
            self.ftp.close_all()


class MediaHandler(BaseHTTPRequestHandler):
    """Small JSON control API plus finalized-file downloads."""

    def _json(self, value, status=200, *, upload_token=None):
        """Write a complete JSON response with explicit size."""
        data = json.dumps(value, ensure_ascii=False).encode()
        self.send_response(status)
        if upload_token:
            self.send_header('X-Media-Upload-Token', upload_token)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        """List media, or serve a validated processed path only."""
        parsed = urlparse(self.path)
        if parsed.path == '/api/media':
            self._json(self.server.media.inventory())
        elif parsed.path == '/api/delivery':
            query = parse_qs(parsed.query)
            try:
                result = self.server.media.delivery_status(query.get('aircraft_id', [''])[0],
                                                          query.get('session_id', [''])[0])
                self._json(result)
            except ValueError as exc:
                self._json({'error': str(exc)}, 400)
        elif parsed.path == '/api/file':
            record = self.server.media.store.get(parse_qs(parsed.query).get('id', [''])[0])
            if not record or not self.server.media.store.public_url(record):
                self._json({'error': '文件未就绪或已清理'}, 404)
                return
            try:
                with Path(record['path']).open('rb') as source:
                    size = os.fstat(source.fileno()).st_size
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/octet-stream')
                    self.send_header('Content-Length', str(size))
                    self.send_header('Content-Disposition', f'attachment; filename="{Path(record["path"]).name}"')
                    self.end_headers()
                    shutil.copyfileobj(source, self.wfile)
            except (OSError, BrokenPipeError):
                return
        else:
            self._json({'error': 'Not found'}, 404)

    def do_POST(self):
        """Accept aircraft lifecycle notices and local file-manager operations."""
        try:
            size = int(self.headers.get('Content-Length', 0))
            if not 0 < size <= 1024 * 1024:
                raise ValueError('Invalid request size')
            payload = json.loads(self.rfile.read(size))
            if self.path == '/api/session':
                batches = self.headers.get('X-Media-Upload-Batches') == '1'
                token = self.server.media.notify_session(payload, batches)
                self._json({'ok': True}, upload_token=token)
                return
            elif self.path == '/api/uploads':
                self.server.media.upload_batch(payload)
                result = {'ok': True}
            elif self.path == '/api/delivery':
                if payload.get('action') != 'fail':
                    raise ValueError('Unsupported delivery action')
                result = self.server.media.fail_delivery(payload)
            else:
                if self.client_address[0] not in ('127.0.0.1', '::1'):
                    self._json({'error': '文件管理操作仅供地面本机使用'}, 403)
                    return
                if self.path == '/api/delete':
                    self.server.media.store.delete(payload['id'])
                    result = {'ok': True}
                elif self.path == '/api/rebuild':
                    result = {'id': self.server.media.rebuild(payload['id'])}
                else:
                    self._json({'error': 'Not found'}, 404)
                    return
            self._json(result)
        except (ValueError, KeyError, OSError) as exc:
            self._json({'error': str(exc)}, 400)

    def log_message(self, format, *args):
        """Keep per-second polling out of the operator's log."""
        if args and str(args[1]) not in ('200',):
            logging.info(format, *args)


def main():
    """Run a single host media instance with graceful process finalization."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='[ground-media] %(message)s')
    settings = load_settings(args.config)
    root = Path(settings['root'])
    root.mkdir(parents=True, exist_ok=True)
    with (root / 'service.lock').open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return 0
        media = GroundMedia(settings)
        server = ThreadingHTTPServer((settings.get('listen', '0.0.0.0'), int(settings.get('api_port', 8090))), MediaHandler)
        server.media = media
        server.timeout = 0.5
        stopping = threading.Event()
        def request_stop(signum, frame):
            """Defer cleanup until the current HTTP request has completed."""
            stopping.set()
        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
        try:
            media.start()
            while not stopping.is_set():
                server.handle_request()
        finally:
            server.server_close()
            media.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
