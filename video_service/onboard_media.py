"""Forward onboard video and persist uploads without changing the flight lifecycle."""

from collections import deque
from datetime import datetime, timedelta
import json
import logging
from pathlib import Path
import signal
import subprocess
import threading
import time
from urllib.request import Request, urlopen
from urllib.parse import urlencode

from video_service.media_transfer import UploadQueue
from video_service.video_delivery import accepts_grant

# Bound offline polling so old video rounds cannot delay session notices indefinitely.
DELIVERY_POLL_BATCH = 5
# Match the existing ground HTTP request limit, including the JSON envelope.
NOTICE_BYTES = 1024 * 1024
# The delivery table has no aircraft column. Polling a shared ID could release both originals.
FOREIGN_HISTORY_WARNING = '缓存含其他飞机记录，已跳过其通知及同号交付查询'
RECOVERY_WARNING = '旧录像会话归属不明，已跳过该航次恢复'


def _history_requests(fields, records, *, split=False):
    """Try the legacy snapshot first, or encode bounded batches after negotiation."""
    # Include JSON escaping, UTF-8 and the exact packet envelope in the byte budget.
    prefix = json.dumps(fields, ensure_ascii=False).encode()[:-1] + b', "upload_records": ['
    suffix = b']}'
    budget = NOTICE_BYTES - len(prefix) - len(suffix)
    packets, parts = [], []
    used = 0  # Row bytes only. Each earlier row adds one comma before a new row.
    skipped = ''
    for record in records:
        row = json.dumps(record, ensure_ascii=False).encode()
        if used + len(row) + len(parts) > budget:
            if not split:
                return [], ''
            if len(row) > budget:
                skipped = skipped or record['id']
                continue
            packets.append(prefix + b','.join(parts) + suffix)
            parts, used = [], 0
        used += len(row)
        parts.append(row)
    if parts or (not records and budget >= 0):
        packets.append(prefix + b','.join(parts) + suffix)
    return packets, skipped


class OnboardMedia:
    """Own a single stream publisher and a durable aircraft upload queue."""

    # Notification failures and queue/stream status recover independently.
    _notice_error = ''
    _recovery_error = ''
    _foreign_sessions = frozenset()

    @property
    def error(self):
        """Show the current notice even if an older upload still needs attention."""
        history = FOREIGN_HISTORY_WARNING if self._foreign_sessions else ''
        return '；'.join(filter(None, (self._notice_error, self._worker_error, history, self._recovery_error)))

    @error.setter
    def error(self, message):
        self._worker_error = message

    def __init__(self, controller, settings, aircraft_id, *, clock_ns=time.time_ns):
        """Read aircraft destinations and resume transfers independently of the camera."""
        self.controller = controller
        self.settings = settings
        self.aircraft_id = aircraft_id
        self._clock_ns = clock_ns
        self._recording_started_ns = self._mission_observed_ns = 0
        self.cache = Path(settings['cache_directory']).expanduser()
        self.cache.mkdir(parents=True, exist_ok=True)
        self.queue = UploadQueue(self.cache, aircraft_id, settings['upload_target'],
                                 settings['upload_root'], float(settings.get('retain_seconds', 86400)),
                                 int(settings.get('bwlimit_kib', 2048)))
        self.queue.hold_pending_videos()
        self.queue.start()
        events, self._foreign_sessions = self.queue.recovery_events()
        # Reserve all old IDs to avoid reusing a different profile's queue decision.
        self._session_ids = self.queue.reserved_sessions()
        if self._foreign_sessions:
            logging.warning(FOREIGN_HISTORY_WARNING)
        self.session = None
        self._last_session = None
        self._recovered_event = None
        # A broken end must not reopen an older start for that same round.
        skipped = set(self._foreign_sessions)
        for event, authorized in reversed(events):
            if (event['session_id'] in skipped
                    or event.get('event') not in {'session_start', 'session_end', 'session_landed'}):
                continue
            if not authorized:
                self._recovery_error = RECOVERY_WARNING
                skipped.add(event['session_id'])
                continue
            self._recovered_event = event
            self._last_session = {**event['metadata'], 'session_id': event['session_id']}
            break
        self._delivery_terminal = set()
        self._delivery_poll_offset = 0
        self.error = ''
        self._upload_error = ''
        self._forward = None
        self._lock = threading.RLock()
        self._shutdown = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True, name='onboard-media')
        self._thread.start()

    def begin(self, source_id):
        """Persist session identity before capture, so late reception remains visible."""
        status = self.controller.status()
        # A terminal archive may still be waiting for RTSP shutdown. Wait outside
        # the media lock and avoid another signal sequence on a failed stop.
        if (status.get('state') in {'error', 'stopping'}
                and (status.get('ffmpeg_pid') or status.get('mediamtx_pid'))
                and self.controller.session_start_blocked()):
            return False
        if self.session and status.get('state') == 'error' and status.get('recording_state') in {
                'pending', 'checking'}:
            # An immediate retry can precede the monitor's cleanup task. Settle that
            # failed capture outside the media lock before assigning a new session.
            status = self.controller.stop()
        with self._lock:
            if self.session:
                if status.get('state') in {'error', 'stopped'}:
                    self.finish()
                if self.session:
                    return False
            # A worker may have finished the old session since the initial status sample.
            # Do not claim a new ID while either child still blocks the next camera start.
            status = self.controller.status()
            if status.get('state') == 'stopping' or (
                    status.get('state') == 'error' and (status.get('ffmpeg_pid') or status.get('mediamtx_pid'))):
                return False
            stamp = datetime.now().replace(microsecond=0)
            started_at = time.time()
            # ROS events and the recorder must share a clock, including simulated time.
            self._recording_started_ns = self._mission_observed_ns = self._clock_ns()
            # The in-memory set is only a shortcut. Another process may have claimed this second.
            while True:
                session_id = stamp.strftime('mission-%Y%m%d-%H%M%S')
                session = dict(session_id=session_id, source_id=source_id, started_at=started_at,
                               mission_sequence=0)
                if session_id not in self._session_ids and self.queue.enqueue_event(
                        'session_start', session_id, dict(session), claim_session=True):
                    break
                stamp += timedelta(seconds=1)
            self._session_ids.add(session_id)
            self.session = session
            self._previous_recording = status.get('last_recording_file', '')
            self._recording_id = status.get('recording_id')
            # The old terminal status stays visible between begin() and start().
            if self._recording_id is not None and status.get('state') not in {'starting', 'running'}:
                self._recording_id += 1
            self._recovered_event = None
            self._last_session = dict(self.session)
            logging.info('Media session started: session=%s source=%s', session_id, source_id)
        self._notify('start')
        return True

    def update_mission(self, source_id, sequence, lease_generation=0, *, stamp_ns=None):
        """Only a command generated in this recording can bind its original mission."""
        with self._lock:
            if not self.session or not source_id or not sequence:
                return False
            if not accepts_grant(self.session, source_id, lease_generation):
                return False
            if lease_generation and sequence < self.session['mission_sequence']:
                return False
            if stamp_ns is not None:
                if not lease_generation or not stamp_ns or stamp_ns < self._recording_started_ns:
                    return False
                # A slower topic may confirm the same mission but cannot restore an older one.
                if stamp_ns <= self._mission_observed_ns and self.session.get('mission_sequence'):
                    return (source_id == self.session['source_id'] and sequence == self.session['mission_sequence']
                            and lease_generation == self.session.get('lease_generation'))
                self._mission_observed_ns = stamp_ns
            self.session.update(source_id=str(source_id), mission_sequence=int(sequence),
                                lease_generation=int(lease_generation))
            return True

    def _discard_recovery(self):
        """An obsolete event cannot grant upload authority or restart a ground recording."""
        self._recovery_error = RECOVERY_WARNING
        self._last_session = None
        self._recovered_event = None

    def mark_landed(self, *, source_id=None, lease_generation=None, stamp_ns=None):
        """Persist reliable landing evidence separately from the camera stop time."""
        with self._lock:
            metadata = self.session or self._last_session
            if not metadata or not metadata.get('mission_sequence') or metadata.get('landed_at'):
                return
            if stamp_ns is not None and (
                    not stamp_ns or stamp_ns < self._mission_observed_ns or not lease_generation
                    or source_id != metadata.get('source_id') or lease_generation != metadata.get('lease_generation')):
                return
            landed = dict(metadata, landed_at=time.time())
            if not self.queue.enqueue_event('session_landed', metadata['session_id'], landed,
                                            from_event=self._recovered_event):
                self._discard_recovery()
                return
            metadata['landed_at'] = landed['landed_at']
            self._last_session = landed

    def capture_owner(self):
        """Read only the immutable ID in the ROS callback, without waiting for I/O."""
        session = self.session
        return session['session_id'] if session else None

    def capture_session(self, owner, *, mission=None, stamp_ns=None):
        """Recheck the queued ID and bind the worker to the same camera instance."""
        with self._lock:
            if not self.session:
                raise ValueError('没有当前录像会话，无法关联抓拍')
            if self.session['session_id'] != owner:
                raise ValueError('录像会话已切换，无法执行原抓拍')
            if mission and not self.update_mission(*mission, stamp_ns=stamp_ns):
                raise ValueError('抓拍命令不属于当前录像或航点任务')
            return dict(self.session), self._recording_id

    def capture(self, path, metadata, *, session=None):
        """A late photo belongs to its original recording and cannot start a new one."""
        with self._lock:
            owner = self.session if session is None else session
            if not owner:
                raise ValueError('没有当前录像会话，无法关联抓拍')
            session_id = owner['session_id']
            # Ownership was checked before reading the frame. Completion cannot rebind a newer mission.
            identity = {**owner, **metadata}
            if not metadata.get('mission_sequence'):
                identity['lease_generation'] = 0
            media_id = self.queue.enqueue(Path(path), 'image', session_id, identity)
            logging.info('Photo queued: id=%s session=%s source=%s mission=%s waypoint=%s file=%s',
                         media_id, session_id, identity.get('source_id'),
                         identity.get('mission_sequence'), identity.get('waypoint_index'), Path(path).name)
        self._notify('update')
        return media_id

    def finish(self, error=''):
        """Retain an original; ground requests it only when its live recording is unusable."""
        with self._lock:
            if not self.session:
                return
            status = self.controller.status()
            if self._recording_id is not None and (
                    status.get('recording_id') != self._recording_id or
                    status.get('recording_state') not in {'ready', 'failed'}):
                return
            error = status.get('recording_error') or error
            metadata = {**self.session, 'ended_at': time.time(), 'error': error}
            path = status.get('last_recording_file', '')
            if (status.get('recording_state') != 'failed' and path
                    and path != self._previous_recording and Path(path).is_file()):
                self.queue.enqueue(Path(path), 'video', self.session['session_id'], metadata, held=True)
            else:
                self.queue.unavailable_video(self.session['session_id'], metadata)
            self.queue.enqueue_event('session_end', self.session['session_id'], metadata)
            self._last_session = dict(metadata)
            logging.info('Media session ended: session=%s source=%s mission=%s error=%s',
                         self.session['session_id'], metadata.get('source_id'),
                         metadata.get('mission_sequence'), error)
            self._notify('end', metadata)
            self.session = None
        self._stop_forward()

    def _poll_delivery(self):
        """Poll the newest round first and rotate a bounded batch of older unfinished rounds."""
        sessions = [session for session in self.queue.delivery_sessions()
                    if session not in self._delivery_terminal and session not in self._foreign_sessions]
        if not sessions:
            return
        older = sessions[1:]
        offset = self._delivery_poll_offset % len(older) if older else 0
        rotated = older[offset:] + older[:offset]
        batch = [sessions[0], *rotated[:DELIVERY_POLL_BATCH - 1]]
        self._delivery_poll_offset = offset + max(0, len(batch) - 1)
        for session_id in batch:
            query = urlencode({'aircraft_id': self.aircraft_id, 'session_id': session_id})
            try:
                with urlopen(self.settings['ground_api'].rstrip('/') + '/api/delivery?' + query,
                             timeout=2) as response:
                    decision = json.loads(response.read())
                state = decision['state']
                self.queue.set_delivery(session_id, state, decision.get('error', ''), decision=decision)
                if state in {'ready', 'failed'}:
                    self._delivery_terminal.add(session_id)
            except Exception as exc:
                # Unreachable HTTP never grants permission to send a whole original.
                self.error = f'等待地面录像交付决策：{exc}'

    def _post(self, endpoint, data, *, negotiate=False):
        """Send a single bounded request, preserving the legacy response contract."""
        if len(data) > NOTICE_BYTES:
            raise ValueError('会话通知本身超过 1 MiB')
        headers = {'Content-Type': 'application/json'}
        if negotiate:
            headers['X-Media-Upload-Batches'] = '1'
        url = self.settings['ground_api'].rstrip('/') + '/api/' + endpoint
        with urlopen(Request(url, data, headers), timeout=2) as response:
            response.read()
            if negotiate:
                return response.headers.get('X-Media-Upload-Token')

    def _notice_result(self, error=''):
        """Record changes once, without logging every retry of the same failure."""
        with self._lock:
            if error == self._notice_error:
                return
            self._notice_error = error
        if error:
            logging.warning('Media notice: %s', error)
        else:
            logging.info('Media notices recovered')

    def _notify(self, action, metadata=None, *, batches=None):
        """Send one lifecycle notice. Only the periodic worker schedules history batches."""
        try:
            with self._lock:
                if not metadata and self._recovered_event and not self.queue.owns_event(self._recovered_event):
                    self._discard_recovery()
                payload = {**(metadata or self.session or self._last_session or {}),
                           'action': action, 'aircraft_id': self.aircraft_id}
            if not payload.get('session_id'):
                if batches:
                    batches.clear()
                return
            if action == 'update' and payload.get('ended_at') is not None:
                # A receiver that missed the end would otherwise reopen this session.
                payload['action'] = 'end'
            if batches:
                self._post('session', json.dumps(payload, ensure_ascii=False).encode())
                return
            records = self.queue.summary(for_notice=True)
            for record in records:
                # Label only the transient summary. Never rewrite the stored source record.
                record['aircraft_id'] = self.aircraft_id
            full, _ = _history_requests(payload, records)
            if full:
                self._post('session', full[0])
                self._notice_result()
                return
            data = json.dumps(payload, ensure_ascii=False).encode()
            token = self._post('session', data, negotiate=batches is not None)
            if batches is None:
                return
            if not token:
                self._notice_result('地面端不支持分批同步机载媒体记录，已发送会话通知，请更新地面服务')
                return
            packets, skipped = _history_requests(
                dict(aircraft_id=self.aircraft_id, token=token), records, split=True)
            # A successful fragment cannot clear a partial or newer warning.
            recovering = None if skipped else self._notice_error
            batches.extend((packet, recovering) for packet in packets)
            if skipped:
                self._notice_result(f'机载记录 {skipped} 超过 1 MiB，本次跳过，其他记录继续同步')
        except Exception as exc:
            self._notice_result(f'地面媒体通知失败，将由上传队列重试：{exc}')

    def _stop_forward(self):
        """Stop only this publisher, never the camera or flight processes."""
        process, self._forward = self._forward, None
        if process and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def _loop(self):
        """Reconnect the one raw publisher and periodically report cache state."""
        notified = 0.0
        batches = deque()
        while not self._shutdown.wait(1):
            try:
                status = self.controller.status()
                if self.session and status['state'] in ('starting', 'running'):
                    if self._forward is None or self._forward.poll() is not None:
                        if self._forward is not None:
                            self.error = '原始流推送中断，正在重连；本地录像继续'
                        log = self.cache / 'forward.log'
                        with log.open('ab') as output:
                            self._forward = subprocess.Popen([
                                'ffmpeg', '-hide_banner', '-nostdin', '-loglevel', 'warning',
                                '-rtsp_transport', 'tcp', '-timeout', '5000000', '-i',
                                status['local_rtsp_url'], '-map', '0:v:0', '-an', '-c:v', 'copy',
                                '-f', 'rtsp', '-rtsp_transport', 'tcp', '-timeout', '5000000',
                                self.settings['push_url']], stdout=subprocess.DEVNULL, stderr=output)
                elif self.session and status['state'] == 'error':
                    self.finish()
                if time.monotonic() - notified > 5:
                    self._poll_delivery()
                    if not self._shutdown.is_set():
                        self._notify('update', batches=batches)
                    notified = time.monotonic()
                # One fragment per tick keeps a long history from monopolizing this worker.
                if batches and not self._shutdown.is_set():
                    try:
                        packet, recovering = batches.popleft()
                        self._post('uploads', packet)
                        if not batches and recovering == self._notice_error:
                            self._notice_result()
                    except Exception as exc:
                        batches.clear()  # The next periodic notice rebuilds from the durable queue.
                        self._notice_result(f'机载媒体记录同步失败，将重新分批发送：{exc}')
                upload_error = next((str(record['error']) for record in self.queue.records(for_notice=True)
                                     if record.get('error')), '')
                if upload_error:
                    self.error = upload_error
                elif self._worker_error == self._upload_error:
                    # Clear only the recovered queue warning, preserving unrelated failures.
                    self.error = ''
                self._upload_error = upload_error
            except Exception as exc:
                self.error = str(exc)
                logging.exception('Onboard media background error')

    def close(self):
        """Keep finalized media queued when the independent node is stopped."""
        self.finish()
        self._shutdown.set()
        self._thread.join(timeout=8)
        self._stop_forward()
        self.queue.close()
