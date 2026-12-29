"""State transitions for one live recording and the immutable fragments sent to workers."""

from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from pathlib import Path
from types import MappingProxyType

# A failed launch and an interrupted relay share the same per-aircraft retry interval.
RELAY_RETRY_SECONDS = 3.0
# Only a confirmed absent raw stream can combine with stale notices to close the session.
NOTICE_LOSS_SECONDS = 30.0


def _freeze(value):
    """Detach nested JSON values as well as the outer notice and processing options."""
    if isinstance(value, Mapping):
        return MappingProxyType({key: _freeze(item) for key, item in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(_freeze(item) for item in value)
    return value


def _payload(value):
    """Return ordinary JSON containers for the existing catalog and delivery protocol."""
    if isinstance(value, Mapping):
        return {key: _payload(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_payload(item) for item in value]
    return value


@dataclass(frozen=True, slots=True)
class RecordingFragment:
    """One detached file. The process handle stays with the stop task."""

    aircraft_id: str
    session_id: str
    record_id: str
    partial: str
    received_at: float
    finished_at: float
    record_started: float | None
    metadata: Mapping
    options: Mapping
    interruptions: tuple[str, ...]

    def __post_init__(self):
        object.__setattr__(self, 'metadata', _freeze(self.metadata))
        object.__setattr__(self, 'options', _freeze(self.options))
        object.__setattr__(self, 'interruptions', tuple(self.interruptions))

    @property
    def identity(self):
        return self.aircraft_id, self.session_id

    def interrupted(self, reason):
        """Add the writer's exit result without modifying an already queued snapshot."""
        return replace(self, interruptions=(*self.interruptions, reason))

    def publication_metadata(self, duration, returncode, stderr):
        """Assess the full decode independently of any later relay or mission notice."""
        errors = list(self.interruptions)
        expected = max(0, self.metadata.get('ended_at', self.finished_at) -
                       self.metadata.get('started_at', self.received_at))
        if abs(duration - expected) > max(3, expected * 0.1):
            errors.append(f'时长与会话不符：视频{duration:.1f}秒 / 会话约{expected:.1f}秒')
        if returncode or stderr.strip():
            raise ValueError('本地录像损坏，完整解码失败：' + stderr[-500:])
        return {**_payload(self.metadata), 'duration': duration, 'expected_duration': expected,
                'startup_observed_seconds': self.record_started - self.received_at if self.record_started else None,
                'processing': _payload(self.options), 'state': 'incomplete' if errors else 'ready',
                'error': '；'.join(dict.fromkeys(errors)), 'variant': 'experiment', 'playable': True}


@dataclass(slots=True)
class RecordingSession:
    """Own the mutable recording state for one aircraft until its last fragment is detached."""

    aircraft_id: str
    session_id: str
    metadata: dict
    received_at: float
    last_seen: float
    relay: object | None = None
    record_id: str | None = None
    next_retry: float = 0
    interruptions: list[str] = field(default_factory=list)
    intrinsics: str = ''
    options: dict = field(default_factory=dict)
    output: str = ''
    partial: str = ''
    record_started: float | None = None
    record_progress: Path | None = None

    def __post_init__(self):
        self.metadata = _payload(self.metadata)

    @property
    def identity(self):
        return self.aircraft_id, self.session_id

    def configure(self, calibration, settings):
        """Freeze the calibration and processing options shared by live video and rebuilds."""
        self.intrinsics = str(calibration)
        self.options = {key: _payload(settings.get(key, default)) for key, default in
                        [('backend', 'auto'), ('bitrate', '8M'), ('gop', 60),
                         ('chroma_location', 'left'), ('cpu_threads', 4), ('fps', None)]}
        self.options['intrinsics'] = self.intrinsics

    def receive(self, payload, now):
        """Refresh the notice age even for a repeated start or an end."""
        self.metadata.update(_payload(payload))
        self.last_seen = now

    def metadata_snapshot(self):
        """Return the current notice without lending nested extension fields to the caller."""
        return _payload(self.metadata)

    def lost(self, raw_ready, observed_at):
        return not raw_ready and observed_at - self.last_seen > NOTICE_LOSS_SECONDS

    def prepare_launch(self, base):
        """Select the output and catalog data before a file reservation is attempted."""
        self.output = base + '/rectified'
        return {**self.metadata_snapshot(), 'processing': _payload(self.options)}

    def reserve(self, record_id, root):
        """Keep the attempted path even if launch fails, avoiding a second error record."""
        self.partial = str(root / 'staging' / f'{record_id}.mkv')
        self.record_started = None
        self.record_progress = root / f'{record_id}-record.progress'

    def attach(self, record_id, relay):
        self.relay = relay
        self.record_id = record_id

    def relay_exited(self, code, now):
        """Switch to software only after freezing the previous fragment's backend."""
        if code:
            self.options['backend'] = 'cpu'
        self.next_retry = now + RELAY_RETRY_SECONDS

    def monitor_failed(self, exc, now):
        """Back off failed launches while continuing to observe a live relay."""
        if not self.relay:
            self.next_retry = now + RELAY_RETRY_SECONDS
        error = f'{self.aircraft_id} 录像中继异常：{exc}'
        if error not in self.interruptions:
            self.interruptions.append(error)
        return error

    def first_frame(self, now):
        """Record only the first positive frame reported for this file."""
        self.record_started = now
        delay = now - self.received_at
        if delay > 3:
            self.interruptions.append(f'开始通知后约{delay:.1f}秒检测到录像进度，开头覆盖未保证')

    def relay_notice(self, notice):
        if (notice.get('pid') == self.relay.pid and notice.get('warning')
                and notice['warning'] not in self.interruptions):
            self.interruptions.append(notice['warning'])

    def begin_close(self, error):
        """Keep an interruption even when no relay has started yet."""
        if error:
            self.interruptions.append(error)
        return self.relay

    def snapshot(self, finished_at):
        """Freeze the running fragment before offering it to the stop worker."""
        return RecordingFragment(self.aircraft_id, self.session_id, self.record_id, self.partial,
                                 self.received_at, finished_at, self.record_started,
                                 self.metadata, self.options, tuple(self.interruptions))

    def detach(self):
        """Only detach after successful submission so a failed end notice remains retryable."""
        self.relay = None
        self.record_id = None
        self.record_started = None
