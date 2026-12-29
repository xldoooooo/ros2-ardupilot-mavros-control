"""Ownership of cancellable archive jobs and recording catalog handoffs."""

from dataclasses import dataclass

from video_service.recording_session import RecordingFragment


@dataclass(frozen=True, slots=True)
class PendingFragment:
    """A retry can publish the stop result but must never stop the writer again."""

    snapshot: RecordingFragment
    reason: str
    warning: str


class ArchiveJobs:
    """Track worker ownership under the caller's session lock, without waiting or signalling."""

    def __init__(self):
        self._processing = {}
        self._pending: dict[str, PendingFragment] = {}

    def started(self, record_id, process):
        self._processing[record_id] = process

    def finished(self, record_id):
        self._processing.pop(record_id, None)

    def running(self):
        """The caller rechecks each current catalog owner immediately before signalling."""
        return tuple(self._processing.items())

    def defer(self, snapshot, reason, error):
        """Keep one retry per record and emit a diagnostic only when it changes."""
        warning = f'{snapshot.aircraft_id}/{snapshot.session_id} 录像收尾失败，待重试：{error}'
        previous = self._pending.get(snapshot.record_id)
        self._pending[snapshot.record_id] = PendingFragment(snapshot, reason, warning)
        return warning if not previous or previous.warning != warning else ''

    def acknowledged(self, record_id):
        """A cancelled fragment or successful handoff must never enqueue a second decoder."""
        self._pending.pop(record_id, None)

    def pending(self, identity=None, *, errors_only=False):
        """After the validation pool joins, only terminal errors remain safe to write."""
        return tuple(item for item in self._pending.values()
                     if (identity is None or item.snapshot.identity == identity)
                     and (not errors_only or item.reason))
