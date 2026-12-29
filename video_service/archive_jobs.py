"""Ownership of ground recording stops, cancellable archive jobs and catalog handoffs."""

from dataclasses import dataclass

from video_service.recording_session import RecordingFragment


@dataclass(frozen=True, slots=True)
class RelayStop:
    """Reserve a single aircraft's path until its asynchronous stop is confirmed."""

    relay: object
    task: object


@dataclass(frozen=True, slots=True)
class PendingFragment:
    """A retry can publish the stop result but must never stop the writer again."""

    snapshot: RecordingFragment
    reason: str
    warning: str


class ArchiveJobs:
    """Track worker ownership under the caller's session lock, without waiting or signalling."""

    def __init__(self):
        self._stops: dict[str, RelayStop] = {}
        self._processing = {}
        self._pending: dict[str, PendingFragment] = {}

    def track_stop(self, aircraft, relay, task):
        self._stops[aircraft] = RelayStop(relay, task)

    def stopping(self, aircraft):
        return self._stops.get(aircraft)

    def closing_aircraft(self):
        """A successful reap can remove the current item while the caller is iterating."""
        return tuple(self._stops)

    def stopped(self, aircraft):
        self._stops.pop(aircraft, None)

    def stops_drained(self):
        """After the stop pool joins, the process supervisor owns the last reap attempts."""
        self._stops.clear()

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
