"""Own MediaMTX and live relay processes, including aircraft awaiting a writer exit.

The caller holds the session lock during registration and reaping. Final shutdown runs
after the stop pool has drained, without that lock or any references to the service.
"""

from dataclasses import dataclass
import logging
import os
import subprocess


def relay_group_exists(pid):
    """Check for remaining writers without sending a terminating signal."""
    try:
        os.killpg(pid, 0)
    except ProcessLookupError:
        return False
    return True


@dataclass(frozen=True, slots=True)
class RelayStop:
    """Reserve a single aircraft's path until its asynchronous stop is confirmed."""

    relay: object
    task: object


class StreamProcesses:
    """Keep the process signal scope and the per-aircraft restart gate together."""

    def __init__(self):
        self._owned = {}  # Only explicitly isolated relays may receive group signals.
        self._stops: dict[str, RelayStop] = {}

    def __contains__(self, process):
        return process in self._owned

    def __len__(self):
        return len(self._owned)

    def register(self, process, *, relay_group):
        self._owned[process] = relay_group

    def isolated(self, relay):
        return self._owned.get(relay, False)

    def exit_code(self, relay):
        """Observe supervised exits without releasing the leader PID before queued cleanup."""
        if not self.isolated(relay):
            return relay.poll()
        if relay.returncode is not None:
            return relay.returncode
        status = os.waitid(os.P_PID, relay.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
        return status.si_status if status else None

    def track_stop(self, aircraft, relay, task):
        self._stops[aircraft] = RelayStop(relay, task)

    def stopping(self, aircraft):
        return self._stops.get(aircraft)

    def closing_aircraft(self):
        """A successful reap can remove the current item while the caller is iterating."""
        return tuple(self._stops)

    def release(self, aircraft, relay, release_recording):
        """Release the confirmed writer, RTSP path and file together under the session lock."""
        self._owned.pop(relay, None)
        self._stops.pop(aircraft, None)
        release_recording(relay)

    def reap_if_stopped(self, aircraft, release_recording):
        """Return whether the aircraft can restart, releasing the file only after group exit."""
        previous = self.stopping(aircraft)
        if previous:
            relay = previous.relay
            try:
                if not previous.task.done() or relay.poll() is None:
                    return False
                if self.isolated(relay) and relay_group_exists(relay.pid):
                    return False
            except OSError:
                # The failed stop is already reported. Keep ownership and allow other deliveries.
                return False
            self.release(aircraft, relay, release_recording)
        return True

    def stops_drained(self):
        """After the stop pool joins, the owned process list controls the last reap attempts."""
        self._stops.clear()

    def stop_remaining(self, stop_process, release_recording, *, relay_timeout):
        """Stop in registration order. A failed stop keeps the process for a later close."""
        for process, relay_group in list(self._owned.items()):
            try:
                if relay_group:
                    stop_process(process, relay_timeout, relay_group=True)
                    release_recording(process)
                else:
                    stop_process(process)
                self._owned.pop(process, None)
            except (OSError, subprocess.TimeoutExpired) as exc:
                logging.error('媒体进程未能确认停止：%s', exc)
