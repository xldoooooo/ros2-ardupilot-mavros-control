"""Coordinate the local field recorder and Tag camera without relying on ROS timing."""

import fcntl
import time
from contextlib import contextmanager

# Independent byte ranges in a single per-profile file. Process exit releases all locks.
_SERVICE = 0  # Only a running, handover-aware service permits recording.
_TAG = 1  # Tag requests ownership before checking for a recorder.
_VIDEO = 2  # Held from before the recorder's device open until after close.
_TIMEOUT = 2.0  # Bound a stalled recorder's impact on camera startup.


def _lock(file, operation, slot):
    """Keep the file position independent of the locked byte."""
    fcntl.lockf(file, operation, 1, slot)


def _occupied(file, slot):
    """Probe a peer's exclusive lock without waiting."""
    try:
        _lock(file, fcntl.LOCK_SH | fcntl.LOCK_NB, slot)
    except BlockingIOError:
        return True
    _lock(file, fcntl.LOCK_UN, slot)
    return False


class CameraPriority:
    """One handle per process. Tag has priority over direct video capture."""

    def __init__(self, directory, *, service=False):
        """Advertise support only while the updated service is alive."""
        self.file = (directory / ".camera-priority").open("a+b")
        if service:
            _lock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB, _SERVICE)

    def close(self):
        """Release the service advertisement or the recorder handle."""
        self.file.close()

    def request_tag(self):
        """Prevent new video opens and wait for any existing V4L2 reader to close."""
        deadline = time.monotonic() + _TIMEOUT
        while True:
            try:
                _lock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB, _TAG)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    raise RuntimeError("下视录像交接锁超时")
                time.sleep(.01)
        while _occupied(self.file, _VIDEO):
            if time.monotonic() >= deadline:
                raise RuntimeError("下视录像未及时释放相机")
            time.sleep(.01)

    def release_tag(self):
        """Allow recording again only after the Tag process has stopped."""
        _lock(self.file, fcntl.LOCK_UN, _TAG)

    def video_allowed(self):
        """An old or stopped service must never be mistaken for an idle one."""
        if not _occupied(self.file, _SERVICE):
            raise RuntimeError("未检测到支持下视录像交接的本机校准服务")
        return not _occupied(self.file, _TAG)

    @contextmanager
    def video_slot(self):
        """Claim first, then recheck Tag to close the simultaneous-open race."""
        try:
            _lock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB, _VIDEO)
        except BlockingIOError:
            # A simultaneous Tag probe briefly holds a shared lock.
            yield False
            return
        try:
            yield self.video_allowed()
        finally:
            _lock(self.file, fcntl.LOCK_UN, _VIDEO)
