"""Line consumer of the shared down camera, independent of Tag jobs or services."""
import time

from correction_service.shared_camera import Reader


class Camera:
    """Reconnect after a failed capture process without restarting the line estimator."""

    def __init__(self, profile, hz, *, jpeg=False, gray=True):
        self.profile = profile
        self.options = dict(hz=hz, jpeg=jpeg, gray=gray)
        self.reader = None
        self.retry_after = 0.
        self.error = ""

    def latest(self):
        """Return only fresh frames of a verified stream, or an explicit outage."""
        try:
            if self.reader is None:
                if self.retry_after > time.monotonic():
                    time.sleep(.1)
                    return None
                self.reader = Reader(self.profile, **self.options)
            item = self.reader.latest()
            if item is not None:
                self.error = ""
                self.received = self.reader.received
                self.invalid = self.reader.invalid
                self.missing = self.reader.missing
            return item
        except (OSError, RuntimeError) as exc:
            self.close()
            self.error = str(exc)[:180]
            # Avoid re-opening a disconnected device repeatedly at camera rate.
            self.retry_after = time.monotonic() + 1.
            return None

    def close(self):
        if self.reader is not None:
            self.reader.close()
            self.reader = None
