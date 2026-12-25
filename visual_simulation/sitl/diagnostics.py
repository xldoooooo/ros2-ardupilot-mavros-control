"""Opt-in startup stall tracing for the isolated Python driver only.

Use the normal profiler API so thread state is always inspected under the GIL.
This is a diagnostic run. Never use it for performance acceptance.
"""

import sys
import threading
import time
from pathlib import Path


def startup_calls(rec):
    """Report long native calls, including normal waits, during ROS discovery."""
    stop = time.monotonic() + 7.0  # Startup only, before any takeoff request.
    previous = {}
    lock = threading.Lock()
    path = rec.path / "logs/startup-calls.log"
    path.parent.mkdir(exist_ok=True)

    def event(frame, kind, function):
        now = time.monotonic()
        if now > stop:
            sys.setprofile(None)
            return
        if kind not in ("c_call", "c_return", "c_exception"):
            return
        thread = threading.get_ident()
        if kind == "c_call":
            previous[thread] = now
            return
        duration = now - previous.pop(thread, now)
        if duration < .05:  # Short calls are irrelevant to a 300 ms stall.
            return
        location = f"{Path(frame.f_code.co_filename).name}:{frame.f_lineno} {frame.f_code.co_name}"
        name = getattr(function, "__name__", "?")
        with lock, path.open("a", encoding="utf-8") as log:
            print(f"{rec.seconds():.6f} {duration*1000:8.3f} {thread} {location} {name}", file=log)

    # Only threads created inside this isolated worker are affected.
    threading.setprofile(event)
    sys.setprofile(event)
