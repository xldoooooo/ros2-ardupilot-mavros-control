"""Exercise camera lifecycle decisions without threads, processes, ROS, Qt or file I/O."""

from datetime import datetime

from video_service.camera_app.capture_state import CaptureProgress


def test_capture_progress_preserves_diagnostics_after_startup_failure():
    """A short positive sample does not fall back to the whole-run average."""
    progress = CaptureProgress()
    progress.start(datetime(2025, 1, 2, 3, 4, 5, 999), 0)
    progress.observe('frame', '25', lambda: 1)
    progress.observe('out_time_us', 'N/A', lambda: 1)
    assert progress.status(30, lambda: 1)['measured_fps'] == 25
    progress.observe('out_time_us', '1000000', lambda: 1)
    progress.observe('out_time_us', '2000000', lambda: 1.1)
    short = progress.status(30, lambda: 1.1)
    assert short['frame'] == 25 and short['measured_fps'] == 0
    assert short['started_at'] == '2025-01-02T03:04:05'
    short['frame'] = -1
    progress.start_failed()
    failed = progress.status(30, lambda: 3)
    assert not failed['started_at'] and not failed['elapsed_seconds']
    assert failed['frame'] == 25 and failed['measured_fps'] == 15
