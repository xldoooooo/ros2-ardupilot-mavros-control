"""Exercise camera lifecycle decisions without threads, processes, ROS, Qt or file I/O."""

from datetime import datetime
from pathlib import Path

from video_service.camera_app.capture_state import CaptureProgress, CaptureRun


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


def test_archive_outcome_and_stream_errors_are_independent_between_runs():
    """Failed streaming can still produce a valid archive, carried forward only as history."""
    first = CaptureRun().next_run()
    first.attach(Path('one.mp4'), Path('one.partial.mp4'))
    assert first.stream_ready() and first.unexpected_exit
    first.interrupted(1, 'lost')
    assert first.state == 'error' and not first.stream_ready()
    assert first.begin_check() == (Path('one.partial.mp4'), Path('one.mp4'))
    assert first.begin_check() is None and not first.files()['recording_file']
    first.finish_check('')
    first.finish_check('late')
    assert first.recording_status() == dict(recording_id=1, recording_state='ready',
                                            recording_error='FFmpeg意外退出（1）：lost')
    first.files()['last_recording_file'] = 'other'
    second = first.next_run()
    assert second.recording_id == 2 and not second.error
    assert second.files() == dict(recording_file='', partial_recording_file='', last_recording_file='one.mp4')
    second.abort_start('no device')
    assert not second.unexpected_exit and second.begin_check() is None
    second.start_failed()
    second.reconfigured()
    assert second.state == 'stopped' and second.error == 'no device'
    assert second.recording_status()['recording_state'] == 'failed'


def test_exit_during_start_keeps_first_cause_and_each_check_has_one_owner():
    """Only the current run publishes a file. Failed checks preserve the partial path."""
    capture = CaptureRun().next_run()
    capture.attach(Path('one.mp4'), Path('one.partial.mp4'))
    capture.interrupted(2, 'lost')
    capture.abort_start('RTSP failed')
    assert capture.begin_check()
    capture.finish_check('empty')
    capture.start_failed()
    capture.request_stop()
    capture.stopped()
    assert capture.error == 'FFmpeg意外退出（2）：lost；empty'
    assert capture.files()['partial_recording_file'] == 'one.partial.mp4'
    assert not capture.files()['last_recording_file'] and capture.begin_check() is None
