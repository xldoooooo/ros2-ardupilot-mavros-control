"""Keep multi-camera audit writes off the FDM path and reject incomplete records."""

import json
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import pytest

from visual_simulation.camera import load_camera
from visual_simulation.capacity import capture_line, capture_summary
from visual_simulation.experiment import load_experiment
from visual_simulation.recording import AsyncLines, Recorder, iter_streams
from visual_simulation.scene import load_scene


def _recorder(path):
    config = load_experiment({"camera_rig": "04", "video": {"backend": "egl"}})
    return Recorder(path, load_scene("broken"), {}, {}, config, 42, "sitl")


def _block_disk(monkeypatch, writer):
    entered, release = threading.Event(), threading.Event()
    original = writer._file.write

    def write(data):
        entered.set()
        assert release.wait(5)
        return original(data)

    monkeypatch.setattr(writer._file, "write", write)
    return entered, release


def test_paused_disk_keeps_producers_independent_and_flush_preserves_fifo(tmp_path, monkeypatch):
    rec = _recorder(tmp_path)
    entered, release = _block_disk(monkeypatch, rec._stream)
    stamp = rec.started_ns + 7
    pose = [1, 2, 3]
    with ThreadPoolExecutor(max_workers=1) as worker:
        try:
            rec.append("truth", 0.2, stamp_ns=stamp, pose=pose)
            assert entered.wait(2)
            first = rec.timeline_status()
            pose.clear()
            worker.submit(rec.event, "landing", "准备降落", t=0.1).result(timeout=2)
            rec.append("truth", 0.3, stamp_ns=stamp + 1)
            blocked = rec.timeline_status(first)
            assert blocked["written"] == 0 and blocked["pending_bytes"] > first["pending_bytes"] > 0
            line = capture_line({"timeline": blocked})
            assert "时间线待写" in line and "写入未推进" in line
            barrier = worker.submit(rec.flush)
        finally:
            release.set()
        barrier.result(timeout=2)
    drained = rec.timeline_status(blocked)
    assert not drained["pending_bytes"] and "写入未推进" not in capture_line({"timeline": drained})
    assert list(iter_streams(tmp_path, {"truth", "events"})) == [
        {"stream": "truth", "t": 0.2, "stamp_ns": stamp, "pose": [1, 2, 3]},
        {"stream": "events", "t": 0.1, "stage": "landing", "detail": "准备降落"},
        {"stream": "truth", "t": 0.3, "stamp_ns": stamp + 1},
    ]
    rec.event("landed", "结束")
    rec.close("complete")
    stats = rec.manifest["timeline_writer"]
    assert stats["accepted"] == stats["written"] == 4
    assert stats["writes"] == 3  # First row, two waiting rows, then the post-flush event.
    assert stats["peak_rows"] == 3 and stats["rejected"] == 0 and stats["error"] is None
    assert stats["written_bytes"] == (tmp_path / "timeline.jsonl").stat().st_size


def test_capacity_includes_inflight_utf8_and_drains_admitted_prefix(tmp_path, monkeypatch):
    path = tmp_path / "audit.jsonl"
    writer = AsyncLines(path, capacity=6)
    entered, release = _block_disk(monkeypatch, writer)
    try:
        writer.write("北\n")
        assert entered.wait(2)
        writer.write("1\n")
        with pytest.raises(RuntimeError, match="超过 6 字节"):
            writer.write("2\n")
    finally:
        release.set()
    with pytest.raises(RuntimeError, match="超过 6 字节"):
        writer.close()
    assert path.read_text() == "北\n1\n"
    stats = writer.stats()
    assert stats["peak_bytes"] == stats["written_bytes"] == 6
    assert stats["rejected"] == 1 and stats["written"] == 2
    assert "曝光索引拒写 1 行，已收未写 0 行" in capture_line({"exposure_writer": stats}, final=True)


def test_bulk_line_history_after_shutdown_preserves_every_row(tmp_path, monkeypatch):
    """A bulk import after landing can outrun the same finite writer many times."""
    rec = _recorder(tmp_path)
    rec._stream.capacity = 128
    entered, release = _block_disk(monkeypatch, rec._stream)
    rec.append("truth", 0)
    assert entered.wait(2)
    rec.end_live()
    started = threading.Event()

    def replay():
        for i in range(50):
            rec.append("line", i, event="observed", frame=i)
            started.set()

    with ThreadPoolExecutor(max_workers=1) as worker:
        future = worker.submit(replay)
        try:
            assert started.wait(2)
            assert not future.done()
        finally:
            release.set()
        future.result(timeout=3)
    rec.close("complete")
    assert [r["frame"] for r in iter_streams(tmp_path, "line")] == list(range(50))
    stats = rec.manifest["timeline_writer"]
    assert stats["peak_bytes"] <= 128 and stats["written"] == 51 and not stats["rejected"]
    assert 0 < stats["live_peak_bytes"] < stats["peak_bytes"]


@pytest.mark.parametrize("asynchronous", [True, False])
def test_final_close_error_rejects_archive_without_overwriting_flight(tmp_path, monkeypatch, asynchronous):
    if asynchronous:
        rec = _recorder(tmp_path)
        stream = rec._stream._file
    else:
        profile = load_camera("standard")
        rec = Recorder(tmp_path, load_scene("standard"), profile, profile, load_experiment("single"), 7, "sitl")
        stream = rec._stream
    rec.update(landed=True, flight_status="complete")
    rec.event("landed", "已确认停桨")
    rec.flush()
    close = stream.close

    def fail_close():
        close()
        raise OSError("最终写入失败")

    monkeypatch.setattr(stream, "close", fail_close)
    assert rec.timeline_error is None
    with pytest.raises(RuntimeError if asynchronous else OSError, match="最终写入失败"):
        rec.close("complete", archive_status="complete")
    result = json.loads((tmp_path / "manifest.json").read_text())
    assert result["landed"] and result["flight_status"] == "complete"
    assert result["status"] == result["archive_status"] == "failed"
    assert "最终写入失败" in result["error"]
    if asynchronous:
        assert result["timeline_writer"]["error"] == rec.timeline_error


def test_disk_failure_does_not_interrupt_cleanup_or_publish_success(tmp_path, monkeypatch):
    rec = _recorder(tmp_path)
    monkeypatch.setattr(rec._stream._file, "write", lambda data: len(data) - 1)
    rec.event("video_control", "录制")
    with pytest.raises(RuntimeError, match="写入不完整"):
        rec.flush()
    assert rec.timeline_error
    rec.event("cleanup", "回收仿真进程")
    with pytest.raises(RuntimeError, match="写入不完整"):
        rec.close("complete")
    manifest = json.loads((tmp_path / "manifest.json").read_text())
    assert manifest["status"] == "failed"
    assert manifest["error"] == manifest["timeline_writer"]["error"] == rec.timeline_error
    assert manifest["timeline_writer"]["written"] == 0
    assert manifest["timeline_writer"]["rejected"] == 1
    manifest["rig_capture"] = {"cameras": {"down": {"peak": 2, "archive_peak": 1, "missing": 0}}}
    line = capture_summary(SimpleNamespace(manifest=manifest))
    assert "down 2/1/0" in line and "时间线拒写 1 行，已收未写 1 行" in line
    assert rec.timeline_error in line
