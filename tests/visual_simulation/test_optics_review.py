"""Offline P7 timing checks with in-memory fixtures, independent of private archives."""

import json

import cv2 as cv
import numpy as np
import pytest

from visual_simulation.optics_review import (
    line_events,
    line_segments,
    sample_tag,
    tag_jobs,
)
from visual_simulation.recording import sha256


def test_segments_skip_camera_handoff_and_count_recording_and_ipc_separately(tmp_path):
    ok, image = cv.imencode(".jpg", np.zeros((12, 16), np.uint8))
    assert ok
    hashes = {}
    size = len(image)
    for i, t in enumerate((0, 10_000_000_000)):
        folder = tmp_path / "recordings" / f"line-{i}"
        folder.mkdir(parents=True)
        video = folder / "flight.mjpeg"
        video.write_bytes(image.tobytes() * 2)
        index = folder / "frames.csv"
        index.write_text(
            "stamp_ns,mono_ns,sequence,offset,bytes,sent,lost\n"
            f"{t + 20},1000,1,0,{size},1,0\n"
            f"{t + 70_000_020},70001000,23,{size},{size},{i},{i * 2}\n"
        )
        for path in (index, video):
            hashes[str(path.relative_to(tmp_path))] = sha256(path)
    data, stamps = line_segments(tmp_path, hashes, 68.0)
    assert data["interval_ms"]["n"] == 2
    assert data["effective_hz"] == pytest.approx(1000 / 70)
    assert data["abs_interval_error_ms"]["reference_mean"]["max"] == 2
    assert data["segments"][0]["ipc_unsent"] == 1
    assert data["segments"][1]["queue_lost_snapshot"] == 2
    assert data["segments"][1]["first_resolution"] == [16, 12]
    events = [{"frame_ns": t, "time_ns": t + 32_000_000, "event": "observed", "session": "s"}
              for t in (20, 21)]
    (tmp_path / "diagnostics.log").write_text("".join("[LINE_FOLLOW] " + json.dumps(r) + "\n" for r in events))
    report = line_events(tmp_path, stamps)
    assert report["observed_age_ms"]["n"] == 1
    assert report["observed_age_ms"]["median"] == 32.0
    assert report["unmatched_events"] == 1
    index.write_text("changed")
    with pytest.raises(ValueError, match="归档索引"):
        line_segments(tmp_path, hashes)


def test_camera_job_keeps_matching_and_processing_clocks_distinct(tmp_path):
    started = {"event": "job_started", "expected_tag_id": 1, "operation": "first",
               "config_fingerprint": "config", "odin_session_id": "s"}
    rows = [started, {"event": "sample_accepted", "timestamp": "1970-01-01T08:00:01.041000+08:00",
                      "image_stamp_ns": 10**9, "tag_id": 1, "decode_time_ms": 4,
                      "odom_match_error_ms": 2, "reprojection_error_px": .25,
                      "odom_time_source": "arrival_history", "roi_used": False},
            {"event": "job_finished", "success": True}]
    (tmp_path / "job-1.jsonl").write_text("\n".join(map(json.dumps, rows)))
    (tmp_path / "job-2.jsonl").write_text(json.dumps(started))
    report, stamps, selected = tag_jobs(tmp_path)
    assert report["jobs"][1]["success"] is None
    assert report["image_to_audit_ms"]["median"] == 41
    assert report["odom_match_error_ms"]["median"] == 2
    assert report["decode_time_ms"]["median"] == 4
    assert stamps == {10**9}
    assert selected == {10**9: 1}


def test_unobserved_marker_has_no_fabricated_corners():
    ok, encoded = cv.imencode(".jpg", np.zeros((128, 192), np.uint8))
    assert ok
    row = sample_tag(encoded, 1, 2)
    assert row["detected"] is False and "corners_px" not in row
