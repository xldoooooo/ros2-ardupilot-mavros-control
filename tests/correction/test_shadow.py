"""Exercise early Tag diagnostics without ROS, a camera, or a correction endpoint."""

import json
import math
from dataclasses import replace
from pathlib import Path
from threading import Event

import pytest
from correction_service.config import load_config
from correction_service.estimator import (
    CorrectionEstimator,
    CorrectionSample,
    QualitySnapshot,
)
from correction_service.shadow import ShadowRun, ShadowWorker, differences

CONFIG = load_config(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")


def test_difference_at_nonzero_anchor_across_yaw_wrap():
    """Match both maps at a known point plus a 3-4-5 mm offset, despite different origins."""
    angle = math.radians(.01)
    ref = (1., 2., math.pi - angle)
    early = (1.003, 2.004 + 20 * math.sin(angle), -math.pi + angle)
    delta = differences(early, ref, (10., 0.))
    assert delta["dx_m"] == pytest.approx(.003)
    assert delta["dy_m"] == pytest.approx(.004)
    assert delta["position_delta_m"] == pytest.approx(.005)
    assert delta["yaw_delta_deg"] == pytest.approx(.02)
    for radius in (5, 15, 20):
        assert delta["bound_m"][str(radius)] == pytest.approx(.005 + 2 * radius * math.sin(angle))


def test_failed_prefix_and_stopped_job_are_not_counted_as_savings(tmp_path):
    """MAD rejects an early outlier. The original job ends before its last checkpoint."""
    run = ShadowRun("test", 0, "session", CONFIG, (), 5, None)
    estimator = CorrectionEstimator(CONFIG.quality, CONFIG.keyframe)
    for i in range(14):
        s = estimator.add(CorrectionSample(
            i * 100_000_000, .1 if i == 3 else 0., 0., 0., 0., .3, 1., "header", 1., 0., 0.,
        ))
        if i + 1 >= 12:
            run.checkpoint(i + 1, s, i / 10, i / 10, 0, 10.)
    run.finish(tmp_path / "job-1.jsonl", False, "stopped", None, s, 14, None, None)
    record = json.loads(next(tmp_path.glob("shadow-*.jsonl")).read_text())
    rows = record["checkpoints"]
    assert [r["reason"] for r in rows] == ["insufficient_inliers", "insufficient_inliers", "not_reached"]
    assert rows[0]["first_convergence"]["at_sample"] == 13
    assert rows[1]["first_convergence"] is None
    assert all(not r["eligible"] and r["delta"] is None and r["saved_s"] is None for r in rows)
    assert run._quality(12, replace(s, independent_blocks=4)) == "insufficient_blocks"
    assert run._quality(12, replace(s, yaw_std_rad=1.)) == "single_tag_pose"


def test_worker_recovers_after_io_failure_and_drops_excess_work(tmp_path, monkeypatch):
    """Saturate the FIFO and simulate a missing log directory, then check the next job."""
    from unittest.mock import Mock

    logger = Mock()
    monkeypatch.setattr("correction_service.shadow._LOG", logger)
    worker = ShadowWorker()
    started, release, done = Event(), Event(), Event()

    def block():
        started.set()
        release.wait(3.)

    try:
        worker.submit(block)
        assert started.wait(2.)
        run = ShadowRun("job", 1, "session", CONFIG, (), 5, None)
        worker.submit(run.finish, tmp_path / "missing/job.jsonl", False, "failed",
                      None, QualitySnapshot(), 0, None, None)
        worker.submit(done.set)
        for _ in range(40):
            worker.submit(int, 1)
    finally:
        release.set()
        worker.close()
    assert done.is_set()
    logger.warning.assert_called_once()
    logger.exception.assert_called_once()
