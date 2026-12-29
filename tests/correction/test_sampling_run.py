"""不用 ROS 或相机，逐事件验证单段采样时序与可见进度。"""

from dataclasses import FrozenInstanceError, replace
from types import SimpleNamespace

import pytest

from correction_service.config import load_config
from correction_service.sampling import RejectedSample, SamplingRun
from tests.support.correction_node import CONFIG_DIR


@pytest.fixture
def run():
    """每项用例独享一份按仿真设置建立的真实估计器。"""
    config = load_config(CONFIG_DIR)
    return SamplingRun(3, config.quality, config.keyframe)


def test_sampling_gates_and_progress_visibility(run):
    """旧帧和超龄帧不推进检测统计，加入样本和发布质量在锁两侧。"""
    run.begin_after(100)
    assert [run.select_stamp(t) for t in (98, 100, 102, 101, 102)] == [False, False, True, False, False]
    start = run.snapshot()
    assert start.last_image_stamp_ns == 102
    for age_ns in (-1, 1_000_001):
        rejected = run.record_processing(102, 33.0, age_ns=age_ns, max_age_ms=1.0)
        assert "帧龄" in rejected.reason and rejected.journal
    assert run.snapshot() == start

    assert run.record_processing(103, 2.0, age_ns=1_000_000, max_age_ms=1.0) is None
    run.processed(2)
    before = run.snapshot()
    assert before.frames_processed == 1 and before.detections_total == 2
    assert before.quality.processing_time_ms == 2.0 and before.quality.window_samples == 0
    correction = SimpleNamespace(
        x_m=.1, y_m=.2, yaw_rad=.01, tilt_rad=.02, odin_tag_x_m=1., odin_tag_y_m=2.,
    )
    sample, quality = run.measure(
        correction, stamp_ns=103, reprojection_px=.4, delta_ms=3., time_source="header",
        processing_ms=2., velocity=(0., 3., 4.),
    )
    assert sample.odin_speed_mps == 5.0 and quality.window_samples == 1
    assert run.snapshot() == before
    run.publish_quality(quality)
    assert run.snapshot().quality == quality
    with pytest.raises(FrozenInstanceError):
        before.detections_total = 0
    assert start.frames_processed == 0 and before.quality.window_samples == 0


def test_sampling_first_expected_tag_is_decoding_not_pose(run, monkeypatch):
    """错码不会解除首码超时，预期码解码成功后即使 PnP 失败也会解除。"""
    monkeypatch.setattr("correction_service.sampling.time.monotonic", lambda: 20.)
    missing = run.target(SimpleNamespace(marker_ids=()))
    assert missing == RejectedSample("未检测到 Tag", journal=False)
    assert "预期 Tag 3" in run.target(SimpleNamespace(marker_ids=(7,))).reason
    run.check_first_tag_timeout(15., 5.)
    with pytest.raises(RuntimeError, match="5.0s 内未识别到预期 Tag 3"):
        run.check_first_tag_timeout(14., 5.)
    assert "PnP" in run.target(SimpleNamespace(marker_ids=(3,), detections=())).reason
    run.check_first_tag_timeout(14., 5.)
    assert run.snapshot().detected_tag_id == -1
    poses = tuple(SimpleNamespace(tag_id=i) for i in (7, 3, 3))
    chosen = run.target(SimpleNamespace(marker_ids=(7, 3, 3), detections=poses))
    assert chosen is poses[1]
    run.identified(chosen)
    assert run.snapshot().detected_tag_id == 3


def test_sampling_shadow_capture_duration_and_summary_period(run):
    """正式收敛仍记下影子检查已停止后的采集时长。"""
    assert run.checkpoint(10**9, 10., 8., first=True, observe=False) is None
    assert run.checkpoint(2 * 10**9, 12., 8., first=False, observe=True) == (4., 1.)
    assert run.convergence_times() == (None, None)
    run.publish_quality(replace(run.snapshot().quality, converged=True))
    assert run.checkpoint(4 * 10**9, 13., 8., first=False, observe=False) is None
    assert run.convergence_times() == (5., 3.)
    assert [run.summary_due(t, 2.) for t in (10., 11., 12.)] == [True, False, True]
