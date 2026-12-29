"""无 ROS、相机及 GUI 的停留段候选计算与应用条件回归。"""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from correction_service.application import ExtnavSnapshot, evaluate_candidate_apply
from correction_service.calibration_window import WindowSnapshot
from correction_service.candidate import CandidateFit, CandidateRejection, fit_candidate, make_keyframe
from correction_service.config import TagPose, load_config
from correction_service.estimator import QualitySnapshot
from tests.support.correction_node import CONFIG_DIR


@pytest.fixture
def settings():
    return load_config(CONFIG_DIR).window


def _sample(tag_id: int, x: float):
    """粗修正平移故意偏离二维锚定解，确保 FIRST 和 NEXT 分别使用各自证据。"""
    quality = QualitySnapshot(
        converged=True, x_m=.4, y_m=-.2, yaw_rad=.01, tilt_rad=.04,
        position_std_m=.004, yaw_std_rad=.02, odin_tag_x_m=x, odin_tag_y_m=0.,
        odin_tag_position_std_m=.003, effective_position_sigma_m=.012,
        odom_time_source="header", capture_start_ns=1, capture_end_ns=3_000_000_001,
    )
    keyframe = make_keyframe(
        TagPose(tag_id, x, 0., 0., 0., .1), quality,
        samples_accepted=24, samples_rejected=2, created_monotonic=10. + tag_id,
        created_ros_ns=100 + tag_id, source_job_id=f"job-{tag_id}",
        odin_session_id="A", config_fingerprint="geometry",
    )
    return keyframe, quality


def _freeze(fit: CandidateFit, *, apply: bool):
    return fit.freeze(
        apply_requested=apply, base_window_revision=2, expected_extnav_revision=7,
        created_monotonic=20., created_ros_ns=200,
    )


def test_first_candidate_uses_converged_pose_and_distinct_timestamps(settings):
    frame, quality = _sample(1, 0.)
    fit = fit_candidate(frame, quality, WindowSnapshot(2), settings, first=True, window_size=2)
    assert isinstance(fit, CandidateFit) and fit.pre_eviction is None
    candidate = _freeze(fit, apply=False)
    assert (candidate.x_m, candidate.y_m, candidate.yaw_rad) == (.4, -.2, .01)
    assert frame.position_std_m == .003 and candidate.position_std_m == .012
    assert candidate.yaw_std_rad == quality.yaw_std_rad
    assert (frame.created_monotonic, frame.created_ros_ns) == (11., 101)
    assert (candidate.created_monotonic, candidate.created_ros_ns) == (20., 200)
    assert (candidate.base_window_revision, candidate.expected_extnav_revision) == (2, 7)
    assert (candidate.source_job_id, candidate.application_job_id) == ("job-1", "job-1-apply")
    assert candidate.application_state == "not_requested" and not candidate.saved


def test_next_checks_whole_window_before_eviction_and_refits_retained_points(settings):
    """即将淘汰的点仍参与一致性检查，成功后只在临时副本上写回新残差。"""
    frames = (_sample(1, 0.)[0], _sample(2, 2.)[0])
    window = WindowSnapshot(2, revision=2, keyframes=frames)
    denied = fit_candidate(*_sample(3, .1), window, settings, first=False, window_size=2)
    assert isinstance(denied, CandidateRejection)
    assert "基线过短" in denied.message
    assert (denied.pre_eviction.baseline_tag_a, denied.pre_eviction.baseline_tag_b) == (1, 3)
    fit = fit_candidate(*_sample(3, 4.), window, settings, first=False, window_size=2)
    assert isinstance(fit, CandidateFit)
    assert len(fit.pre_eviction.residuals_m) == 3 and not fit.pre_eviction.two_point_limited
    candidate = _freeze(fit, apply=True)
    assert candidate.registration.two_point_limited
    assert candidate.yaw_std_rad == candidate.registration.model_yaw_std_rad
    assert (candidate.x_m, candidate.y_m, candidate.yaw_rad) == pytest.approx((0., 0., 0.))
    assert candidate.source_job_id == candidate.application_job_id == "job-3"
    assert candidate.application_state == "pending" and not candidate.saved
    assert [frame.tag_id for frame in candidate.keyframes] == [2, 3]
    assert candidate.keyframes[0] is not frames[1]
    assert window.keyframes is frames and not window.saved


def test_prior_residual_rejection_keeps_identity_and_skips_registration(settings):
    first = fit_candidate(*_sample(1, 0.), WindowSnapshot(2), settings, first=True, window_size=2)
    prior = replace(_freeze(first, apply=False), x_m=1., y_m=0., yaw_rad=0., saved=True)
    window = WindowSnapshot(2, keyframes=prior.keyframes, saved=prior)
    denied = fit_candidate(*_sample(2, 2.), window, settings, first=False, window_size=2)
    assert isinstance(denied, CandidateRejection) and denied.pre_eviction is None
    assert denied.keyframe.prior_model_residual_m == 1.
    assert denied.reason == "新 keyframe 在旧模型下残差明显超限"
    assert "保留旧窗口" in denied.message and window.saved is prior


@pytest.fixture
def application_evidence(monkeypatch, settings):
    """三处时间均取允许的最老边界，便于单独改变每一项证据。"""
    monkeypatch.setattr("correction_service.application.time", SimpleNamespace(monotonic=lambda: 400.))
    reference = load_config(CONFIG_DIR).fcu_reference
    fit = fit_candidate(*_sample(1, 0.), WindowSnapshot(2), settings, first=True, window_size=2)
    candidate = replace(_freeze(fit, apply=True), created_monotonic=400. - settings.candidate_max_age_seconds)
    extnav = ExtnavSnapshot(
        received_monotonic=398., interface_version="2.0", service_available=True, odin_available=True,
        odin_session_id="A", revision=7, lever_arm_m=reference.lever_arm_m.copy(),
    )
    return candidate, extnav, dict(
        window=settings, reference=reference, max_age_s=2.,
        raw_transform=np.eye(4), raw_received_monotonic=399.5,
    )


def test_apply_preflight_boundaries_preserve_previous_measurements(application_evidence):
    candidate, extnav, options = application_evidence
    measured = evaluate_candidate_apply(candidate, extnav, **options)
    assert measured.can_apply and not candidate.can_apply
    assert measured.expected_position_jump_m == pytest.approx(
        np.linalg.norm(np.array([candidate.x_m, candidate.y_m]) - extnav.lever_arm_m[:2])
    )
    for changes, input_changes, reason in [
        ({"received_monotonic": 397.99}, {}, "过期"),
        ({"odin_session_id": "B", "revision": 8}, {}, "session 已失效"),
        ({"revision": 8}, {}, "revision 已改变"),
        ({"lever_arm_m": extnav.lever_arm_m + .01}, {"raw_transform": None}, "局部原点偏移"),
        ({}, {"raw_received_monotonic": 399.49}, "没有新鲜 raw"),
    ]:
        rejected = evaluate_candidate_apply(measured, replace(extnav, **changes), **(options | input_changes))
        assert not rejected.can_apply and reason in rejected.apply_reason
        assert rejected.expected_position_jump_m == measured.expected_position_jump_m
    old = replace(candidate, created_monotonic=candidate.created_monotonic - .01)
    assert "最大年龄" in evaluate_candidate_apply(old, extnav, **options).apply_reason


def test_apply_jump_uses_current_fcu_position_and_wraps_heading(application_evidence):
    """修正平移未变也可能引发跳变，跨 ±π 按最短角度在同一 raw 位置实算。"""
    candidate, extnav, options = application_evidence
    extnav = replace(
        extnav, correction_valid=True, correction_x_m=candidate.x_m, correction_y_m=candidate.y_m,
        correction_yaw_rad=math.radians(179.),
    )
    candidate = replace(candidate, yaw_rad=math.radians(-179.))
    for radius, allowed in [(4., True), (40., False)]:
        options["raw_transform"][0, 3] = radius
        result = evaluate_candidate_apply(candidate, extnav, **options)
        assert result.can_apply is allowed
        assert result.delta_x_m == result.delta_y_m == 0.
        assert result.delta_yaw_rad == pytest.approx(math.radians(2.))
        assert result.expected_yaw_jump_rad == pytest.approx(math.radians(2.))
        assert result.expected_position_jump_m == pytest.approx(2. * radius * math.sin(math.radians(1.)))
