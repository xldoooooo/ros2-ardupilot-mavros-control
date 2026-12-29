"""把单段收敛结果与正式窗口配准，返回可冻结的临时窗口或拒绝证据。"""

from __future__ import annotations

from dataclasses import dataclass, replace

from .calibration_window import WindowSnapshot
from .config import TagPose, WindowSettings
from .estimator import QualitySnapshot
from .window import (
    CalibrationKeyframe,
    RegistrationResult,
    WindowCandidate,
    build_temporary_window,
    residual_under_correction,
)


def make_keyframe(
    tag: TagPose, quality: QualitySnapshot, *, samples_accepted: int, samples_rejected: int,
    created_monotonic: float, created_ros_ns: int, odin_session_id: str,
    config_fingerprint: str, source_job_id: str,
) -> CalibrationKeyframe:
    """保留 Tag 在 Odin 下的原始中心与不确定度，后续每轮重新配准。"""
    return CalibrationKeyframe(
        tag_id=tag.tag_id,
        world_x_m=tag.x,
        world_y_m=tag.y,
        odin_x_m=quality.odin_tag_x_m,
        odin_y_m=quality.odin_tag_y_m,
        capture_start_ns=quality.capture_start_ns,
        capture_end_ns=quality.capture_end_ns,
        created_monotonic=created_monotonic,
        created_ros_ns=created_ros_ns,
        samples_accepted=samples_accepted,
        samples_rejected=samples_rejected,
        independent_blocks=quality.independent_blocks,
        position_std_m=quality.odin_tag_position_std_m,
        effective_sigma_m=quality.effective_position_sigma_m,
        reprojection_error_px=quality.reprojection_error_px,
        odom_match_error_ms=quality.odom_match_error_ms,
        max_sync_motion_error_m=quality.max_sync_motion_error_m,
        correction_tilt_rad=quality.tilt_rad,
        single_tag_yaw_rad=quality.yaw_rad,
        odom_time_source=quality.odom_time_source,
        odin_session_id=odin_session_id,
        config_fingerprint=config_fingerprint,
        source_job_id=source_job_id,
    )


@dataclass(frozen=True)
class CandidateRejection:
    """保留审计原因与操作提示，旧模型拒绝发生在尝试配准之前。"""

    keyframe: CalibrationKeyframe
    reason: str
    message: str
    pre_eviction: RegistrationResult | None = None


@dataclass(frozen=True)
class CandidateFit:
    """只有通过质量门的临时窗口可以冻结。正式窗口在资源释放后另行提交。"""

    keyframes: tuple[CalibrationKeyframe, ...]
    registration: RegistrationResult
    position_std_m: float
    stage: str
    pre_eviction: RegistrationResult | None = None

    def freeze(
        self, *, apply_requested: bool, base_window_revision: int, expected_extnav_revision: int,
        created_monotonic: float, created_ros_ns: int,
    ) -> WindowCandidate:
        """配准完成后再取候选时间，保留采样任务与未来提交的独立身份。"""
        latest = self.keyframes[-1]
        fit = self.registration
        return WindowCandidate(
            keyframes=self.keyframes,
            x_m=fit.x_m, y_m=fit.y_m, yaw_rad=fit.yaw_rad,
            stage=self.stage,
            odin_session_id=latest.odin_session_id,
            config_fingerprint=latest.config_fingerprint,
            source_job_id=latest.source_job_id,
            application_job_id=(
                latest.source_job_id if apply_requested else f"{latest.source_job_id}-apply"
            ),
            base_window_revision=base_window_revision,
            expected_extnav_revision=expected_extnav_revision,
            created_monotonic=created_monotonic,
            created_ros_ns=created_ros_ns,
            valid=True,
            quality_reason=fit.reason,
            position_std_m=self.position_std_m,
            yaw_std_rad=fit.model_yaw_std_rad,
            correction_tilt_rad=latest.correction_tilt_rad,
            reprojection_error_px=latest.reprojection_error_px,
            odom_match_error_ms=latest.odom_match_error_ms,
            odom_time_source=latest.odom_time_source,
            registration=fit,
            application_state="pending" if apply_requested else "not_requested",
        )


def fit_candidate(
    keyframe: CalibrationKeyframe, quality: QualitySnapshot, window: WindowSnapshot,
    settings: WindowSettings, *, first: bool, window_size: int,
) -> CandidateFit | CandidateRejection:
    """首点沿用完整粗修正，后续依次检查旧模型残差、淘汰前配准和 FIFO 配准。"""
    position_std_m = max(quality.position_std_m, quality.effective_position_sigma_m)
    if first:
        registration = RegistrationResult(
            valid=True,
            reason="首次沿用 Task27 完整 SE(3) 粗修正；尚无空间基线",
            x_m=quality.x_m, y_m=quality.y_m, yaw_rad=quality.yaw_rad,
            rms_m=0.0, max_residual_m=0.0,
            model_yaw_std_rad=quality.yaw_std_rad,
            residuals_m=(0.0,),
        )
        return CandidateFit((keyframe,), registration, position_std_m, "rough_single_tag")

    prior = window.saved
    if prior is not None:
        residual = residual_under_correction(keyframe, (prior.x_m, prior.y_m, prior.yaw_rad))
        keyframe = replace(keyframe, prior_model_residual_m=residual)
        if residual > settings.max_prior_model_residual_m:
            reason = "新 keyframe 在旧模型下残差明显超限"
            return CandidateRejection(keyframe, reason, reason + "；保留旧窗口，不自动删除旧锚点")

    temporary, registration, pre_eviction = build_temporary_window(
        window.keyframes, keyframe, window_size, settings,
    )
    if not registration.valid:
        return CandidateRejection(keyframe, registration.reason, registration.reason, pre_eviction)
    fitted = tuple(
        replace(item, prior_model_residual_m=residual)
        for item, residual in zip(temporary, registration.residuals_m, strict=True)
    )
    return CandidateFit(fitted, registration, position_std_m, "refined_multi_tag", pre_eviction)
