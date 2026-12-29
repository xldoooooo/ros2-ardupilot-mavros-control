"""将校准任务、候选和 keyframe 映射到 ROS 结果与状态消息，不修改服务状态。"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

from correction_interfaces.msg import (
    CalibrationKeyframe as CalibrationKeyframeMessage,
    CorrectionResult,
    CorrectionStatus,
)

from .application import ExtnavSnapshot
from .calibration_job import JobPhase, JobSnapshot
from .config import WindowSettings
from .estimator import QualitySnapshot
from .geometry import wrap_angle
from .sampling import SamplingSnapshot
from .window import CalibrationKeyframe, RegistrationResult, WindowCandidate


@dataclass(frozen=True)
class JobStatusView:
    """一次心跳使用的启动参数和只读快照，无线程、信号、日志或候选写入口。"""

    job_id: str
    source_id: str
    operation: int
    expected_tag_id: int
    apply_requested: bool
    odin_session_id: str
    base_revision: int
    base_window_revision: int
    started_monotonic: float
    progress: SamplingSnapshot
    facts: JobSnapshot
    extnav_revision: int
    log_path: str


# 业务阶段到 ROS 枚举的映射；没有任务时单独投影空闲态。
STATE_TO_MESSAGE = {
    JobPhase.STARTING: CorrectionStatus.STATE_STARTING,
    JobPhase.SAMPLING: CorrectionStatus.STATE_SAMPLING,
    JobPhase.CONVERGED: CorrectionStatus.STATE_CONVERGED,
    JobPhase.APPLYING: CorrectionStatus.STATE_APPLYING,
    JobPhase.SUCCEEDED: CorrectionStatus.STATE_SUCCEEDED,
    JobPhase.FAILED: CorrectionStatus.STATE_FAILED,
    JobPhase.STOPPING: CorrectionStatus.STATE_STOPPING,
}
# ROS 操作枚举的可读文本映射。
OPERATION_TEXT = {
    CorrectionStatus.OPERATION_NONE: "none",
    CorrectionStatus.OPERATION_FIRST: "first",
    CorrectionStatus.OPERATION_NEXT: "next",
    CorrectionStatus.OPERATION_APPLY_SAVED: "apply_saved",
}
# 应用事务状态到 ROS 枚举的映射。
APPLICATION_TO_MESSAGE = {
    "none": CorrectionStatus.APPLICATION_NONE,
    "not_requested": CorrectionStatus.APPLICATION_NOT_REQUESTED,
    "pending": CorrectionStatus.APPLICATION_PENDING,
    "applied_ack": CorrectionStatus.APPLICATION_APPLIED_ACK,
    "applied_status": CorrectionStatus.APPLICATION_APPLIED_STATUS,
    "rejected": CorrectionStatus.APPLICATION_REJECTED,
    "unknown": CorrectionStatus.APPLICATION_UNKNOWN,
}


def _job_elapsed_s(started_monotonic: float, facts: JobSnapshot) -> float:
    """活动任务使用当前时间，终态任务固定在完成时刻。"""
    end_monotonic = facts.finished_monotonic or time.monotonic()
    return max(0.0, end_monotonic - started_monotonic)


def fill_result_details(
    message: CorrectionResult, facts: JobSnapshot, snapshot: QualitySnapshot, candidate: WindowCandidate | None,
    *, started_monotonic: float, log_path: str,
) -> None:
    """沿用构建终态开始时取得的质量和候选，缺失的标量按接口约定填零。"""
    message.correction_x_m = _field_value(candidate, "x_m")
    message.correction_y_m = _field_value(candidate, "y_m")
    message.correction_yaw_deg = _field_degrees(candidate, "yaw_rad")
    message.correction_tilt_deg = _field_degrees(
        candidate, "correction_tilt_rad"
    )
    message.samples_accepted = facts.samples_accepted
    message.samples_rejected = facts.samples_rejected
    message.position_std_m = _field_value(candidate, "position_std_m")
    message.yaw_std_deg = _field_degrees(candidate, "yaw_std_rad")
    message.reprojection_error_px = _field_value(
        candidate, "reprojection_error_px"
    )
    message.odom_match_error_ms = _field_value(candidate, "odom_match_error_ms")
    registration = candidate.registration if candidate is not None else None
    message.registration_rms_m = _field_value(registration, "rms_m")
    message.registration_max_residual_m = _field_value(
        registration, "max_residual_m"
    )
    message.model_yaw_std_deg = _field_degrees(
        registration, "model_yaw_std_rad"
    )
    message.expected_position_jump_m = _field_value(
        candidate, "expected_position_jump_m"
    )
    message.expected_yaw_jump_deg = _field_degrees(
        candidate, "expected_yaw_jump_rad"
    )
    message.duration_s = _job_elapsed_s(started_monotonic, facts)
    message.processing_rate_hz = snapshot.processing_rate_hz
    message.processing_time_ms = snapshot.processing_time_ms
    message.candidate_stage = candidate.stage if candidate is not None else ""
    message.outcome = facts.outcome
    message.message = facts.message
    message.log_path = log_path


def fill_job_status(message: CorrectionStatus, job: JobStatusView | None, *, odom_released: bool) -> None:
    """投影当前或最近一次任务。候选及最新应用证据另按原顺序覆盖。"""
    if job is None:
        message.active = False
        message.state = CorrectionStatus.STATE_IDLE
        message.state_text = "idle"
        message.operation = CorrectionStatus.OPERATION_NONE
        message.operation_text = OPERATION_TEXT[CorrectionStatus.OPERATION_NONE]
        message.expected_tag_id = -1
        message.detected_tag_id = -1
        message.resources_released = odom_released
        message.message = "服务空闲；下视相机和任务 Odin 订阅已关闭"
        return

    progress = job.progress
    snapshot = progress.quality
    facts = job.facts
    message.active = facts.phase.active
    message.state = STATE_TO_MESSAGE[facts.phase]
    message.state_text = facts.phase.value
    message.operation = job.operation
    message.operation_text = OPERATION_TEXT.get(job.operation, "unknown")
    message.job_id = job.job_id
    message.job_source_id = job.source_id
    message.base_window_revision = job.base_window_revision
    message.expected_tag_id = job.expected_tag_id
    message.detected_tag_id = progress.detected_tag_id
    message.apply_requested = job.apply_requested
    message.odin_session_id = job.odin_session_id
    message.base_revision = job.base_revision
    message.frames_received = facts.frames_received
    message.frames_processed = progress.frames_processed
    message.detections_total = progress.detections_total
    message.samples_accepted = facts.samples_accepted
    message.samples_rejected = facts.samples_rejected
    message.elapsed_s = _job_elapsed_s(job.started_monotonic, facts)
    message.correction_tilt_deg = _degrees_or_zero(snapshot.tilt_rad)
    message.position_std_m = _finite_or_zero(snapshot.position_std_m)
    message.yaw_std_deg = _degrees_or_zero(snapshot.yaw_std_rad)
    message.reprojection_error_px = _finite_or_zero(
        snapshot.reprojection_error_px
    )
    message.odom_match_error_ms = _finite_or_zero(
        snapshot.odom_match_error_ms
    )
    message.odom_time_source = snapshot.odom_time_source
    message.processing_rate_hz = snapshot.processing_rate_hz
    message.processing_time_ms = snapshot.processing_time_ms
    message.converged = snapshot.converged
    message.window_saved = facts.window_saved
    message.resources_released = facts.resources_released
    message.extnav_revision = job.extnav_revision
    message.log_path = job.log_path
    message.message = facts.message
    message.last_error = facts.last_error


def fill_candidate_status(
    message: CorrectionStatus, candidate: WindowCandidate | None, *,
    window: WindowSettings, pending: WindowCandidate | None, extnav: ExtnavSnapshot, max_age_s: float,
) -> None:
    """把粗/精候选及配准、delta、跳变和应用事实投影到状态。"""
    if candidate is None:
        message.baseline_tag_a = -1
        message.baseline_tag_b = -1
        message.application_state = CorrectionStatus.APPLICATION_NONE
        message.application_state_text = "none"
        return
    registration = candidate.registration
    message.candidate_saved = candidate.saved
    message.candidate_valid = candidate.valid
    message.candidate_stale = candidate.aged(time.monotonic(), window)
    message.candidate_stage = candidate.stage
    message.candidate_window_revision = candidate.saved_window_revision
    message.candidate_extnav_revision = candidate.expected_extnav_revision
    message.candidate_created_ns = max(0, candidate.created_ros_ns)
    message.candidate_x_m = candidate.x_m
    message.candidate_y_m = candidate.y_m
    message.candidate_yaw_deg = math.degrees(candidate.yaw_rad)
    message.correction_tilt_deg = math.degrees(candidate.correction_tilt_rad)
    message.position_std_m = candidate.position_std_m
    message.yaw_std_deg = math.degrees(candidate.yaw_std_rad)
    message.reprojection_error_px = candidate.reprojection_error_px
    message.odom_match_error_ms = candidate.odom_match_error_ms
    message.odom_time_source = candidate.odom_time_source
    message.converged = candidate.valid
    message.baseline_tag_a = registration.baseline_tag_a
    message.baseline_tag_b = registration.baseline_tag_b
    message.odin_baseline_m = registration.odin_baseline_m
    message.world_baseline_m = registration.world_baseline_m
    message.odin_baseline_direction_deg = math.degrees(
        registration.odin_baseline_direction_rad
    )
    message.world_baseline_direction_deg = math.degrees(
        registration.world_baseline_direction_rad
    )
    message.registration_rms_m = _finite_or_zero(registration.rms_m)
    message.registration_max_residual_m = _finite_or_zero(
        registration.max_residual_m
    )
    message.model_yaw_std_deg = _degrees_or_zero(registration.model_yaw_std_rad)
    message.two_point_limited = registration.two_point_limited
    delta_x = candidate.delta_x_m
    delta_y = candidate.delta_y_m
    delta_yaw = candidate.delta_yaw_rad
    can_apply = candidate.can_apply
    apply_reason = candidate.apply_reason
    extnav_fresh = (
        extnav.received_monotonic > 0.0
        and time.monotonic() - extnav.received_monotonic
        <= max_age_s
    )
    if extnav_fresh and extnav.odin_session_id == candidate.odin_session_id:
        active_x = extnav.correction_x_m if extnav.correction_valid else 0.0
        active_y = extnav.correction_y_m if extnav.correction_valid else 0.0
        active_yaw = extnav.correction_yaw_rad if extnav.correction_valid else 0.0
        delta_x = candidate.x_m - active_x
        delta_y = candidate.y_m - active_y
        delta_yaw = wrap_angle(candidate.yaw_rad - active_yaw)
        if (
            pending is None
            and extnav.revision != candidate.expected_extnav_revision
        ):
            can_apply = False
            apply_reason = (
                "extnav revision 已改变；delta 已按当前 active 刷新，"
                "应用当前结果时将重新获取 raw 并复算实际跳变"
            )
    message.delta_x_m = _finite_or_zero(delta_x)
    message.delta_y_m = _finite_or_zero(delta_y)
    message.delta_yaw_deg = _degrees_or_zero(delta_yaw)
    message.expected_position_jump_m = _finite_or_zero(
        candidate.expected_position_jump_m
    )
    message.expected_yaw_jump_deg = _degrees_or_zero(
        candidate.expected_yaw_jump_rad
    )
    message.can_apply = (
        can_apply
        and not message.candidate_stale
        and pending is None
    )
    message.apply_reason = apply_reason
    state = (
        pending.application_state
        if pending is not None
        else candidate.application_state
    )
    message.application_state = APPLICATION_TO_MESSAGE.get(
        state, CorrectionStatus.APPLICATION_NONE
    )
    message.application_state_text = state
    message.application_confirmed_by_status = (
        candidate.application_confirmed_by_status
    )
    message.extnav_applied = state in ("applied_ack", "applied_status")


def keyframe_message(
    keyframe: CalibrationKeyframe, window: WindowSettings,
) -> CalibrationKeyframeMessage:
    """把服务端 keyframe 完整投影为 ROS 快照。"""
    message = CalibrationKeyframeMessage()
    message.tag_id = keyframe.tag_id
    message.world_x_m = keyframe.world_x_m
    message.world_y_m = keyframe.world_y_m
    message.odin_x_m = keyframe.odin_x_m
    message.odin_y_m = keyframe.odin_y_m
    message.capture_start_ns = max(0, keyframe.capture_start_ns)
    message.capture_end_ns = max(0, keyframe.capture_end_ns)
    message.span_s = keyframe.span_s
    message.samples_accepted = keyframe.samples_accepted
    message.samples_rejected = keyframe.samples_rejected
    message.independent_blocks = keyframe.independent_blocks
    message.position_std_m = keyframe.position_std_m
    message.effective_sigma_m = keyframe.effective_sigma_m
    message.weight = keyframe.weight(window)
    message.reprojection_error_px = keyframe.reprojection_error_px
    message.odom_match_error_ms = keyframe.odom_match_error_ms
    message.max_sync_motion_error_m = keyframe.max_sync_motion_error_m
    message.correction_tilt_deg = math.degrees(keyframe.correction_tilt_rad)
    message.single_tag_yaw_deg = math.degrees(keyframe.single_tag_yaw_rad)
    message.prior_model_residual_m = _finite_or_zero(
        keyframe.prior_model_residual_m
    )
    message.odom_time_source = keyframe.odom_time_source
    message.odin_session_id = keyframe.odin_session_id
    message.config_fingerprint = keyframe.config_fingerprint
    message.source_job_id = keyframe.source_job_id
    return message


def _finite_or_zero(value: float) -> float:
    """ROS 标量配合显式 valid/state 字段投影缺失值；日志仍保存 null。"""
    return float(value) if math.isfinite(value) else 0.0


def _degrees_or_zero(value: float) -> float:
    """有限弧度转度；缺失由相邻状态字段解释。"""
    return math.degrees(value) if math.isfinite(value) else 0.0


def _field_value(value: WindowCandidate | RegistrationResult | None, field_name: str) -> float:
    """读取候选或配准的有限标量。"""
    return _finite_or_zero(float(getattr(value, field_name, math.nan)))


def _field_degrees(value: WindowCandidate | RegistrationResult | None, field_name: str) -> float:
    """读取候选或配准中的弧度并转为度。"""
    return _degrees_or_zero(float(getattr(value, field_name, math.nan)))
