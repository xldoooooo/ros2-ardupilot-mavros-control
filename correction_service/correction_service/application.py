"""校准候选与 extnav 的提交证据判定。锁、请求时限和日志仍由节点管理。"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

from . import INTERFACE_VERSION
from .config import ServiceConfig
from .window import WindowCandidate

if TYPE_CHECKING:
    from correction_interfaces.srv import SetCorrection


@dataclass
class ExtnavSnapshot:
    """带本机接收时间的 extnav 权威 active、session 和物理参数快照。"""

    received_monotonic: float = 0.0
    interface_version: str = ""
    service_available: bool = False
    odin_available: bool = False
    odin_session_id: str = ""
    correction_valid: bool = False
    revision: int = 0
    applied_job_id: str = ""
    correction_x_m: float = 0.0
    correction_y_m: float = 0.0
    correction_yaw_rad: float = 0.0
    lever_arm_m: np.ndarray = field(default_factory=lambda: np.zeros(3))
    installation_rpy: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def readiness(self, max_age_s: float) -> tuple[bool, str]:
        """判定滑窗保存也必须依赖的新鲜 2.0 extnav session。"""
        if self.interface_version and self.interface_version != INTERFACE_VERSION:
            return False, (
                f"extnav 接口版本 {self.interface_version} != {INTERFACE_VERSION}，"
                "禁用写操作"
            )
        if (
            self.received_monotonic <= 0.0
            or time.monotonic() - self.received_monotonic
            > max_age_s
        ):
            return False, "extnav 状态不可用或过期"
        if not self.service_available or not self.odin_available:
            return False, "extnav/Odin 当前明确不可用"
        if not self.odin_session_id:
            return False, "extnav 没有可信 Odin session"
        return True, ""


@dataclass(frozen=True)
class ApplicationOutcome:
    """SetCorrection 的 ACK、权威状态对账或不确定终态。"""

    state: str
    revision: int
    message: str
    confirmed_by_status: bool = False


def _same_correction(candidate: WindowCandidate, extnav: ExtnavSnapshot) -> bool:
    """用原有绝对误差逐分量比对，避免长距离引入相对容差。"""
    return bool(np.allclose(
        (extnav.correction_x_m, extnav.correction_y_m, extnav.correction_yaw_rad),
        (candidate.x_m, candidate.y_m, candidate.yaw_rad),
        atol=1e-9, rtol=0.0,
    ))


def saved_candidate_rejection(
    candidate: WindowCandidate, extnav: ExtnavSnapshot, config: ServiceConfig, *,
    now: float, window_revision: int, retrying_unknown: bool,
) -> str:
    """节点核对实例与请求版本后，按原顺序检查保存候选和未知提交基线。"""
    if candidate.aged(now, config.window):
        return "保存候选已过期，不能应用"
    if candidate.odin_session_id != extnav.odin_session_id:
        return "保存候选 Odin session 已失效"
    if candidate.config_fingerprint != config.config_fingerprint:
        return "保存候选配置指纹已失效"
    if candidate.saved and candidate.saved_window_revision != window_revision:
        return "保存候选不属于当前窗口 revision"
    if not candidate.saved and candidate.base_window_revision != window_revision:
        return "unknown pending 的窗口基线已改变"
    if retrying_unknown and extnav.revision != candidate.expected_extnav_revision:
        if not (
            extnav.correction_valid
            and extnav.applied_job_id == candidate.application_job_id
            and _same_correction(candidate, extnav)
        ):
            return (
                "unknown 后 extnav 已被其他 revision 覆盖；"
                "不能刷新 CAS 强行重放，未知诊断保持锁存"
            )
    return ""


def acknowledgement_outcome(
    candidate: WindowCandidate, response: SetCorrection.Response | None, *, retrying_unknown: bool,
) -> ApplicationOutcome:
    """对当前请求的 ACK 作判定，重试被拒不能推翻历史请求。"""
    expected = candidate.expected_extnav_revision
    if (
        response is not None
        and response.accepted
        and response.applied
        and response.odin_session_id == candidate.odin_session_id
        and int(response.revision) >= expected
    ):
        return ApplicationOutcome(
            "applied_ack", int(response.revision),
            "extnav ACK 已确认应用；这不代表 MAVROS EKF 已稳定接受坐标重置",
        )
    detail = response.message if response is not None else "空响应"
    if retrying_unknown:
        return ApplicationOutcome(
            "unknown", expected,
            f"unknown 幂等重试被拒绝（{detail}）；无法断言历史请求从未应用",
        )
    return ApplicationOutcome("rejected", expected, f"extnav 明确拒绝候选：{detail}")


def status_matches(
    candidate: WindowCandidate, extnav: ExtnavSnapshot, expected_revision: int,
) -> bool:
    """节点已核对状态新鲜度，继续校验身份、版本和实际生效值。"""
    return bool(
        extnav.interface_version == INTERFACE_VERSION
        and extnav.service_available
        and extnav.odin_available
        and extnav.odin_session_id == candidate.odin_session_id
        and extnav.correction_valid
        and extnav.applied_job_id == candidate.application_job_id
        and extnav.revision > expected_revision
        and _same_correction(candidate, extnav)
    )


def reconciliation_outcome(
    candidate: WindowCandidate, trigger: str, *, confirmed_revision: int | None,
) -> ApplicationOutcome:
    """权威状态可补足 ACK 证据，超时仍保留本次请求的预期版本。"""
    if confirmed_revision is not None:
        return ApplicationOutcome(
            "applied_status", confirmed_revision,
            f"{trigger}；经新鲜 extnav 权威状态确认已应用（非服务 ACK）",
            confirmed_by_status=True,
        )
    return ApplicationOutcome(
        "unknown", candidate.expected_extnav_revision,
        f"{trigger}且状态对账仍无定论；锁存 application_unknown，禁止覆盖",
    )
