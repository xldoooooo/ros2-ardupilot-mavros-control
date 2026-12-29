"""校准候选与 extnav 的提交证据判定。锁、请求时限和日志仍由节点管理。"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING

import numpy as np

from . import INTERFACE_VERSION
from .config import FcuReferenceSettings, ServiceConfig, WindowSettings
from .geometry import expected_fcu_jump, wrap_angle
from .synchronizer import is_apply_time_source_safe
from .window import WindowCandidate

if TYPE_CHECKING:
    from correction_interfaces.srv import SetCorrection

# 两种证据都说明 extnav 已应用，自动任务还必须取得权威状态确认。
_APPLIED_STATES = ("applied_ack", "applied_status")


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

    def matches(self, candidate: WindowCandidate, expected_revision: int, max_age_s: float) -> bool:
        """在新鲜状态上核对完整身份、版本和数值。"""
        return bool(
            self.received_monotonic > 0.0
            and time.monotonic() - self.received_monotonic <= max_age_s
            and status_matches(candidate, self, expected_revision)
        )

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


def evaluate_candidate_apply(
    candidate: WindowCandidate, extnav: ExtnavSnapshot, *,
    window: WindowSettings, reference: FcuReferenceSettings, max_age_s: float,
    raw_transform: np.ndarray | None, raw_received_monotonic: float,
) -> WindowCandidate:
    """采样冻结和保存候选复核共用同一套证据门控，先核对权威状态再检查 raw。"""
    ready, reason = extnav.readiness(max_age_s)
    if not ready:
        return replace(candidate, can_apply=False, apply_reason=reason)
    if extnav.odin_session_id != candidate.odin_session_id:
        return replace(candidate, can_apply=False, apply_reason="候选 Odin session 已失效")
    if extnav.revision != candidate.expected_extnav_revision:
        return replace(
            candidate, can_apply=False, apply_reason="extnav revision 已改变，必须刷新并重新显式提交",
        )
    if candidate.aged(time.monotonic(), window):
        return replace(candidate, can_apply=False, apply_reason="候选已超过最大年龄")
    if not np.allclose(
        extnav.lever_arm_m, reference.lever_arm_m, atol=reference.parameter_tolerance, rtol=0.0,
    ):
        return replace(candidate, can_apply=False, apply_reason="extnav 局部原点偏移与共享配置不一致")
    if (
        raw_transform is None or raw_received_monotonic <= 0.0
        or time.monotonic() - raw_received_monotonic > 0.5
    ):
        return replace(candidate, can_apply=False, apply_reason="没有新鲜 raw 复算实际跳变")
    return _evaluate_jump(candidate, extnav, raw_transform, reference.lever_arm_m, window)


def _evaluate_jump(
    candidate: WindowCandidate, extnav: ExtnavSnapshot, raw_transform: np.ndarray,
    lever_arm_m: np.ndarray, window: WindowSettings,
) -> WindowCandidate:
    """未启用修正时使用原点偏移分支；即使拒绝，也保留同一 raw 样本上的实算跳变。"""
    old = (
        (extnav.correction_x_m, extnav.correction_y_m, extnav.correction_yaw_rad)
        if extnav.correction_valid else None
    )
    new = (candidate.x_m, candidate.y_m, candidate.yaw_rad)
    position_jump, yaw_jump = expected_fcu_jump(raw_transform, old, new, lever_arm_m)
    old_x, old_y, old_yaw = old or (0.0, 0.0, 0.0)
    can_apply = False
    if not is_apply_time_source_safe(candidate.odom_time_source):
        reason = "候选混用了时间轴或未使用历史时间匹配"
    elif position_jump > window.max_apply_position_jump_m:
        reason = "当前飞控参考中心预计水平跳变超限"
    elif yaw_jump > window.max_apply_yaw_jump_rad:
        reason = "当前姿态预计 yaw 跳变超限"
    else:
        reason = "候选可显式应用；PoseStamped 无 estimator reset counter，ACK 不代表 EKF 稳定"
        if candidate.registration.two_point_limited:
            reason += "；两点解离群识别能力有限"
        can_apply = True
    return replace(
        candidate,
        delta_x_m=candidate.x_m - old_x,
        delta_y_m=candidate.y_m - old_y,
        delta_yaw_rad=wrap_angle(candidate.yaw_rad - old_yaw),
        expected_position_jump_m=position_jump,
        expected_yaw_jump_rad=yaw_jump,
        can_apply=can_apply,
        apply_reason=reason,
    )


@dataclass(frozen=True)
class JobCompletion:
    """任务终态与 extnav 写入证据分开，任务失败不撤销已生效的修正。"""

    success: bool
    outcome: str
    message: str


@dataclass(frozen=True)
class ApplicationOutcome:
    """SetCorrection 的 ACK、权威状态对账或不确定终态。"""

    state: str
    revision: int
    message: str
    confirmed_by_status: bool = False

    def completion(self, *, automatic: bool) -> JobCompletion:
        """窗口记账后按申请来源判断任务是否完成。"""
        if self.state not in _APPLIED_STATES:
            outcome = "application_rejected" if self.state == "rejected" else "application_unknown"
            return JobCompletion(False, outcome, self.message)
        if automatic and not self.confirmed_by_status:
            return JobCompletion(
                False, "applied_ack_without_status",
                self.message + "；自动校准未获权威状态确认，任务失败；不能据 ACK 继续飞行",
            )
        return JobCompletion(True, self.state, self.message)

    def commit_failure(self, reason: str) -> JobCompletion:
        """已确认应用但正式窗口未保存，不能误报为等待对账。"""
        return JobCompletion(
            False, "applied_but_window_commit_failed", f"{self.message}；但本地窗口保存失败：{reason}",
        )

    def superseded(self) -> JobCompletion:
        """旧作业保留应用证据，不再影响当前窗口或判为成功。"""
        return JobCompletion(
            False, "application_superseded",
            f"旧作业应用结果为 {self.state}；会话或窗口已更替，未写入当前窗口，请从新窗口开始",
        )


@dataclass(frozen=True)
class AttemptSnapshot:
    """单次应用的冻结值。预检拒绝不改动候选自身携带的历史应用记录。"""

    candidate: WindowCandidate | None = None
    state: str = "none"
    revision: int = 0
    confirmed_by_status: bool = False
    request_sent: bool = False
    retrying_unknown: bool = False
    increment_window_on_apply: bool = True

    def require_candidate(self) -> WindowCandidate:
        """提交和对账仅用于已冻结的候选。"""
        assert self.candidate is not None
        return self.candidate

    def applied(self) -> bool:
        return self.state in _APPLIED_STATES

    def before_send_failure(self, reason: str, revision: int | None = None) -> ApplicationOutcome:
        """未发送新请求仍不能排除上次未知提交已被应用。"""
        if revision is None:
            revision = self.require_candidate().expected_extnav_revision
        return ApplicationOutcome("unknown" if self.retrying_unknown else "rejected", revision, reason)

    def before_discovery(self, extnav: ExtnavSnapshot, max_age_s: float) -> ApplicationOutcome | None:
        """发现服务前先按冻结候选核对权威状态。"""
        candidate = self.require_candidate()
        ready, reason = extnav.readiness(max_age_s)
        if not ready:
            return self.before_send_failure(reason, extnav.revision)
        if (
            extnav.odin_session_id != candidate.odin_session_id
            or extnav.revision != candidate.expected_extnav_revision
        ):
            return self.before_send_failure(
                "提交前 extnav session/revision 已改变；不能强行刷新 CAS", extnav.revision,
            )
        return None

    def before_send(
        self, extnav: ExtnavSnapshot, max_age_s: float, *, stopped: bool, window_changed: bool,
    ) -> ApplicationOutcome | None:
        """服务发现后再次校验，停止与提交必须由调用方在同一锁内串行处理。"""
        if not self.request_sent and stopped:
            return self.before_send_failure("提交前操作已停止；未发送新的 extnav 请求")
        candidate = self.require_candidate()
        ready, reason = extnav.readiness(max_age_s)
        if (
            not ready or extnav.odin_session_id != candidate.odin_session_id
            or extnav.revision != candidate.expected_extnav_revision or window_changed
        ):
            return self.before_send_failure(
                reason or "发送前 session/window/extnav revision 已改变", extnav.revision,
            )
        return None


class ApplicationAttempt:
    """一项作业独占的冻结候选、发送事实和应用证据。正式窗口由另一对象管理。"""

    def __init__(self, initial: AttemptSnapshot) -> None:
        self._state = initial

    @classmethod
    def sampling(cls, apply: bool) -> ApplicationAttempt:
        return cls(AttemptSnapshot(state="pending" if apply else "not_requested"))

    @classmethod
    def for_saved(
        cls, candidate: WindowCandidate, *, revision: int, retrying_unknown: bool,
    ) -> ApplicationAttempt:
        """保留原先申请时的 CAS 基线和是否需要追加新窗口的判定。"""
        return cls(AttemptSnapshot(
            candidate=replace(
                candidate,
                expected_extnav_revision=candidate.expected_extnav_revision if retrying_unknown else revision,
                application_state="unknown" if retrying_unknown else "pending",
            ),
            state="pending", retrying_unknown=retrying_unknown,
            increment_window_on_apply=not candidate.saved,
        ))

    def snapshot(self) -> AttemptSnapshot:
        return self._state

    def stage(self, candidate: WindowCandidate) -> None:
        """采样冻结或复算保存候选的跳变，尚未向 extnav 提交。"""
        self._state = replace(self._state, candidate=candidate)

    def reject_before_apply(self) -> None:
        """本次预检失败不证明上次未决请求曾被拒绝。"""
        if self._state.retrying_unknown:
            self._state = replace(
                self._state, state="unknown", revision=self._state.require_candidate().expected_extnav_revision,
            )
        else:
            self._state = replace(self._state, state="rejected")

    def begin(self) -> WindowCandidate:
        """在服务发现前进入待确认状态。"""
        pending = replace(self._state.require_candidate(), application_state="pending")
        self._state = replace(self._state, candidate=pending, state="pending")
        return pending

    def mark_sent(self) -> None:
        """仅 call_async 成功返回后记录，发送抛错另按未知事实处理。"""
        self._state = replace(self._state, request_sent=True)

    def resolve(self, outcome: ApplicationOutcome) -> WindowCandidate:
        """先记录 extnav 应用证据，即使后续本地窗口提交失败也保留。"""
        candidate = replace(
            self._state.require_candidate(), application_state=outcome.state,
            application_confirmed_by_status=outcome.confirmed_by_status,
        )
        self._state = replace(
            self._state, candidate=candidate, state=outcome.state,
            confirmed_by_status=outcome.confirmed_by_status, revision=outcome.revision,
        )
        return candidate

    def record_saved(self, candidate: WindowCandidate) -> None:
        """窗口提交成功后换用带保存版本的冻结记录。"""
        self._state = replace(self._state, candidate=candidate, state=candidate.application_state)

    def confirm_late(
        self, extnav: ExtnavSnapshot, *, base_revision: int, max_age_s: float,
    ) -> WindowCandidate | None:
        """终态 ACK 仅在同一版本、同一应用且数值一致的权威状态下升级。"""
        attempt = self._state
        if (
            attempt.state != "applied_ack" or attempt.candidate is None
            or extnav.revision != attempt.revision
            or not extnav.matches(attempt.candidate, base_revision, max_age_s)
        ):
            return None
        return self.resolve(ApplicationOutcome(
            "applied_status", attempt.revision, "", confirmed_by_status=True,
        ))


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
    if candidate.odin_session_id != extnav.odin_session_id:
        return "保存候选 Odin session 已失效"
    if candidate.config_fingerprint != config.config_fingerprint:
        return "保存候选配置指纹已失效"
    if candidate.saved and candidate.saved_window_revision != window_revision:
        return "保存候选不属于当前窗口 revision"
    if not candidate.saved and candidate.base_window_revision != window_revision:
        return "unknown pending 的窗口基线已改变"
    if retrying_unknown and extnav.revision != candidate.expected_extnav_revision:
        # 已核对状态新鲜度。过期只限制重发，不能拒绝核实已应用的事实。
        if status_matches(candidate, extnav, candidate.expected_extnav_revision):
            return ""
        return (
            "unknown 后 extnav 已被其他 revision 覆盖；"
            "不能刷新 CAS 强行重放，未知诊断保持锁存"
        )
    if candidate.aged(now, config.window):
        return "保存候选已过期，不能应用"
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


def _same_application(candidate: WindowCandidate, extnav: ExtnavSnapshot) -> bool:
    """节点已核对状态新鲜度，继续校验接口、身份和实际生效值。"""
    return bool(
        extnav.interface_version == INTERFACE_VERSION
        and extnav.service_available
        and extnav.odin_available
        and extnav.odin_session_id == candidate.odin_session_id
        and extnav.correction_valid
        and extnav.applied_job_id == candidate.application_job_id
        and _same_correction(candidate, extnav)
    )


def status_matches(
    candidate: WindowCandidate, extnav: ExtnavSnapshot, expected_revision: int,
) -> bool:
    """未决提交必须看到严格高于原 CAS 的权威状态。"""
    return extnav.revision > expected_revision and _same_application(candidate, extnav)


def saved_application_active(candidate: WindowCandidate, extnav: ExtnavSnapshot) -> bool:
    """仅已确认并保存的结果可按其确切生效版本识别重复点击。"""
    return (
        candidate.saved and candidate.application_state in _APPLIED_STATES
        and extnav.revision == candidate.expected_extnav_revision
        and _same_application(candidate, extnav)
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
