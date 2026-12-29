"""一次校准的阶段、计数、停止决策和终态。时钟、线程信号与发布由调用方处理。"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .application import JobCompletion


class JobPhase(Enum):
    """ROS 数值仅在投影层映射。停止采集期间仍属于活动任务。"""

    STARTING = "starting"
    SAMPLING = "sampling"
    CONVERGED = "converged"
    STOPPING = "stopping"
    APPLYING = "applying"
    SUCCEEDED = "succeeded"
    FAILED = "failed"

    @property
    def active(self) -> bool:
        return self not in (JobPhase.SUCCEEDED, JobPhase.FAILED)


class StopEffect(Enum):
    """只有提交前的取消需要通知等待中的工作线程。"""

    IGNORE = auto()
    SIGNAL = auto()
    RECONCILE = auto()


class UserStopped(Exception):
    """显式取消与运行故障、节点退出走不同的终态。"""


@dataclass(frozen=True)
class JobSnapshot:
    """可留存的任务事实，不持有资源、任务线程或可写候选。"""

    phase: JobPhase
    message: str
    last_error: str
    outcome: str
    finished_monotonic: float
    user_stop: bool
    failure_reason: str
    frames_received: int
    samples_accepted: int
    samples_rejected: int
    window_saved: bool
    resources_released: bool


class JobLifecycle:
    """每个请求独占一份。沿用调用方的锁，锁外采集计数和释放结果只写各自字段。"""

    def __init__(self, message: str = "正在准备操作") -> None:
        self._phase = JobPhase.STARTING
        self._message = message
        self._last_error = ""
        self._outcome = "running"
        self._finished_monotonic = 0.0
        self._user_stop = False
        self._failure_reason = ""
        self._frames_received = 0
        self._samples_accepted = 0
        self._samples_rejected = 0
        self._window_saved = False
        self._resources_released = False

    @property
    def active(self) -> bool:
        return self._phase.active

    def snapshot(self) -> JobSnapshot:
        """低频状态、结果和审计按各自原来的时点取值，允许终态之后补齐 ACK 证据。"""
        return JobSnapshot(
            self._phase, self._message, self._last_error, self._outcome, self._finished_monotonic,
            self._user_stop, self._failure_reason, self._frames_received, self._samples_accepted,
            self._samples_rejected, self._window_saved, self._resources_released,
        )

    def request_stop(self, reason: str, *, request_sent: bool) -> StopEffect:
        """已发送的应用必须继续等对账，不能把停止请求视为远端回滚。"""
        if not self.active:
            return StopEffect.IGNORE
        self._user_stop = True
        if request_sent:
            self._message = f"{reason}；应用已发出，继续等待 ACK/状态对账"
            return StopEffect.RECONCILE
        self._phase = JobPhase.STOPPING
        self._message = f"{reason}；正在丢弃临时 keyframe 并释放资源"
        return StopEffect.SIGNAL

    def fail(self, reason: str) -> bool:
        """仅首次异步故障要求唤醒线程，首因保留到工作线程判定终态。"""
        if self._failure_reason:
            return False
        self._failure_reason = self._last_error = reason
        return True

    def check_interruption(self, *, request_sent: bool) -> None:
        """先处理原生故障。显式取消只在实际发送前中断提交。"""
        if self._failure_reason:
            raise RuntimeError(self._failure_reason)
        if self._user_stop and not request_sent:
            raise UserStopped

    def received_frame(self) -> None:
        self._frames_received += 1

    def camera_ready(self) -> None:
        self._phase = JobPhase.SAMPLING
        self._message = "正在采集当前 Tag 停留段并生成单一 keyframe"

    def accepted_sample(self) -> None:
        # 原顺序先计数，质量快照发布成功之后再写显示消息。
        self._samples_accepted += 1

    def quality_published(self, reason: str) -> None:
        self._message = reason

    def rejected_sample(self, reason: str) -> None:
        self._samples_rejected += 1
        self._message = reason

    def converged(self) -> None:
        self._phase = JobPhase.CONVERGED
        self._message = "停留段收敛，正在冻结滑窗候选"

    def releasing_capture(self, failure: str) -> None:
        self._phase = JobPhase.STOPPING
        self._message = f"{failure or '候选已冻结'}；正在释放采集资源"

    def capture_closed(self, released: bool) -> None:
        self._resources_released = released

    def cancelled_before_commit(self) -> None:
        self._outcome = "stopped_before_commit"

    def cancelled_saved_application(self) -> None:
        self._outcome = "stopped_before_apply"

    def window_committed(self) -> None:
        self._window_saved = True

    def dry_run_saved(self) -> None:
        self._outcome = "saved_unapplied"

    def applying(self) -> None:
        self._phase = JobPhase.APPLYING
        self._message = "资源已释放；正在提交冻结候选并等待 ACK/权威状态对账"

    def application_completed(self, completion: JobCompletion) -> None:
        """应用结果先于终态审计写入，应用成功仍可能伴随本地提交失败。"""
        self._outcome = completion.outcome

    def finish(self, *, now: float, success: bool, message: str) -> None:
        """冻结耗时并保留已知的取消、应用或提交结果。线程退出由适配器另行确认。"""
        self._finished_monotonic = now
        self._message = message
        self._last_error = "" if success else message
        self._phase = JobPhase.SUCCEEDED if success else JobPhase.FAILED
        if not success and self._outcome == "running":
            self._outcome = "failed"

    def confirmed_late(self) -> None:
        """迟到证据只升级普通 ACK，不能恢复缺少权威确认而失败的自动作业。"""
        if self._outcome == "applied_ack":
            self._outcome = "applied_status"
