"""服务实例内的正式校准窗口、待对账候选及版本控制。命令由调用方在同一锁内串行执行。"""

from __future__ import annotations

import time
from dataclasses import dataclass, replace

from .application import ExtnavSnapshot
from .config import WindowSettings
from .window import CalibrationKeyframe, WindowCandidate


@dataclass(frozen=True)
class WindowSnapshot:
    """一次读取得到同一代窗口及其保存、应用记录。"""

    size: int
    revision: int = 0
    successful_calibrations: int = 0
    keyframes: tuple[CalibrationKeyframe, ...] = ()
    saved: WindowCandidate | None = None
    pending: WindowCandidate | None = None
    message: str = "服务实例启动；窗口为空"

    def current_candidate(self) -> WindowCandidate | None:
        """未决申请优先于已经保存的候选。"""
        return self.pending or self.saved

    def state(self) -> str:
        """按原顺序投影窗口状态，未决申请优先。"""
        if self.pending is not None:
            return "application_unknown"
        if not self.keyframes:
            return "empty"
        if len(self.keyframes) == 1:
            return "rough"
        if len(self.keyframes) == 2:
            return "two_point_limited"
        return "refined"

    def sampling_rejection(
        self, *, first: bool, odin_session_id: str, size: int, maximum_size: int,
        tag_id: int, configured: bool,
    ) -> str:
        """保持窗口、会话、长度、Tag 的准入顺序。"""
        if first and self.keyframes:
            return "首次校准仅允许在空窗口执行"
        if not first and not self.keyframes:
            return "后续校准需要同 session 的已有 keyframe"
        if self.keyframes and self.keyframes[0].odin_session_id != odin_session_id:
            return "已有滑窗 Odin session 已失效，必须显式清空后首次校准"
        if not 2 <= size <= maximum_size:
            return "滑窗长度超出配置范围"
        if self.keyframes and size != self.size:
            return "窗口非空时滑窗长度已锁定"
        if not configured:
            return f"tag_pose.csv 未配置 Tag {tag_id}"
        if any(item.tag_id == tag_id for item in self.keyframes):
            return "当前窗口已含相同 Tag ID，不能增加独立基线"
        return ""


class CalibrationWindow:
    """独占正式窗口及其应用记录，不持有任务、服务或采集资源。"""

    def __init__(self, initial: WindowSnapshot) -> None:
        self._state = initial
        # 间隔与跨度只用于抑制重复告警，不参与准入或清窗。
        self._time_warning: tuple[int, bool, bool] | None = None

    def snapshot(self) -> WindowSnapshot:
        return self._state

    def select_size(self, size: int) -> None:
        """采样准入后即选定窗口长度，采集失败也保留。"""
        self._state = replace(self._state, size=size)

    def invalidate(self, reason: str) -> bool:
        """清空正式及未决候选，空窗同样推进版本以拦截旧请求。"""
        previous = self._state
        self._state = WindowSnapshot(previous.size, revision=previous.revision + 1, message=reason)
        return bool(
            previous.keyframes or previous.saved is not None or previous.pending is not None
            or previous.successful_calibrations
        )

    def commit(
        self, candidate: WindowCandidate, *, base_revision: int, odin_session_id: str,
        config_fingerprint: str, extnav: ExtnavSnapshot, max_age_s: float,
        application_state: str, extnav_revision: int | None,
    ) -> WindowCandidate:
        """仅新窗口通过版本、会话和配置校验后，才同时推进版本和校准次数。"""
        previous = self._state
        if previous.revision != base_revision:
            raise RuntimeError("保存前 window revision 已改变，旧窗口保持不变")
        ready, reason = extnav.readiness(max_age_s)
        if not ready or extnav.odin_session_id != odin_session_id:
            raise RuntimeError(reason or "保存前 Odin session 已改变")
        if candidate.config_fingerprint != config_fingerprint:
            raise RuntimeError("保存前配置指纹已改变")
        revision = previous.revision + 1
        count = previous.successful_calibrations + 1
        saved = replace(
            candidate, saved=True, saved_window_revision=revision,
            expected_extnav_revision=int(extnav_revision) if extnav_revision is not None else extnav.revision,
            application_state=application_state,
        )
        self._state = replace(
            previous, revision=revision, successful_calibrations=count,
            keyframes=candidate.keyframes, saved=saved,
            message=f"已保存第 {count} 次校准；窗口 {len(candidate.keyframes)}/{previous.size}",
        )
        return saved

    def begin_application(self, candidate: WindowCandidate) -> None:
        """提交前先展示冻结候选，在收到证据前阻止覆盖。"""
        self._state = replace(self._state, pending=candidate)

    def confirm_saved(self, candidate: WindowCandidate, revision: int) -> WindowCandidate:
        """应用保存候选只更新应用记录，沿用原先不推进窗口版本和校准次数的语义。"""
        saved = replace(
            candidate, saved=True, saved_window_revision=self._state.revision,
            expected_extnav_revision=revision,
        )
        self._state = replace(self._state, saved=saved)
        return saved

    def application_confirmed(self) -> None:
        """保存和写入提交日志完成后才解除未决状态。"""
        self._state = replace(self._state, pending=None)

    def application_rejected(self) -> None:
        """只在仍有已保存的未决候选时更新其事实。"""
        pending = self._state.pending
        saved = self._state.saved
        if pending is not None and pending.saved:
            saved = replace(pending, application_state="rejected")
        self._state = replace(self._state, saved=saved, pending=None)

    def application_unknown(self, candidate: WindowCandidate) -> None:
        """保留原有对账候选，不前移版本。"""
        pending = replace(candidate, application_state="unknown")
        self._state = replace(
            self._state, pending=pending, saved=pending if candidate.saved else self._state.saved,
        )

    def commit_failed_after_apply(self) -> None:
        """extnav 已确认，窗口保存失败不再等同于应用事实未知。"""
        self._state = replace(
            self._state, pending=None,
            message="extnav 已确认应用，但临时窗口未保存；正式窗口保持原状",
        )

    def confirm_by_status(self, candidate: WindowCandidate) -> None:
        """迟到的状态只补充同一应用作业的保存记录。"""
        saved = self._state.saved
        if saved is not None and saved.application_job_id == candidate.application_job_id:
            self._state = replace(self._state, saved=candidate)

    def time_warning(self, settings: WindowSettings) -> tuple[float, float] | None:
        """同一版本、同一超限组合仅返回一次告警数据，窗口保持原样。"""
        state = self._state
        if not state.keyframes:
            return None
        ordered = tuple(sorted(state.keyframes, key=lambda item: item.created_monotonic))
        gap = time.monotonic() - ordered[-1].created_monotonic
        span = ordered[-1].created_monotonic - ordered[0].created_monotonic
        warning = (
            state.revision,
            gap > settings.maximum_keyframe_gap_seconds,
            span > settings.maximum_window_span_seconds,
        )
        changed = warning != self._time_warning
        self._time_warning = warning
        return (gap, span) if changed and any(warning[1:]) else None
