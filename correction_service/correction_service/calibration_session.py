"""服务实例内的自动校准独占、租约、来源退休与请求序号。命令由节点持锁串行处理。"""

from __future__ import annotations

import time
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class OwnerSnapshot:
    """租约过期仅请求停止，任务线程退出后才清空来源。"""

    source_id: str = ""
    deadline: float = 0.0
    releasing: bool = False


class CalibrationSession:
    """独占当前租约和服务实例内的来源历史，不持有任何作业或线程。"""

    def __init__(self, lease_seconds: float) -> None:
        self._lease_seconds = lease_seconds
        self._owner = OwnerSnapshot()
        # 退休来源保留到服务重启，阻止释放后迟到事务重新取得手动写权限。
        self._retired: set[str] = set()
        self._last_sequences: dict[str, int] = {}

    def snapshot(self) -> OwnerSnapshot:
        return self._owner

    def is_automatic(self, source_id: str) -> bool:
        """申请发出后 owner 可能已释放，完成证据仍按原自动来源判定。"""
        return bool(source_id) and (source_id == self._owner.source_id or source_id in self._retired)

    def release_due(self) -> bool:
        """租约已过期或已开始释放时继续检查任务线程。"""
        owner = self._owner
        return bool(owner.source_id) and (owner.releasing or time.monotonic() >= owner.deadline)

    def begin_release(self) -> bool:
        """先退休再发送一次异步停止，重复检查只等线程退出。"""
        if self._owner.releasing or not self._owner.source_id:
            return False
        self._owner = replace(self._owner, releasing=True)
        self._retired.add(self._owner.source_id)
        return True

    def finish_release(self) -> None:
        """由调用方在任务不再运行且释放审计完成后调用。"""
        assert self._owner.releasing
        self._owner = OwnerSnapshot()

    def prepare_change(self, source: str, *, acquire: bool, instance_matches: bool) -> str:
        """取消即退休该来源，哪怕另一来源仍独占。空字符串表示可继续处理。"""
        if not source or not instance_matches:
            return "source_id 不能为空且 service instance 必须匹配"
        if not acquire:
            self._retired.add(source)
        owner = self._owner
        if owner.source_id and source != owner.source_id:
            reason = f"自动校准已由 {owner.source_id} 独占"
            if not acquire:
                reason += "；本请求来源已取消，不影响当前 owner"
            return reason
        if acquire:
            if source in self._retired:
                return "自动校准来源已释放或过期，不能恢复；请使用新的 source_id"
            if owner.releasing:
                return "owner 正在释放，不能续租恢复已取消任务"
        return ""

    def acquire(self, source: str, *, blocked: bool) -> str:
        """新独占不能劫持既有任务；先记录来源，审计完成后才开始计时。"""
        assert source and not self._owner.source_id and source not in self._retired
        if blocked:
            return "已有活动 job 或 application_unknown，不能取得 owner"
        self._owner = OwnerSnapshot(source)
        return ""

    def renew(self) -> None:
        """首次取得和同源续租均从本次受理时刻重新计时。"""
        assert self._owner.source_id and not self._owner.releasing
        self._owner = replace(self._owner, deadline=time.monotonic() + self._lease_seconds)

    def validate_writer(self, source_id: str) -> tuple[bool, str]:
        """独占、释放中或已退休的来源按原优先级检查，不消费请求序号。"""
        source = source_id.strip()
        owner = self._owner
        if owner.source_id:
            if owner.releasing:
                return False, "自动校准正在停止并释放资源，请等待任务线程结束"
            if source != owner.source_id:
                return False, f"自动校准独占中：{owner.source_id}；手动面板只读"
        if source in self._retired:
            return False, "自动校准来源已释放或过期；新操作必须使用新的 source_id"
        return True, ""

    def last_sequence(self, source_id: str) -> int | None:
        return self._last_sequences.get(source_id.strip())

    def accept_write(self, source_id: str, sequence: int) -> tuple[bool, str]:
        """来源通过检查才消费序号，后续实例或窗口校验失败也不返还。"""
        accepted, reason = self.validate_writer(source_id)
        if not accepted:
            return False, reason
        source = source_id.strip()
        if not source or sequence <= 0:
            return False, "source_id 不能为空且 sequence 必须大于零"
        previous = self._last_sequences.get(source, 0)
        if sequence <= previous:
            return False, f"重复或乱序请求：{sequence} <= {previous}"
        self._last_sequences[source] = sequence
        return True, ""
