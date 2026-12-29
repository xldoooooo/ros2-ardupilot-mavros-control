"""机载服务重启与定位切换的回读判定，独立于窗口和服务请求。"""

from dataclasses import dataclass, replace
import time
from typing import NamedTuple

from .models import VehicleSnapshot


# Odin 启动与地图加载有时需要超过一分钟。
_RESTART_TIMEOUT_SECONDS = 120.0
# 受理后首秒内的状态可能来自原节点。
_STATUS_DELAY_SECONDS = 1.0


@dataclass(frozen=True)
class _Attempt:
    target: str
    started: float
    same_mode: bool
    disconnected: bool = False


class RestartResult(NamedTuple):
    success: bool
    message: str


class NavigationRestart:
    """每轮重启独占断连证据。服务受理本身不代表重连完成。"""

    def __init__(self) -> None:
        self._attempt: _Attempt | None = None

    @property
    def target(self) -> str | None:
        return self._attempt.target if self._attempt else None

    @property
    def same_mode(self) -> bool:
        return self._attempt is not None and self._attempt.same_mode

    def start(self, target: str, *, same_mode: bool) -> None:
        self._attempt = _Attempt(target, time.monotonic(), same_mode)

    def clear(self) -> None:
        self._attempt = None

    def observe(self, snapshot: VehicleSnapshot) -> RestartResult | None:
        """沿用失败、恢复、超时的优先级，同模式须先看到断连再看到就绪。"""
        attempt = self._attempt
        if attempt is None:
            return None
        elapsed = time.monotonic() - attempt.started
        # 快速重启可能短于遥测过期时间，租约中断也作为断连证据。
        if not attempt.disconnected and (
            not snapshot.onboard_available or not snapshot.connected or not snapshot.lease_active
        ):
            attempt = replace(attempt, disconnected=True)
            self._attempt = attempt
        if elapsed <= _STATUS_DELAY_SECONDS:
            return None
        target = attempt.target
        if snapshot.status_message.startswith("定位切换失败："):
            result = RestartResult(False, snapshot.status_message)
        elif (snapshot.onboard_available and snapshot.connected
              and snapshot.navigation_frame == target and snapshot.control_authority
              and (not attempt.same_mode or (attempt.disconnected and snapshot.navigation_ready))):
            message = (f"机载服务已重新连接并恢复控制权，请核对 {target} 定位和原点"
                       if attempt.same_mode else f"已恢复 {target} 机载连接与控制权；航点数值保持不变")
            result = RestartResult(True, message)
        elif elapsed > _RESTART_TIMEOUT_SECONDS:
            result = RestartResult(False, "未能确认机载重连，请检查机载服务和控制权")
        else:
            return None
        self.clear()
        return result
