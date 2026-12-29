"""地面控制租约的显式授权、申请、续租与释放进度。"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable

from .config import HEARTBEAT_PERIOD_SECONDS, INTERFACE_VERSION, LEASE_DURATION_MS
from .event_log import EventLog
from .models import VehicleSnapshot


def new_lease_state() -> dict:
    """每个 ROS context 独立保留在途响应、心跳时刻和临时授权提示。"""
    return {
        "sequence": 0,
        "future": None,
        "last_attempt": 0.0,
        "last_heartbeat": 0.0,
        "granted_hint": False,
        "grant_hint_deadline": 0.0,
        "release_future": None,
    }


def _clear_grant_hint(state: dict) -> None:
    state["granted_hint"] = False
    state["grant_hint_deadline"] = 0.0


class ControlLease:
    """同一地面客户端跨连接保留租约序号，通过事件协调观察、控制和释放。"""

    def __init__(self, source_id: str, events: EventLog) -> None:
        self._source_id = source_id
        self._events = events
        self.error = ""
        # 同一 source_id 跨 ROS context 保持序号单调递增，避免重连后被判为重复或乱序。
        self._lease_sequence_lock = threading.Lock()
        self._lease_sequence = 0
        self._release_requested = threading.Event()
        self._release_finished = threading.Event()
        # ROS 客户端默认只观察，完整仿真/实机工作流明确开启后才允许申请租约。
        self._control_enabled = threading.Event()

    @property
    def enabled(self) -> bool:
        return self._control_enabled.is_set()

    def reset_for_start(self) -> None:
        """新连接默认只观察，保留客户端序号。"""
        self._release_requested.clear()
        self._release_finished.clear()
        self.disable()

    def notify_context_exit(self) -> None:
        """ROS 线程退出时唤醒等待释放的调用方。"""
        self._release_finished.set()

    def disable(self) -> None:
        self._control_enabled.clear()

    def enable(self) -> None:
        """完整仿真/实机工作流显式允许自动申请控制租约。"""
        self._release_finished.clear()
        self._release_requested.clear()
        self._control_enabled.set()
        self._events.debug("lease", "已允许自动申请机载控制租约")

    def release(
        self, running: bool, read_snapshot: Callable[[], VehicleSnapshot], timeout: float,
    ) -> bool:
        """主动释放租约但保持状态订阅运行，实机进程不受影响。"""
        if not running:
            self.disable()
            return True
        was_enabled = self.enabled
        self.disable()
        if not was_enabled and not read_snapshot().control_authority:
            # 仅观察会话从未持有租约，断开时不得发送多余 release 请求。
            self._release_finished.set()
            self._events.debug("lease", "仅观察会话没有控制租约，无需发送释放请求")
            return True
        self._events.info("lease", "正在主动释放机载控制租约")
        self._release_finished.clear()
        self._release_requested.set()
        released = self._release_finished.wait(timeout=timeout)
        if not released:
            self._events.warn("lease", "等待控制租约释放确认超时")
        return released

    def next_sequence(self, context_sequence: int = 0) -> int:
        """分配跨 context 单调租约序号，并兼容现有上下文的局部计数。"""
        with self._lease_sequence_lock:
            self._lease_sequence = max(
                self._lease_sequence, int(context_sequence)
            ) + 1
            return self._lease_sequence

    def update(
        self, ros_entities: dict[str, object], state: dict, read_snapshot: Callable[[], VehicleSnapshot],
    ) -> None:
        """仅在明确授权后申请/续租，并在关闭前主动释放。"""
        node = ros_entities["node"]
        client = ros_entities["clients"]["lease"]
        now = time.monotonic()

        release_future = state["release_future"]
        if release_future is not None and release_future.done():
            _clear_grant_hint(state)
            self._release_finished.set()
            self._release_requested.clear()
            state["release_future"] = None

        snapshot = read_snapshot()
        compatible = (
            snapshot.onboard_available
            and snapshot.interface_version == INTERFACE_VERSION
            and not snapshot.endpoint_conflict
        )
        if (
            snapshot.interface_version
            and snapshot.interface_version != INTERFACE_VERSION
        ):
            self.error = (
                f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
                f"机载端 {snapshot.interface_version}"
            )
            return

        self._poll_acquisition(state, now)

        if snapshot.endpoint_conflict:
            self.error = "检测到多个机载状态发布者，控制传输已禁用"
            self.disable()
            _clear_grant_hint(state)
            self._release_requested.clear()
            self._release_finished.set()
            return

        # 服务响应先于状态消息到达时短暂相信 granted。若机载进程已重启且
        # 一秒后仍未报告本客户端持权，则重新申请租约，避免永久只发无效心跳。
        if (
            state["granted_hint"]
            and snapshot.onboard_available
            and not snapshot.control_authority
            and now >= state.get("grant_hint_deadline", 0.0)
        ):
            _clear_grant_hint(state)

        if self._release_requested.is_set():
            # 等待正在途中的 acquire 完成，避免刚获租约便在本地误判为无需释放。
            if state["future"] is not None:
                return
            owns_control = snapshot.control_authority or state["granted_hint"]
            if (
                owns_control
                and state["release_future"] is None
                and client.service_is_ready()
            ):
                request = self._request(ros_entities["AcquireControl"], node, state, release=True)
                state["release_future"] = client.call_async(request)
            elif state["release_future"] is None:
                _clear_grant_hint(state)
                self._release_requested.clear()
                self._release_finished.set()
            return

        # 默认仅观察：即便发现兼容服务，也不申请租约或发布心跳。
        if not self.enabled:
            return

        owns_control = snapshot.control_authority or state["granted_hint"]
        if owns_control and now - state["last_heartbeat"] >= HEARTBEAT_PERIOD_SECONDS:
            heartbeat = ros_entities["ControlHeartbeat"]()
            state["sequence"] = self.next_sequence(state["sequence"])
            heartbeat.header.stamp = node.get_clock().now().to_msg()
            heartbeat.source_id = self._source_id
            heartbeat.sequence = state["sequence"]
            heartbeat.lease_duration_ms = LEASE_DURATION_MS
            ros_entities["heartbeat_publisher"].publish(heartbeat)
            state["last_heartbeat"] = now

        if (
            compatible
            and not owns_control
            and state["future"] is None
            and client.service_is_ready()
            and now - state["last_attempt"] >= 1.0
        ):
            request = self._request(ros_entities["AcquireControl"], node, state, release=False)
            state["future"] = client.call_async(request)
            state["last_attempt"] = now

    def _poll_acquisition(self, state: dict, now: float) -> None:
        """处理申请回执，允许机载状态稍后抵达。"""
        lease_future = state["future"]
        if lease_future is not None and lease_future.done():
            try:
                response = lease_future.result()
                state["granted_hint"] = bool(response and response.granted)
                state["grant_hint_deadline"] = (
                    now + 1.0 if state["granted_hint"] else 0.0
                )
                self.error = "" if state["granted_hint"] else response.message
            except Exception as exc:
                _clear_grant_hint(state)
                self.error = f"控制权申请异常: {exc}"
            state["future"] = None

    def _request(self, service_type, node, state: dict, *, release: bool):
        """申请和释放共用本客户端的序号与发送时钟。"""
        request = service_type.Request()
        state["sequence"] = self.next_sequence(state["sequence"])
        request.stamp = node.get_clock().now().to_msg()
        request.source_id = self._source_id
        request.sequence = state["sequence"]
        request.lease_duration_ms = LEASE_DURATION_MS
        request.release = release
        return request
