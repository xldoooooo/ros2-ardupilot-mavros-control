"""地面控制租约的显式授权、申请、续租与释放进度。"""

from __future__ import annotations

import threading
import time
import uuid
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial

from .config import HEARTBEAT_PERIOD_SECONDS, INTERFACE_VERSION, LEASE_DURATION_MS
from .event_log import EventLog
from .models import VehicleSnapshot

# 留两个心跳周期接收在途申请回执，余下退出时间用于确认更高序号的释放。
_ACQUIRE_GRACE_SECONDS = 2 * HEARTBEAT_PERIOD_SECONDS


@dataclass(frozen=True)
class LeaseEndpoints:
    """租约只使用自己的服务、心跳和 ROS 时钟。"""
    node: object
    client: object
    acquire_type: type
    heartbeat_type: type | None = None
    heartbeat_publisher: object | None = None


@dataclass
class LeaseProgress:
    """每次建连从空进度开始，申请和释放回执不跨连接复用。"""
    sequence: int = 0
    future: object | None = None
    acquire_sequence: int = 0  # 未确认申请的首笔序号，超时重试沿用。
    withdrawn_sequence: int = 0  # 已发送但未确认的撤单目标，只用于后续精确撤销。
    last_attempt: float = 0.0
    last_heartbeat: float = 0.0
    grant_generation: int = 0
    grant_hint_deadline: float = 0.0
    last_confirmed_grant: int = 0  # 提示超时后仅作退出释放目标，不能据此续租。
    release_future: object | None = None
    release_generation: int = 0  # 只能确认发起释放的本地控制会话。

    def stop_waiting_for_acquire(self) -> None:
        """停止本地等待。远端仍可能授予本轮申请，保留首笔序号。"""
        if self.future is not None:
            self.future.cancel()
            self.future = None

    @property
    def granted_hint(self) -> bool:
        """申请回执尚未由状态确认时，只信非零代次。"""
        return self.grant_generation != 0

    def confirm_grant(self, sequence: int, generation: int, hint_deadline: float = 0.0) -> None:
        """先前心跳可能刚恢复了授权，但不能据此结清较晚发出的申请。"""
        if sequence >= self.acquire_sequence:
            self.acquire_sequence = 0
        self.withdrawn_sequence = 0
        self.last_confirmed_grant = generation
        self.grant_generation = generation
        self.grant_hint_deadline = hint_deadline

    def clear_grant_hint(self) -> None:
        """丢弃仅在本次连接生效的短暂确认。"""
        self.grant_generation = 0
        self.grant_hint_deadline = 0.0


class ControlLease:
    """同一地面客户端跨连接保留租约序号，通过事件协调观察、控制和释放。"""

    def __init__(self, source_id: str, events: EventLog) -> None:
        """为同一地面来源保存跨连接序号和释放同步信号。"""
        self._source_id = source_id
        # UUID 高位含非零版本位。同名进程重启时不沿用旧实例的租约、票号或回执。
        self.client_instance = uuid.uuid4().int >> 64
        self._events = events
        self.error = ""
        # 同一 source_id 跨 ROS context 保持序号单调递增，避免重连后被判为重复或乱序。
        self._lease_sequence_lock = threading.Lock()
        self._lease_sequence = 0
        # 授权按本实例实际发出的申请或恢复心跳排序。代次可能随机重置，只能比较相等。
        self._grant_sequence = 0
        self._grant_generation = 0
        self._release_requested = threading.Event()
        self._release_finished = threading.Event()
        self._release_confirmed = True  # 仅观察时没有待释放的授权。
        # ROS 客户端默认只观察，完整仿真/实机工作流明确开启后才允许申请租约。
        self._control_enabled = threading.Event()
        self._control_generation = 0

    @property
    def enabled(self) -> bool:
        """仅显式控制会话能续租。"""
        return self._control_enabled.is_set()

    def reset_for_start(self) -> None:
        """新连接默认只观察，保留客户端序号。"""
        self._fence_grants()
        self._release_confirmed = True
        self._release_requested.clear()
        self._release_finished.clear()
        self.disable()

    def notify_context_exit(self) -> None:
        """线程退出只唤醒等待者，不能代替远端确认。"""
        if self._release_requested.is_set():
            self._finish_release("ROS 连接已结束，未确认控制租约释放")

    def _finish_release(self, error: str = "") -> None:
        """先保存本次释放结果，再唤醒等待线程。"""
        self._release_confirmed = not error
        self.error = error
        if error:
            self._events.warn("lease", error)
        self._release_requested.clear()
        self._release_finished.set()

    def disable(self) -> None:
        """停止后续申请和心跳。"""
        self._control_enabled.clear()

    def enable(self) -> None:
        """完整仿真/实机工作流显式允许自动申请控制租约。"""
        if not self.enabled:
            self._control_generation += 1
            self._release_confirmed = False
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
            return self._release_confirmed
        was_enabled = self.enabled
        self.disable()
        # 释放失败也会停止控制，不能把它当成从未申请的观察会话。
        if (not was_enabled and self._release_confirmed
                and not self._release_requested.is_set() and not read_snapshot().control_authority):
            self._release_finished.set()
            self._events.debug("lease", "没有待释放的控制租约，无需发送释放请求")
            return True
        self._events.info("lease", "正在主动释放机载控制租约")
        self._release_confirmed = False
        self._release_finished.clear()
        self._release_requested.set()
        released = self._release_finished.wait(timeout=timeout)
        if not released:
            self.error = "等待控制租约释放确认超时"
            self._events.warn("lease", "等待控制租约释放确认超时")
        return released and self._release_confirmed

    def next_sequence(self, context_sequence: int = 0) -> int:
        """分配跨 context 单调租约序号，并兼容现有上下文的局部计数。"""
        with self._lease_sequence_lock:
            self._lease_sequence = max(
                self._lease_sequence, int(context_sequence)
            ) + 1
            return self._lease_sequence

    def _fence_grants(self) -> None:
        """撤单一旦发送就停止使用此前授权，撤单自身不能证明获权。"""
        with self._lease_sequence_lock:
            self._grant_sequence = self._lease_sequence
            self._grant_generation = 0

    def observe_grant(self, sequence: int, generation: int) -> bool:
        """仅接纳本实例已发出且未被后续授权或撤单取代的持权证据。"""
        with self._lease_sequence_lock:
            if not generation or not 0 < sequence <= self._lease_sequence:
                return False
            if sequence > self._grant_sequence:
                self._grant_sequence = sequence
                self._grant_generation = generation
            return sequence == self._grant_sequence and generation == self._grant_generation

    def _older_grant(self, snapshot: VehicleSnapshot) -> bool:
        """本实例旧持权帧不能授权，也不能作为新持权已经失效的证据。"""
        with self._lease_sequence_lock:
            return (
                snapshot.lease_active and snapshot.lease_owner == self._source_id
                and snapshot.lease_client_instance == self.client_instance
                and 0 < snapshot.lease_grant_sequence < self._grant_sequence
            )

    def bind(
        self, endpoints: LeaseEndpoints, read_snapshot: Callable[[], VehicleSnapshot],
    ) -> Callable[[], None]:
        """给当前 executor 独立的轮询入口，外部无需读取或修改租约进度。"""
        return partial(self.update, endpoints, LeaseProgress(), read_snapshot)

    def update(
        self, endpoints: LeaseEndpoints, state: LeaseProgress, read_snapshot: Callable[[], VehicleSnapshot],
    ) -> None:
        """仅在明确授权后申请/续租，并在关闭前主动释放。"""
        node = endpoints.node
        client = endpoints.client
        now = time.monotonic()

        generation = self._control_generation
        release_future = state.release_future
        if release_future is not None and state.release_generation != generation:
            # 之前的释放超时后可能在同一 ROS 连接重新启用；旧 ACK 不再作为本次的证据。
            release_future.cancel()
            state.release_future = None
            state.clear_grant_hint()
        elif release_future is not None and release_future.done():
            state.clear_grant_hint()
            state.release_future = None
            try:
                response = release_future.result()
                if response and response.granted:
                    state.last_confirmed_grant = 0
                    state.withdrawn_sequence = 0
                    self._finish_release()
                else:
                    reason = response.message if response else "无响应"
                    self._finish_release(f"控制租约释放被拒绝：{reason}")
            except Exception as exc:
                self._finish_release(f"控制租约释放异常：{exc}")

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
            if self._release_requested.is_set():
                self._finish_release(self.error)
            return

        self._poll_acquisition(state, now)

        if snapshot.endpoint_conflict:
            self.error = "检测到多个机载状态发布者，控制传输已禁用"
            self.disable()
            state.clear_grant_hint()
            if self._release_requested.is_set():
                self._finish_release(self.error)
            return

        # 释放已送出或仅观察时，不让延迟状态重新写入本次退出目标。
        if state.release_future is not None or not (self.enabled or self._release_requested.is_set()):
            return

        # 服务响应先于状态消息到达时短暂相信 granted。若机载进程已重启且
        # 一秒后仍未报告本客户端持权，则重新申请租约，避免永久只发无效心跳。
        if snapshot.control_authority:
            # 同一实例的状态也能确认丢失回执的授权及断期恢复后的新代次。
            if self.observe_grant(snapshot.lease_grant_sequence, snapshot.lease_generation):
                state.stop_waiting_for_acquire()
                state.confirm_grant(snapshot.lease_grant_sequence, snapshot.lease_generation)
        elif snapshot.onboard_available and now >= state.grant_hint_deadline and not self._older_grant(snapshot):
            state.clear_grant_hint()
        grant = state.grant_generation

        if self._release_requested.is_set():
            if state.future is not None:
                if now - state.last_attempt < _ACQUIRE_GRACE_SECONDS:
                    return
                state.stop_waiting_for_acquire()
            if not (state.last_confirmed_grant or state.acquire_sequence or state.withdrawn_sequence):
                self._finish_release()
                return
            if not client.service_is_ready():
                self._finish_release("控制租约释放服务不可用")
                return
            try:
                request = self._request(endpoints.acquire_type, node, state, release=True)
                self._fence_grants()
                state.clear_grant_hint()
                state.release_future = client.call_async(request)
                # 再次启用须独立申请。新申请被拒不能证明旧撤单已到达。
                state.withdrawn_sequence = request.cancel_acquire_sequence
                state.acquire_sequence = 0
                state.release_generation = generation
            except Exception as exc:
                self._finish_release(f"控制租约释放发送失败：{exc}")
            return

        # 默认仅观察：即便发现兼容服务，也不申请租约或发布心跳。
        if not self.enabled:
            return

        if state.future is not None and now - state.last_attempt >= LEASE_DURATION_MS / 1000:
            # 丢失申请回执后通过本实例状态续租，未观察到授权则允许重新申请。
            state.stop_waiting_for_acquire()
        if grant and now - state.last_heartbeat >= HEARTBEAT_PERIOD_SECONDS:
            heartbeat = endpoints.heartbeat_type()
            state.sequence = self.next_sequence(state.sequence)
            heartbeat.header.stamp = node.get_clock().now().to_msg()
            heartbeat.source_id = self._source_id
            heartbeat.sequence = state.sequence
            heartbeat.lease_generation = grant
            heartbeat.lease_duration_ms = LEASE_DURATION_MS
            endpoints.heartbeat_publisher.publish(heartbeat)
            state.last_heartbeat = now

        if (
            compatible
            and not grant
            and state.future is None
            and client.service_is_ready()
            and now - state.last_attempt >= 1.0
        ):
            request = self._request(endpoints.acquire_type, node, state, release=False)
            state.future = client.call_async(request)
            state.last_attempt = now

    def _poll_acquisition(self, state: LeaseProgress, now: float) -> None:
        """处理申请回执，允许机载状态稍后抵达。"""
        lease_future = state.future
        if lease_future is not None and lease_future.done():
            try:
                response = lease_future.result()
                if not response or (response.granted and not response.lease_generation):
                    raise ValueError("机载未返回有效持权代次")
                if response.granted:
                    if self.observe_grant(state.sequence, response.lease_generation):
                        state.confirm_grant(state.sequence, response.lease_generation, now + 1.0)
                        self.error = ""
                else:
                    # 只有首笔明确被拒才能排除本轮持权，重试被拒时首笔可能已经获准。
                    if state.sequence == state.acquire_sequence:
                        state.acquire_sequence = 0
                    state.clear_grant_hint()
                    self.error = response.message
            except Exception as exc:
                state.clear_grant_hint()
                self.error = f"控制权申请异常: {exc}"
            state.future = None

    def _request(self, service_type, node, state: LeaseProgress, *, release: bool):
        """申请和释放共用本客户端的序号与发送时钟。"""
        request = service_type.Request()
        state.sequence = self.next_sequence(state.sequence)
        request.stamp = node.get_clock().now().to_msg()
        request.source_id = self._source_id
        request.client_instance = self.client_instance
        request.lease_generation = state.last_confirmed_grant if release else 0
        request.cancel_acquire_sequence = state.acquire_sequence
        if release and not state.acquire_sequence:
            request.cancel_acquire_sequence = state.withdrawn_sequence
        elif not release and not state.acquire_sequence:
            state.acquire_sequence = state.sequence
        request.sequence = state.sequence
        request.lease_duration_ms = LEASE_DURATION_MS
        request.release = release
        return request
