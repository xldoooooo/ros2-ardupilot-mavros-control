"""实机机载服务连接、会话内维护与只读通讯检测。"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from contextlib import contextmanager
from dataclasses import dataclass
from itertools import pairwise

from .config import (
    HARDWARE_DISCOVERY_RANGE,
    HARDWARE_DOMAIN_ID,
    INTERFACE_VERSION,
    ros_setup_files,
)
from .connection_workflow import can_prepare_hardware
from .event_log import EventLog, LogLevel
from .models import VehicleSnapshot
from .process_manager import CleanupReport, ProcessSupervisor
from .ros_controller import GroundStationRosController

StatusCallback = Callable[[LogLevel, str], None]
DoneCallback = Callable[[bool, str], None]

# 机载 ControlStatus 默认 10 Hz；诊断要求至少 5 Hz 且最长断流不超过 0.5 秒。
_COMMUNICATION_OBSERVATION_SECONDS = 3.0
_COMMUNICATION_MIN_RATE_HZ = 5.0
_COMMUNICATION_MAX_GAP_SECONDS = 0.5
_CLEANUP_JOIN_TIMEOUT_SECONDS = 15.0  # 等待并发断开的上限，覆盖租约释放、进程与 DDS 收尾。


@dataclass(frozen=True)
class _CommunicationMetrics:
    """一次纯订阅通讯检测的状态样本、速率、最大间隔与最终快照。"""

    snapshot: VehicleSnapshot
    samples: int
    rate_hz: float
    max_gap_seconds: float


class _WorkflowCancelled(RuntimeError):
    """内部异常：用户请求断开/清理时中断当前初始化。"""


class _PreflightFailed(RuntimeError):
    """内部异常：依赖检查失败且尚未改变外部环境。"""


class EnvironmentInitializer:
    """锁定实机传输配置，连接、维护和被动检测互斥。"""

    def __init__(
        self,
        ros_controller: GroundStationRosController,
        supervisor: ProcessSupervisor | None = None,
        event_log: EventLog | None = None,
    ) -> None:
        """只管理当前客户端的工作流和显式托管的本地进程。"""
        self._ros = ros_controller
        self._events = event_log or ros_controller.event_log
        self._supervisor = supervisor or ProcessSupervisor(self._events)
        self._state_lock = threading.RLock()
        self._cleanup_condition = threading.Condition()
        self._cleanup_running = False
        self._last_cleanup_report = CleanupReport()
        self._workflow_thread: threading.Thread | None = None
        self._workflow_name: str | None = None
        self._cancel_event = threading.Event()

    @property
    def busy(self) -> bool:
        """指示连接/初始化线程是否仍在执行。"""
        with self._state_lock:
            thread = self._workflow_thread
            return thread is not None and thread.is_alive()

    def initialize_hardware(
        self,
        status: StatusCallback,
        done: DoneCallback,
    ) -> bool:
        """只建立机载控制会话，原点配置由连接后的维护流程接收。"""
        return self._start_workflow(
            "hardware",
            lambda: self._hardware_workflow(status),
            status,
            done,
        )

    def test_hardware_communication(
        self,
        status: StatusCallback,
        done: DoneCallback,
    ) -> bool:
        """异步检测实机状态/日志链路，不申请租约、发命令或管理进程。"""
        return self._start_workflow(
            "communication",
            lambda: self._communication_workflow(status),
            status,
            done,
            operation_label="通讯检测",
        )

    def maintain_hardware_connection(
        self,
        origin: tuple[float, float, float],
        status: StatusCallback,
        done: DoneCallback,
    ) -> bool:
        """在已有实机会话内恢复消息频率与原点设置。"""
        return self._start_workflow(
            "hardware-maintenance",
            lambda: self._hardware_maintenance_workflow(origin),
            status,
            done,
            operation_label="实机连接维护",
        )

    def cancel_hardware_communication_test(self) -> bool:
        """只请求结束纯订阅检测，不释放租约或触碰任何受管进程。"""
        with self._state_lock:
            thread = self._workflow_thread
            if (
                self._workflow_name != "communication"
                or thread is None
                or not thread.is_alive()
            ):
                return False
            self._cancel_event.set()
        self._events.warn("environment", "操作者请求终止实机通讯检测")
        return True

    def _start_workflow(
        self,
        name: str,
        workflow: Callable[[], str],
        status: StatusCallback,
        done: DoneCallback,
        *,
        operation_label: str = "实机连接",
    ) -> bool:
        """保证工作流互斥；诊断与已有会话维护各自保留原有生命周期。"""
        with self._state_lock:
            if self._workflow_thread is not None and self._workflow_thread.is_alive():
                self._events.warn("environment", "已有初始化/连接流程正在执行")
                done(False, "已有初始化/连接流程正在执行")
                return False
            self._cancel_event = threading.Event()
            self._workflow_name = name

            def runner() -> None:
                try:
                    message = workflow()
                except _WorkflowCancelled:
                    # 连接与维护只有 cleanup() 能取消，释放和停机由调用方统一完成。
                    message = f"{operation_label}已取消"
                    if name == "communication":
                        message += "；未申请控制权、未发送命令，未管理任何进程"
                    self._events.warn("environment", message)
                    done(False, message)
                except Exception as exc:  # noqa: BLE001 - 线程边界必须通知界面工作流已结束。
                    preflight = isinstance(exc, _PreflightFailed)
                    message = f"{operation_label}{'前检查' if preflight else ''}失败: {exc}"
                    if name == "hardware":
                        self._publish_status(status, LogLevel.WARN, f"{message}，正在断开本地会话")
                        message += self._cleanup_suffix(self._terminate_environment_session())
                    elif name == "hardware-maintenance":
                        message += "；保留当前会话，稍后重试"
                    elif not preflight:
                        message += "；未申请控制权、未发送命令，未启动/停止任何进程"
                    self._events.error("environment", message)
                    done(False, message)
                else:
                    self._events.info("environment", message)
                    done(True, message)
                finally:
                    with self._state_lock:
                        if self._workflow_thread is threading.current_thread():
                            self._workflow_name = None

            self._workflow_thread = threading.Thread(
                target=runner,
                name=f"ground-station-{name}-init",
                daemon=True,
            )
            self._workflow_thread.start()
            return True

    def cleanup(self) -> CleanupReport:
        """取消工作流、释放租约并销毁当前 DDS context。"""
        self._events.info("environment", "请求断开实机连接并释放控制租约")
        with self._state_lock:
            self._cancel_event.set()
            workflow_thread = self._workflow_thread
        if (
            workflow_thread is not None
            and workflow_thread.is_alive()
            and workflow_thread is not threading.current_thread()
        ):
            workflow_thread.join(timeout=6.0)
        return self._terminate_environment_session()

    def _hardware_workflow(self, status: StatusCallback) -> str:
        """连接以唯一机载服务和持权为界，飞控初始化在会话内独立进行。"""
        self._check_cancelled()
        try:
            self._ensure_ros_ready()
            result = self._supervisor.run_checked(
                ["ros2", "pkg", "prefix", "guided_interfaces"], setup_files=ros_setup_files()
            )
            if result.returncode != 0:
                detail = result.stdout.strip() or "package not found"
                raise RuntimeError(f"ROS 包 guided_interfaces 不可用: {detail}")
        except Exception as exc:
            raise _PreflightFailed(str(exc)) from exc

        # 依赖检查可能慢于断开请求，复用取消锁，避免断开后重新申请控制权。
        with self._state_lock:
            self._check_cancelled()
            self._ros.enable_remote_logs()
            self._ros.enable_control()

        self._publish_status(
            status, LogLevel.INFO, "1/2 正在等待局域网机载控制服务..."
        )
        self._wait_onboard(30.0)
        snapshot = self._ros.snapshot()
        if snapshot.interface_version != INTERFACE_VERSION:
            raise RuntimeError(
                f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
                f"机载端 {snapshot.interface_version or '--'}"
            )

        self._publish_status(
            status, LogLevel.INFO, "2/2 正在申请单一控制权..."
        )
        self._wait_control_authority(15.0)
        return "实机机载服务连接完成，已获得控制权，等待飞行自检"

    def _check_hardware_maintenance_ready(self) -> None:
        """每次维护请求前重新确认当前实机会话在线、持权且未解锁落地。"""
        self._check_cancelled()
        snapshot = self._ros.snapshot()
        if not self._ros.ready or self._ros.domain_id != HARDWARE_DOMAIN_ID or not can_prepare_hardware(snapshot):
            raise RuntimeError("等待实机会话在线、持权、未解锁且落地后再维护")

    def _hardware_maintenance_workflow(self, origin: tuple[float, float, float]) -> str:
        """在每次维护请求前复核控制权限和飞行状态。"""
        self._check_hardware_maintenance_ready()
        rate_result = self._wait_ticket(self._ros.request_set_rates(), 25.0)
        if rate_result is None or not rate_result.success:
            raise RuntimeError(rate_result.message if rate_result is not None else "消息频率配置超时")
        self._check_hardware_maintenance_ready()
        origin_result = self._wait_ticket(self._ros.request_set_gp_origin(*origin), 10.0)
        if origin_result is None or not origin_result.success:
            raise RuntimeError(origin_result.message if origin_result is not None else "飞控原点设置超时")
        return "实机连接维护完成；原 ROS 会话与控制租约保持"

    def _communication_workflow(self, status: StatusCallback) -> str:
        """仅订阅并测量实机状态/日志链路，禁止任何控制或进程生命周期调用。"""
        self._check_cancelled()
        try:
            if self._ros.control_enabled:
                raise RuntimeError("当前客户端已有控制会话，请先正常断开后再检测")
            self._ensure_ros_ready()
            snapshot = self._ros.snapshot()
            if self._ros.control_enabled or snapshot.control_authority:
                raise RuntimeError("当前客户端已有控制会话，请先正常断开后再检测")
        except Exception as exc:
            raise _PreflightFailed(str(exc)) from exc

        self._check_cancelled()
        existing_events = self._events.snapshot()
        starting_log_sequence = existing_events[-1].sequence if existing_events else 0
        self._ros.enable_remote_logs()
        try:
            self._publish_status(
                status,
                LogLevel.INFO,
                "1/2 正在被动等待机载 ControlStatus；不申请租约或发送命令...",
            )
            self._wait_onboard(15.0)
            snapshot = self._ros.snapshot()
            if snapshot.interface_version != INTERFACE_VERSION:
                raise RuntimeError(
                    f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
                    f"机载端 {snapshot.interface_version or '--'}"
                )

            self._publish_status(
                status,
                LogLevel.INFO,
                "2/2 正在测量 3 秒状态流并接收远端日志；全程零控制命令...",
            )
            metrics = self._observe_communication_link(
                _COMMUNICATION_OBSERVATION_SECONDS
            )
            remote_log_count = sum(
                event.source.startswith("remote-rosout:")
                for event in self._events.events_after(starting_log_sequence)
            )
            armed_state = "已武装（仅观测）" if metrics.snapshot.armed else "未武装"
            fcu_state = "已连接" if metrics.snapshot.connected else "未连接"
            lease_state = metrics.snapshot.lease_owner or "无"
            return (
                "实机通讯链路检测通过："
                f"ControlStatus {metrics.samples} 条 / {metrics.rate_hz:.2f} Hz，"
                f"最大接收间隔 {metrics.max_gap_seconds * 1000.0:.1f} ms；"
                f"飞控{fcu_state}、{armed_state}，租约持有者 {lease_state}，"
                f"检测窗收到远端日志 {remote_log_count} 条；"
                "未申请控制权、未发送心跳/维护/飞行指令，未管理任何进程"
            )
        finally:
            self._ros.disable_remote_logs()

    def _ensure_ros_ready(self) -> None:
        """按需建立实机 DDS context，启动返回后复核实际域。"""
        if not self._ros.ready or self._ros.domain_id != HARDWARE_DOMAIN_ID:
            self._events.info(
                "ros",
                f"正在按需启动 ROS 2 客户端：domain={HARDWARE_DOMAIN_ID}，"
                f"发现={HARDWARE_DISCOVERY_RANGE}",
            )
            self._ros.start(
                domain_id=HARDWARE_DOMAIN_ID,
                discovery_range=HARDWARE_DISCOVERY_RANGE,
            )
        if not self._ros.ready:
            raise RuntimeError(
                f"地面站 ROS 客户端未就绪: {self._ros.error or '未知原因'}"
            )
        if self._ros.domain_id != HARDWARE_DOMAIN_ID:
            raise RuntimeError(
                f"ROS context domain 错误：期望 {HARDWARE_DOMAIN_ID}，实际 {self._ros.domain_id}"
            )

    def _observe_communication_link(self, duration: float) -> _CommunicationMetrics:
        """在有界窗口内只读统计新状态样本，持续验证未进入本客户端控制态。"""
        start_count, _ = self._ros.status_observation()
        started_at = time.monotonic()
        deadline = started_at + duration
        latest = self._ros.snapshot()
        while time.monotonic() < deadline:
            self._check_cancelled()
            latest = self._ros.snapshot()
            self._raise_on_endpoint_conflict(latest)
            if not latest.onboard_available:
                raise RuntimeError("检测期间机载 ControlStatus 中断")
            if self._ros.control_enabled or latest.control_authority:
                raise RuntimeError("通讯检测期间客户端意外进入控制态，已立即中止")
            self._cancel_event.wait(0.05)

        self._check_cancelled()
        ended_at = time.monotonic()
        end_count, receive_times = self._ros.status_observation()
        samples = max(0, end_count - start_count)
        elapsed = max(ended_at - started_at, 1e-6)
        window_times = [
            stamp for stamp in receive_times if started_at <= stamp <= ended_at
        ]
        gap_points = [started_at, *window_times, ended_at]
        max_gap = max(later - earlier for earlier, later in pairwise(gap_points))
        rate_hz = samples / elapsed
        minimum_samples = max(3, int(elapsed * _COMMUNICATION_MIN_RATE_HZ + 0.999))
        if samples < minimum_samples:
            raise RuntimeError(
                f"状态接收频率过低：{samples} 条/{elapsed:.2f}s "
                f"({rate_hz:.2f} Hz)，要求至少 {_COMMUNICATION_MIN_RATE_HZ:.1f} Hz"
            )
        if max_gap > _COMMUNICATION_MAX_GAP_SECONDS:
            raise RuntimeError(
                f"状态接收出现 {max_gap * 1000.0:.1f} ms 断流，"
                f"上限 {_COMMUNICATION_MAX_GAP_SECONDS * 1000.0:.0f} ms"
            )
        return _CommunicationMetrics(latest, samples, rate_hz, max_gap)

    def _wait_onboard(self, timeout: float) -> None:
        """等待新鲜且版本明确的机载聚合状态。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            snapshot = self._ros.snapshot()
            self._raise_on_endpoint_conflict(snapshot)
            if snapshot.onboard_available:
                return
            self._cancel_event.wait(0.1)
        raise RuntimeError("等待机载控制服务超时")

    def _wait_control_authority(self, timeout: float) -> None:
        """等待本客户端获得机载端唯一控制租约。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            snapshot = self._ros.snapshot()
            self._raise_on_endpoint_conflict(snapshot)
            if snapshot.control_authority:
                return
            self._cancel_event.wait(0.1)
        snapshot = self._ros.snapshot()
        detail = self._ros.lease_error or f"当前持有者: {snapshot.lease_owner or '无'}"
        raise RuntimeError(f"无法获得机载控制权: {detail}")

    def _wait_ticket(self, ticket: int, timeout: float):
        """可取消地等待机载命令结果。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            result = self._ros.wait_for_result(ticket, timeout=0.2)
            if result is not None:
                return result
        return None

    @staticmethod
    def _raise_on_endpoint_conflict(snapshot: VehicleSnapshot) -> None:
        """重复机载状态发布者意味着环境混合，所有连接工作流必须失败关闭。"""
        if snapshot.endpoint_conflict:
            raise RuntimeError(
                "检测到多个 /onboard_control/status 发布者，已禁止控制传输"
            )

    def _check_cancelled(self) -> None:
        """在每个可取消等待点抛出内部取消异常。"""
        if self._cancel_event.is_set():
            raise _WorkflowCancelled()

    def _terminate_environment_session(self) -> CleanupReport:
        """合并并发断开。任一环节失败仍尝试释放资源并销毁 DDS context。"""
        with self._cleanup_condition:
            if self._cleanup_running:
                deadline = time.monotonic() + _CLEANUP_JOIN_TIMEOUT_SECONDS
                while self._cleanup_running:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        return CleanupReport(
                            errors=("等待正在执行的本地清理超时",)
                        )
                    self._cleanup_condition.wait(timeout=remaining)
                return self._last_cleanup_report
            self._cleanup_running = True

        errors: list[str] = []
        process_report = CleanupReport()
        report = CleanupReport(errors=("本地清理未生成结果",))

        @contextmanager
        def cleanup_step(action: str):
            try:
                yield
            except Exception as exc:  # noqa: BLE001 - 任一组件收尾异常都不能跳过其余清理。
                errors.append(f"{action}异常: {exc}")

        try:
            with cleanup_step("关闭远端日志订阅"):
                self._ros.disable_remote_logs()
            with cleanup_step("释放控制租约"):
                if not self._ros.release_control(timeout=1.0):
                    errors.append(self._ros.lease_error or "未确认控制租约释放")
            with cleanup_step("本地进程清理"):
                process_report = self._supervisor.terminate_all()
            with cleanup_step("停止 ROS 客户端"):
                self._ros.stop()
            report = CleanupReport(
                managed_stopped=process_report.managed_stopped,
                errors=(*process_report.errors, *errors),
            )
        finally:
            with self._cleanup_condition:
                self._last_cleanup_report = report
                self._cleanup_running = False
                self._cleanup_condition.notify_all()
        return report

    def _publish_status(
        self, callback: StatusCallback, level: LogLevel, message: str
    ) -> None:
        """由环境源端同步生成等级，再把同一事件转交界面状态栏。"""
        self._events.emit(level, "environment", message)
        callback(level, message)

    @staticmethod
    def _cleanup_suffix(report: CleanupReport) -> str:
        """将本地清理结果压缩为错误消息后缀。"""
        if report.success:
            return "；本地 ROS 连接已断开，远端机载服务未终止"
        return "；本地清理失败: " + "；".join(report.errors)
