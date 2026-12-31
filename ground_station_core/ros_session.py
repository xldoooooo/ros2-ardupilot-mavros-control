"""管理地面 ROS 线程与发现环境。切换域时先终止旧线程，再启动只观察的新连接。"""

from __future__ import annotations

import os
import queue
import threading
import time
from collections.abc import Callable

from .command_results import CommandResults
from .config import HARDWARE_DISCOVERY_RANGE, HARDWARE_DOMAIN_ID, detect_ros_distro
from .control_lease import ControlLease
from .event_log import EventLog
from .models import CommandRequest
from .service_telemetry import BackendTelemetry, VideoTelemetry
from .vehicle_telemetry import VehicleTelemetry
from .waypoint_preview import WaypointPreview

# These optional ROS discovery settings may explicitly point at the aircraft.
# Simulation temporarily removes them and restores the exact launch-time values
# when the same GUI switches back to the hardware transport.
_EXPLICIT_DISCOVERY_ENVIRONMENT = (
    "ROS_STATIC_PEERS",
    "ROS_DISCOVERY_SERVER",
)

class RosSession:
    """串行管理线程和跨域清理。连接内的 ROS 实体、future 和命令序号不存入此对象。"""

    def __init__(
        self, source_id: str, events: EventLog, *, lease: ControlLease, state: VehicleTelemetry,
        video: VideoTelemetry, backend: BackendTelemetry, preview: WaypointPreview,
    ):
        self._source_id = source_id
        self._events = events
        self._lease = lease
        self._state = state
        self._video = video
        self._backend = backend
        self._preview = preview
        self._running = False
        # 同域重建 context 也会换代，重复 start 复用原线程时保持不变。
        self._generation = 0
        self._ready = False
        self._error: str | None = None
        self._thread: threading.Thread | None = None
        self._lifecycle_lock = threading.RLock()
        self._active_domain_id: int | None = None
        self._active_discovery_range = ""
        self._hardware_discovery_environment = {
            name: os.environ.get(name)
            for name in _EXPLICIT_DISCOVERY_ENVIRONMENT
        }
        self._remote_logs_enabled = threading.Event()

    @property
    def running(self) -> bool:
        return self._running

    @property
    def generation(self) -> int:
        """当前客户端内的 ROS 连接代次，不属于线协议。"""
        return self._generation

    @property
    def ready(self) -> bool:
        """指示本地 ROS 2 客户端节点是否已创建。"""
        return self._ready

    @property
    def error(self) -> str | None:
        """返回客户端线程最后一次致命错误。"""
        return self._error

    @property
    def domain_id(self) -> int | None:
        """返回当前 ROS context 的 domain；未启动时返回 None。"""
        return self._active_domain_id

    @property
    def discovery_range(self) -> str:
        """返回当前 ROS context 的发现范围。"""
        return self._active_discovery_range

    def preview_ready(self) -> bool:
        return self.ready and self.domain_id is not None

    def mark_ready(self) -> None:
        self._ready = True

    def report_failure(self, exc: Exception) -> None:
        self._error = str(exc)
        self._events.error("ros", f"ROS 2 客户端线程异常：{exc}")

    def worker_finished(self) -> None:
        """先撤销本地就绪，再唤醒等待租约释放的调用者。"""
        self._running = False
        self._ready = False
        self._lease.notify_context_exit()

    def start(
        self,
        timeout: float = 5.0,
        *,
        worker: Callable[[int], None],
        commands: queue.Queue[CommandRequest],
        results: CommandResults,
        domain_id: int | None = None,
        discovery_range: str | None = None,
    ) -> None:
        """按指定传输隔离启动客户端；domain 变化时安全重建 ROS context。"""
        desired_domain = int(
            os.environ.get("ROS_DOMAIN_ID", HARDWARE_DOMAIN_ID)
            if domain_id is None
            else domain_id
        )
        desired_discovery = str(
            os.environ.get(
                "ROS_AUTOMATIC_DISCOVERY_RANGE", HARDWARE_DISCOVERY_RANGE
            )
            if discovery_range is None
            else discovery_range
        ).strip().upper()
        if not 0 <= desired_domain <= 232:
            raise ValueError("ROS domain 必须在 [0, 232] 范围内")
        if desired_discovery not in {"LOCALHOST", "SUBNET"}:
            raise ValueError("ROS 发现范围只能是 LOCALHOST 或 SUBNET")

        with self._lifecycle_lock:
            same_transport = (
                self._running
                and self._active_domain_id == desired_domain
                and self._active_discovery_range == desired_discovery
            )
            old_thread_alive = self._thread is not None and self._thread.is_alive()
            if not same_transport and (self._running or old_thread_alive):
                self._events.info(
                    "ros",
                    f"正在从 domain {self._active_domain_id} 切换到 "
                    f"domain {desired_domain}",
                )
                self.stop()

            if not same_transport:
                self.apply_transport_environment(
                    desired_domain, desired_discovery
                )
                self._reset_observations()
                self._discard_queued(commands, results)
                self._generation += 1
                self._active_domain_id = desired_domain
                self._active_discovery_range = desired_discovery
                self._events.info(
                    "ros",
                    f"正在启动 ROS 2 客户端：{self._source_id}；"
                    f"domain={desired_domain}，发现={desired_discovery}",
                )
                self._running = True
                self._ready = False
                self._error = None
                self._lease.reset_for_start()
                self._remote_logs_enabled.clear()
                self._preview.reset()
                self._thread = threading.Thread(
                    target=worker,
                    args=(desired_domain,),
                    name="ground-station-ros-client",
                    daemon=True,
                )
                self._thread.start()

        deadline = time.monotonic() + timeout
        while not self._ready and self._error is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if self._ready:
            self._events.info(
                "ros",
                f"ROS 2 客户端已就绪（domain {desired_domain}），等待机载控制服务",
            )
        elif self._error is None:
            self._events.warn("ros", f"ROS 2 客户端在 {timeout:.1f}s 内未就绪")

    def stop(self) -> None:
        """先主动释放远端控制租约，再关闭本地 ROS 客户端。"""
        with self._lifecycle_lock:
            if self._active_domain_id is None and not self._running and (
                self._thread is None or not self._thread.is_alive()
            ):
                return
            self._events.info("ros", "正在释放控制租约并停止 ROS 2 客户端")
            self._lease.release(self._running, self._state.snapshot, timeout=1.5)
            self._running = False
            if self._thread is not None:
                self._thread.join(timeout=5.0)
            self._ready = False
            self._remote_logs_enabled.clear()
            self._lease.disable()
            self._preview.reset()
            self._reset_observations(keep_captures=True)
            if self._thread is None or not self._thread.is_alive():
                self._active_domain_id = None
                self._active_discovery_range = ""
                self._events.info("ros", "ROS 2 客户端已停止")
            else:
                self._error = "ROS 2 客户端线程停止超时"
                self._events.error("ros", self._error)
                raise RuntimeError("旧 ROS context 未能在时限内停止，拒绝切换会话")

    def apply_transport_environment(
        self, domain_id: int, discovery_range: str
    ) -> None:
        """让当前 context 及随后启动的本地 ROS 子进程继承同一隔离策略。"""
        os.environ["ROS_DOMAIN_ID"] = str(domain_id)
        if detect_ros_distro() == "humble":
            os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
            os.environ["ROS_LOCALHOST_ONLY"] = (
                "1" if discovery_range == "LOCALHOST" else "0"
            )
        else:
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = discovery_range
            os.environ.pop("ROS_LOCALHOST_ONLY", None)
        if discovery_range == "LOCALHOST":
            # domain 隔离 + LOCALHOST 发现范围强制仿真 DDS 只走回环；同时
            # 清除可能直指真机的显式 peer/server，避免绕过自动发现范围。
            for name in _EXPLICIT_DISCOVERY_ENVIRONMENT:
                os.environ.pop(name, None)
        else:
            for name, value in self._hardware_discovery_environment.items():
                if value is None:
                    os.environ.pop(name, None)
                else:
                    os.environ[name] = value

    def _reset_observations(self, *, keep_captures: bool = False) -> None:
        self._state.mark_disconnected()
        self._video.reset(keep_captures=keep_captures)
        self._backend.reset()

    @staticmethod
    def _discard_queued(commands: queue.Queue[CommandRequest], results: CommandResults) -> None:
        """跨域拒绝旧请求，保留原客户端票号和结果游标。"""
        while True:
            try:
                command = commands.get_nowait()
            except queue.Empty:
                return
            results.record(command.ticket, command.name, False, "ROS 传输环境已切换，旧命令已取消")

    def remote_logs_enabled(self) -> bool:
        return self._remote_logs_enabled.is_set()

    def enable_remote_logs(self) -> None:
        """在实机会话或通讯检测中接收远端 ROS 日志，不改变远端状态。"""
        self._remote_logs_enabled.set()
        self._events.debug("ros", "已启用实机 ROS 日志只读接收")

    def disable_remote_logs(self) -> None:
        """停止把后续远端 ROS 日志写入 GUI 事件总线。"""
        self._remote_logs_enabled.clear()

    def ingest_remote_rosout(self, message) -> None:
        """原样接收实机会话 rosout 文本，并映射 ROS 原生严重度。"""
        if not self._remote_logs_enabled.is_set():
            return
        logger_name = str(getattr(message, "name", "") or "unknown").strip("/")
        if logger_name == "ground_station_client":
            return
        ros_level = int(getattr(message, "level", 20))
        if ros_level >= 40:
            level = 40
        elif ros_level >= 30:
            level = 30
        elif ros_level >= 20:
            level = 20
        else:
            level = 10
        self._events.emit(
            level,
            f"remote-rosout:{logger_name}",
            str(getattr(message, "msg", "")),
        )
