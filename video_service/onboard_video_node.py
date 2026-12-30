#!/usr/bin/env python3
"""独立机载 ROS 视频节点；摄像头故障不进入 onboard_control 生命周期。"""

from __future__ import annotations

import errno
import logging
import queue
import signal
import socket
import sys
import threading
import time
from collections import deque
from contextlib import ExitStack
from pathlib import Path
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from guided_interfaces.msg import (
    VideoCapture,
    VideoCaptureResult,
    VideoControl,
    VideoStatus,
    ControlStatus,
    CommandResult,
)
from guided_interfaces.srv import SetVideoState

# systemd 直接执行本脚本，工作目录不一定是项目根。
_PROJECT_ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    if str(_PROJECT_ROOT) in sys.path:
        sys.path.remove(str(_PROJECT_ROOT))
    sys.path.insert(0, str(_PROJECT_ROOT))

from project_configuration import config_dir
from video_service.camera_app.config import DEFAULT_MEDIAMTX_BINARY, CameraConfig
from video_service.camera_app.controller import CameraController, CameraServiceError
from video_service.camera_app.onboard_config import OnboardVideoSettings, load_onboard_settings
from video_service.onboard_media import OnboardMedia

# 独立媒体协议版本，与飞行接口分开维护。
VIDEO_INTERFACE_VERSION = "3.3"
# 独立视频节点的固定 ROS 接口前缀。
VIDEO_PREFIX = "/video_service"
# 所有入口共享同一 Linux 抽象地址，异常退出也不留下锁文件。
_VIDEO_INSTANCE = b"\0ros2-ardupilot-onboard-video"


def _stamp_ns(message) -> int:
    """只比较机载发布的任务与本机录像时间，不使用面板的跨机时钟。"""
    stamp = message.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class OnboardVideoNode(Node):
    """把可靠 ROS 期望状态和逐条抓拍命令映射到现有视频控制器。"""

    def __init__(
        self,
        *,
        controller: CameraController | None = None,
        context: Any | None = None,
    ) -> None:
        # 旧生成物可能静默丢弃新增字段，不能用当前持权补全原任务。
        for message in (VideoCapture, VideoCaptureResult, CommandResult, ControlStatus):
            fields = message.get_fields_and_field_types()
            field = "active_command_lease_generation" if message is ControlStatus else "lease_generation"
            if fields.get(field) != "uint64":
                raise RuntimeError("请重建 guided_interfaces，视频服务无法识别航点任务持权代次")
            if message is ControlStatus and (
                fields.get("active_command_source_id") != "string"
                or fields.get("lease_grant_sequence") != "uint64"
            ):
                raise RuntimeError("请重建 guided_interfaces，视频服务需要完整的 3.10 飞行状态接口")
        super().__init__("video_service_node", context=context)
        self._settings: OnboardVideoSettings | None = None
        self._configuration_error = ""
        try:
            self._settings = load_onboard_settings()
        except (OSError, ValueError) as exc:
            self._configuration_error = str(exc)

        initial = self._settings.camera if self._settings else CameraConfig.defaults()
        self._controller = controller or CameraController(
            initial_config=initial,
            mediamtx_binary=(
                self._settings.mediamtx_binary
                if self._settings
                else DEFAULT_MEDIAMTX_BINARY
            ),
            lens_config_path=(self._settings.lens_config if self._settings else None),
            persist_config=False,
            strict_mode_probe=False,
            local_only=True,
            clock_ns=lambda: self.get_clock().now().nanoseconds,
        )
        self._media = None
        if controller is None and self._settings and self._settings.media:
            try:
                self._media = OnboardMedia(
                    self._controller, self._settings.media, config_dir().name,
                    clock_ns=lambda: self.get_clock().now().nanoseconds,
                )
            except (OSError, ValueError, KeyError) as exc:
                self._configuration_error = f"媒体传输初始化失败：{exc}"
        self._shutdown = threading.Event()
        self._control_queue: queue.Queue[VideoControl] = queue.Queue(maxsize=64)
        self._capture_queue: queue.Queue[tuple[VideoCapture, str | tuple[int, int] | None]] = queue.Queue(maxsize=256)
        self._last_state_sequence: dict[str, int] = {}
        # 每个面板进程以首条命令建立发送端本地时间基准，绝不比较两机绝对墙钟。
        self._state_clock_anchors: dict[str, tuple[int, int]] = {}
        self._seen_capture_keys: set[tuple[str, int, int, int]] = set()
        self._seen_capture_order: deque[tuple[str, int, int, int]] = deque(maxlen=1024)

        transient_status = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        reliable_events = QoSProfile(
            depth=256,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._status_publisher = self.create_publisher(
            VideoStatus, f"{VIDEO_PREFIX}/status", transient_status
        )
        self._capture_result_publisher = self.create_publisher(
            VideoCaptureResult, f"{VIDEO_PREFIX}/capture_result", reliable_events
        )
        self._control_subscription = self.create_subscription(
            VideoControl,
            f"{VIDEO_PREFIX}/control",
            self._on_control,
            transient_status,
        )
        self._capture_subscription = self.create_subscription(
            VideoCapture,
            f"{VIDEO_PREFIX}/capture",
            self._on_capture,
            reliable_events,
        )
        self._state_service = self.create_service(
            SetVideoState,
            f"{VIDEO_PREFIX}/set_video_state",
            self._on_set_video_state,
        )
        # 被动关联任务编号，不申请租约、不发控制命令，也不阻塞飞行回调。
        self._flight_status_subscription = self.create_subscription(
            ControlStatus, "/onboard_control/status", self._on_flight_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self._mission_result_subscription = self.create_subscription(
            CommandResult, "/onboard_control/command_result", self._on_mission_result,
            # 与机载结果发送窗口一致，积压恢复时也须收到 LAND 终态。
            QoSProfile(depth=512, reliability=ReliabilityPolicy.RELIABLE),
        )

        status_period = self._settings.status_period_seconds if self._settings else 1.0
        self._status_timer = self.create_timer(status_period, self._publish_status)
        self._control_worker = threading.Thread(
            target=self._control_loop,
            name="onboard-video-control",
            daemon=True,
        )
        self._capture_worker = threading.Thread(
            target=self._capture_loop,
            name="onboard-video-capture",
            daemon=True,
        )
        self._control_worker.start()
        self._capture_worker.start()
        self._publish_status()

    def _on_flight_status(self, message: ControlStatus) -> None:
        """视频服务中途启动时，从只读任务状态恢复当前媒体归属。"""
        if self._media and message.control_mode == ControlStatus.MODE_WAYPOINT:
            self._media.update_mission(
                message.active_command_source_id, message.active_command_sequence,
                message.active_command_lease_generation, stamp_ns=_stamp_ns(message),
            )

    def _on_mission_result(self, message: CommandResult) -> None:
        """只读可靠任务结果，关联巡检归属并记录实际降落时刻。"""
        if self._media and message.command == "waypoints" and message.status == CommandResult.STATUS_RUNNING:
            self._media.update_mission(
                message.source_id, message.sequence, message.lease_generation, stamp_ns=_stamp_ns(message),
            )
        if (self._media and message.command == "land" and message.final
                and message.status == CommandResult.STATUS_SUCCEEDED):
            self._media.mark_landed(source_id=message.source_id, lease_generation=message.lease_generation,
                                    stamp_ns=_stamp_ns(message))

    def _on_control(self, message: VideoControl) -> None:
        """回调只排队最新期望状态，不执行设备或外部进程 I/O。"""
        try:
            self._control_queue.put_nowait(message)
        except queue.Full:
            try:
                self._control_queue.get_nowait()
            except queue.Empty:
                pass
            self._control_queue.put_nowait(message)

    def _on_set_video_state(
        self, request: SetVideoState.Request, response: SetVideoState.Response
    ) -> SetVideoState.Response:
        """独立接收地面启停请求，不要求 onboard_control 或飞行租约在线。"""
        source_id = str(request.source_id).strip()
        if not source_id:
            response.message = "视频命令 source_id 不能为空"
            return response
        if request.ttl_ms == 0:
            response.message = "视频命令 ttl_ms 必须大于 0"
            return response
        stamp_ns = int(request.stamp.sec) * 1_000_000_000 + int(
            request.stamp.nanosec
        )
        if stamp_ns <= 0:
            response.message = "视频命令时间戳无效"
            return response
        previous = self._last_state_sequence.get(source_id, 0)
        if int(request.sequence) <= previous:
            response.message = "视频命令重复或乱序"
            return response

        received_ns = time.monotonic_ns()
        anchor = self._state_clock_anchors.get(source_id)
        if anchor is not None:
            anchor_stamp_ns, anchor_received_ns = anchor
            age_ms = (
                (received_ns - anchor_received_ns)
                - (stamp_ns - anchor_stamp_ns)
            ) / 1_000_000.0
            if age_ms > float(request.ttl_ms):
                response.message = "视频命令已过期"
                return response
            if age_ms < -1000.0:
                self.get_logger().warning(
                    "地面视频面板本地时间基准发生跳变，按最新有序命令重新对齐"
                )
        self._last_state_sequence[source_id] = int(request.sequence)
        self._state_clock_anchors[source_id] = (stamp_ns, received_ns)

        command = VideoControl()
        command.header.stamp = self.get_clock().now().to_msg()
        command.source_id = source_id
        command.sequence = request.sequence
        command.enabled = bool(request.enabled)
        command.reason = (
            "地面站直接请求开启视频"
            if request.enabled
            else "地面站直接请求关闭视频"
        )
        self._on_control(command)
        response.accepted = True
        response.message = (
            "视频开启期望状态已排队"
            if request.enabled
            else "视频关闭期望状态已排队"
        )
        return response

    def _on_capture(self, message: VideoCapture) -> None:
        """每条截图命令独立排队；队列满也逐条发布明确失败结果。"""
        # 飞控节点重启后抓拍计数从零开始，新任务不能被上一轮计数去重。
        key = (message.source_id, message.lease_generation, message.mission_sequence, message.sequence)
        if key in self._seen_capture_keys:
            return
        if len(self._seen_capture_order) == self._seen_capture_order.maxlen:
            oldest = self._seen_capture_order.popleft()
            self._seen_capture_keys.discard(oldest)
        self._seen_capture_order.append(key)
        self._seen_capture_keys.add(key)
        try:
            owner = self._media.capture_owner() if self._media else self._controller.snapshot_owner()
            self._capture_queue.put_nowait((message, owner))
        except queue.Full:
            self._publish_capture_result(message, False, "", "抓拍队列已满")

    def _control_loop(self) -> None:
        """串行执行启停；失败仅进入 VideoStatus，不结束 ROS 节点。"""
        while not self._shutdown.is_set():
            try:
                command = self._control_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            # VideoControl 表示最新期望状态，可以合并积压；与必须逐条完成的
            # VideoCapture 不同，避免“刚点关闭却先完成一次昂贵启动”。
            while True:
                try:
                    command = self._control_queue.get_nowait()
                except queue.Empty:
                    break
            try:
                if command.enabled:
                    settings = load_onboard_settings()
                    self._settings = settings
                    self._configuration_error = ""
                    self._controller.set_startup_paths(settings.mediamtx_binary, settings.lens_config)
                    if not self._media or self._media.begin(str(command.source_id)):
                        self._controller.start(settings.camera.to_dict())
                else:
                    self._controller.stop()
                    if self._media:
                        self._media.finish()
            except (CameraServiceError, OSError, ValueError) as exc:
                self._configuration_error = str(exc)
                self.get_logger().error(f"视频状态切换失败：{exc}")
            self._publish_status()

    def _capture_loop(self) -> None:
        """逐条完成抓拍并逐条回报，禁止使用会合并事件的 SIGUSR1 路径。"""
        while not self._shutdown.is_set():
            try:
                command, owner = self._capture_queue.get(timeout=0.2)
            except queue.Empty:
                continue
            kind = {
                VideoCapture.KIND_MANUAL: "manual",
                VideoCapture.KIND_GCS_WAYPOINT: "gcs",
                VideoCapture.KIND_UPSTREAM_WAYPOINT: "upstream",
            }.get(int(command.kind), "")
            if not kind:
                self._publish_capture_result(command, False, "", "未知抓拍来源")
                continue
            try:
                # 取图期间控制线程可以停机或重开，归档只能使用取图前的会话。
                options = dict(kind=kind, photo_no=str(command.photo_no))
                mission = None
                if kind != "manual":
                    mission = (command.source_id, command.mission_sequence, command.lease_generation)
                    if not all(mission) or _stamp_ns(command) <= 0:
                        raise ValueError("航点抓拍缺少来源、任务票号、持权代次或到点时间")
                elif command.mission_sequence or command.lease_generation:
                    raise ValueError("手动抓拍不能指定航点任务")
                if self._media:
                    session, options['recording_id'] = self._media.capture_session(
                        owner, mission=mission, stamp_ns=_stamp_ns(command),
                    )
                else:
                    options['recording_id'], started_ns = owner
                    if mission and _stamp_ns(command) < started_ns:
                        raise ValueError("航点抓拍早于本轮录像开始")
                result = self._controller.request_snapshot(**options)
                if self._media:
                    self._media.capture(result['path'], {
                        'source_id': str(command.source_id), 'sequence': int(command.sequence),
                        'mission_sequence': int(command.mission_sequence),
                        'lease_generation': int(command.lease_generation),
                        'waypoint_index': int(command.waypoint_index), 'photo_no': str(command.photo_no),
                    }, session=session)
            except (CameraServiceError, OSError, ValueError) as exc:
                self._publish_capture_result(command, False, "", str(exc))
            else:
                self._publish_capture_result(
                    command, True, "" if self._media else str(result["path"]),
                    "原图已缓存，等待地面上传及去畸变" if self._media else "JPG 抓拍完成"
                )
            self._publish_status()

    def _publish_capture_result(
        self,
        command: VideoCapture,
        success: bool,
        path: str,
        message: str,
    ) -> None:
        """完整回显关联字段，使地面端可处理乱序完成事件。"""
        result = VideoCaptureResult()
        result.header.stamp = self.get_clock().now().to_msg()
        result.source_id = command.source_id
        result.sequence = command.sequence
        result.success = bool(success)
        result.kind = command.kind
        result.mission_sequence = command.mission_sequence
        result.lease_generation = command.lease_generation
        result.waypoint_index = command.waypoint_index
        result.photo_no = command.photo_no
        result.path = path
        result.message = message
        self._capture_result_publisher.publish(result)
        detail = (f"抓拍结果：source={command.source_id} grant={command.lease_generation} mission={command.mission_sequence} "
                  f"capture={command.sequence} waypoint={command.waypoint_index} "
                  f"photoNo={command.photo_no} success={success} detail={message}")
        if success:
            self.get_logger().info(detail)
        else:
            self.get_logger().error(detail)

    def _publish_status(self) -> None:
        """周期发布 RTSP 发现与媒体路径；错误信息不进入飞控 ControlStatus。"""
        status: dict[str, Any] = self._controller.status()
        config = status.get("config", {})
        message = VideoStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.interface_version = VIDEO_INTERFACE_VERSION
        message.service_available = True
        message.running = bool(status.get("running", False))
        message.state = str(status.get("state", "error"))
        message.rtsp_url = str(status.get("rtsp_url", ""))
        message.video_directory = str(config.get("video_directory", ""))
        message.image_directory = str(config.get("image_directory", ""))
        message.current_video_path = str(status.get("recording_file", ""))
        message.last_video_path = str(status.get("last_recording_file", ""))
        message.last_image_path = str(status.get("last_snapshot_file", ""))
        message.last_error = self._configuration_error or str(
            status.get("last_error", "")
        )
        if self._media:
            message.rtsp_url = self._media.settings['public_url']
            # 机载缓存路径不能作为生产环境可下载文件上报；地面文件目录由媒体 API 提供。
            message.video_directory = message.image_directory = ""
            message.current_video_path = message.last_video_path = message.last_image_path = ""
            message.last_error = message.last_error or self._media.error
        self._status_publisher.publish(message)

    def close(self) -> None:
        """只清理本视频节点拥有的线程和媒体进程。"""
        self._shutdown.set()
        # 控制器的外部命令自身均有超时；先让工作线程退出，避免与 close()
        # 同时操作 FFmpeg/MediaMTX。超时后控制器仍会执行幂等兜底清理。
        self._control_worker.join(timeout=12.0)
        self._capture_worker.join(timeout=8.0)
        self._controller.close()
        if self._media:
            self._media.close()


def main() -> int:
    """运行独立 ROS executor；退出不调用或停止 onboard_control。"""
    logging.basicConfig(level=logging.INFO, format='[onboard-media] %(message)s')
    stop_signals = (signal.SIGINT, signal.SIGTERM)
    stop_requested = False
    interrupt_spin = False

    def request_stop(signo, frame):
        """初始化与清理只记录停机意图；仅运行期间的首个信号中断等待。"""
        nonlocal stop_requested
        if stop_requested:
            return
        stop_requested = True
        if interrupt_spin:
            signal.default_int_handler(signo, frame)

    with ExitStack() as cleanup:
        # 在创建 ROS 和媒体队列前互斥，直到本轮收尾完成才允许接手。
        instance = cleanup.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM))
        try:
            instance.bind(_VIDEO_INSTANCE)
        except OSError as exc:
            if exc.errno != errno.EADDRINUSE:
                raise
            logging.error("本机已有独立机载视频服务正在运行或退出")
            return 1
        for signo in stop_signals:
            previous = signal.signal(signo, request_stop)
            cleanup.callback(signal.signal, signo, previous)
        # Jazzy 不能在执行器注册信号守卫时并发触发它。
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        cleanup.callback(rclpy.try_shutdown)
        executor = rclpy.get_global_executor()
        if stop_requested:
            return 0
        node = OnboardVideoNode()
        cleanup.callback(node.destroy_node)
        cleanup.callback(node.close)
        cleanup.callback(rclpy.signals.uninstall_signal_handlers)
        rclpy.signals.install_signal_handlers()
        try:
            # 两种信号都要中断 Python 的等待集构造，避免只在原生线程关闭 context。
            interrupt_spin = True
            if stop_requested:
                return 0
            node.get_logger().info("独立机载视频服务已启动；飞控不会等待本节点")
            rclpy.spin(node, executor=executor)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            interrupt_spin = False
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
