"""独立机载视频节点的隔离 ROS 域与逐条抓拍回归测试。"""

from __future__ import annotations

import multiprocessing
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

# 仓库位置仅用于启动当前实现。
PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_camera_entry_points_share_types_and_exceptions():
    """机载节点要能捕获标准包的异常，媒体控制器也应与后台使用同一实现。"""
    from video_service import camera_service, onboard_video_node
    from video_service.camera_app import CameraConfig
    from video_service.camera_app.controller import CameraController, CameraServiceError
    from video_service.onboard_media import OnboardMedia

    assert onboard_video_node.CameraConfig is CameraConfig
    assert onboard_video_node.OnboardMedia is OnboardMedia
    assert camera_service.CameraController is onboard_video_node.CameraController is CameraController
    with pytest.raises(onboard_video_node.CameraServiceError, match="JSON配置根节点") as error:
        camera_service._load_json_argument("[]")
    assert type(error.value) is CameraServiceError


class _FakeCameraController:
    """只模拟媒体结果，不打开设备、端口或任何真实飞行链路。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.running = False
        self.start_calls = 0
        self.stop_calls = 0
        self.capture_calls: list[tuple[str, str]] = []
        self.closed = False
        self.mediamtx_binary = None
        self.lens_config_path = None

    def set_startup_paths(self, mediamtx_binary, lens_config_path) -> None:
        self.mediamtx_binary = mediamtx_binary
        self.lens_config_path = lens_config_path

    def start(self, _config) -> dict[str, object]:
        with self._lock:
            self.start_calls += 1
            self.running = True
        return self.status()

    def stop(self) -> dict[str, object]:
        with self._lock:
            self.stop_calls += 1
            self.running = False
        return self.status()

    def snapshot_owner(self) -> tuple[int, int]:
        return self.start_calls, 0

    def request_snapshot(self, *, kind: str, photo_no: str, recording_id: int) -> dict[str, str]:
        with self._lock:
            assert recording_id == self.start_calls
            self.capture_calls.append((kind, photo_no))
            position = len(self.capture_calls)
        if photo_no == "fail":
            from video_service.camera_app.controller import CameraServiceError

            raise CameraServiceError("模拟抓拍失败")
        return {"path": f"/home/share/jpg/{kind}-{position}.jpg"}

    def status(self) -> dict[str, object]:
        with self._lock:
            running = self.running
        return {
            "state": "running" if running else "stopped",
            "running": running,
            "rtsp_url": "rtsp://aircraft.test:8554/camera",
            "recording_file": "/home/share/current.mp4" if running else "",
            "last_recording_file": "/home/share/last.mp4" if not running else "",
            "last_snapshot_file": "",
            "last_error": "",
            "config": {
                "video_directory": "/home/share",
                "image_directory": "/home/share/jpg",
            },
        }

    def close(self) -> None:
        self.closed = True
        self.running = False


@pytest.mark.parametrize("message_type", ["VideoCapture", "VideoCaptureResult", "CommandResult", "ControlStatus"])
def test_stale_generated_video_interfaces_fail_before_initializing_ros(monkeypatch, message_type):
    """未升级的生成物必须在创建 ROS 资源和媒体队列之前明确拒绝。"""
    from video_service import onboard_video_node as video

    monkeypatch.setattr(video, message_type, SimpleNamespace(get_fields_and_field_types=dict))
    with pytest.raises(RuntimeError, match="guided_interfaces"):
        video.OnboardVideoNode()


def test_partial_control_status_build_fails_before_opening_video(monkeypatch):
    """仅有原任务字段的过渡构建与最终飞行状态的 ROS 消息定义不一致。"""
    from video_service import onboard_video_node as video

    fields = dict(video.ControlStatus.get_fields_and_field_types())
    fields.pop("lease_grant_sequence", None)
    monkeypatch.setattr(video, "ControlStatus", SimpleNamespace(get_fields_and_field_types=lambda: fields))
    monkeypatch.setattr(video.Node, "__init__", lambda *a, **kw: pytest.fail("已开始创建 ROS 节点"))
    with pytest.raises(RuntimeError, match="guided_interfaces"):
        video.OnboardVideoNode()


def test_each_enable_refreshes_paths_before_media_admission(monkeypatch, tmp_path):
    """首次、重复及拒绝启动均先更新两条路径，只有获准的一次启动相机。"""
    from video_service import onboard_video_node as video

    camera = _FakeCameraController()
    requests = queue.Queue()
    events = []
    paths = [(tmp_path / f"server-{i}", tmp_path / f"lens-{i}") for i in range(3)]
    settings = iter(SimpleNamespace(mediamtx_binary=server, lens_config=lens, camera=Mock())
                    for server, lens in paths)
    monkeypatch.setattr(video, "load_onboard_settings", lambda: next(settings))

    def admit(source):
        events.append((source, camera.mediamtx_binary, camera.lens_config_path, camera.start_calls))
        return source == "first"

    shutdown = threading.Event()
    node = SimpleNamespace(_controller=camera, _media=SimpleNamespace(begin=admit),
                           _control_queue=requests, _shutdown=shutdown, _publish_status=shutdown.set)
    for source in ("first", "duplicate", "refused"):
        shutdown.clear()
        requests.put(SimpleNamespace(enabled=True, source_id=source))
        video.OnboardVideoNode._control_loop(node)
    assert events == [("first", *paths[0], 0), ("duplicate", *paths[1], 1), ("refused", *paths[2], 1)]
    assert camera.start_calls == 1


@pytest.fixture
def video_entry(monkeypatch):
    """保留入口的真实信号注册，检查每个出口都恢复原处理器。"""
    from video_service import onboard_video_node as video

    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    ros, node = Mock(), Mock()
    monkeypatch.setattr(video, "rclpy", ros)
    monkeypatch.setattr(video, "OnboardVideoNode", Mock(return_value=node))
    yield video, ros, node
    assert {sig: signal.getsignal(sig) for sig in previous} == previous


@pytest.mark.parametrize("interrupt", ["stop", "error"])
def test_video_main_does_not_start_camera_during_interrupted_executor_init(video_entry, interrupt):
    """初始化期间接到停机要求应正常退出，真正的初始化故障不能报告成功。"""
    from rclpy.signals import SignalHandlerOptions

    video, ros, _ = video_entry

    def stop_during_init():
        """只调用已安装的启动处理器，不向 pytest 或外部进程发信号。"""
        handler = signal.getsignal(signal.SIGTERM)
        assert callable(handler) and handler is not signal.default_int_handler
        handler(signal.SIGTERM, None)

    if interrupt == "stop":
        ros.get_global_executor.side_effect = stop_during_init
        assert video.main() == 0
    else:
        ros.get_global_executor.side_effect = RuntimeError("执行器初始化失败")
        with pytest.raises(RuntimeError, match="执行器初始化失败"):
            video.main()
    ros.init.assert_called_once_with(signal_handler_options=SignalHandlerOptions.NO)
    video.OnboardVideoNode.assert_not_called()
    ros.signals.install_signal_handlers.assert_not_called()
    ros.try_shutdown.assert_called_once_with()


def test_duplicate_entry_never_constructs_or_finalizes_a_media_session(video_entry):
    """同机第二个入口必须在创建 ROS 接口、相机和媒体通知之前失败。"""
    video, ros, node = video_entry
    results = []

    def compete(*_args, **_kwargs):
        """Probe both the running and closing windows without opening a real camera."""
        ros.spin.side_effect = None
        node.close.side_effect = None
        results.append(video.main())
        node.close.side_effect = compete if len(results) == 1 else None

    ros.spin.side_effect = compete
    assert video.main() == 0
    assert len(results) == 2 and all(result != 0 for result in results)
    ros.init.assert_called_once()
    video.OnboardVideoNode.assert_called_once()
    node.close.assert_called_once_with()
    assert video.main() == 0
    assert node.close.call_count == 2


@pytest.mark.parametrize("interrupt", ["ready", "spin", "close"])
def test_video_main_has_executor_before_ready_and_reports_cleanup_errors(video_entry, interrupt):
    """就绪日志可能尚未返回就收到停机信号；控制器清理错误仍须向外报告。"""
    from rclpy.executors import ExternalShutdownException

    video, ros, node = video_entry

    def announce(_message):
        """同一执行器必须在宣布就绪之前完成信号守卫注册。"""
        ros.get_global_executor.assert_called_once_with()
        ros.signals.install_signal_handlers.assert_called_once_with()
        if interrupt == "ready":
            raise KeyboardInterrupt

    node.get_logger.return_value.info.side_effect = announce
    if interrupt == "spin":
        ros.spin.side_effect = ExternalShutdownException()
    if interrupt == "close":
        node.close.side_effect = OSError("模拟清理失败")
        with pytest.raises(OSError, match="模拟清理失败"):
            video.main()
    else:
        assert video.main() == 0
    node.get_logger.return_value.info.assert_called_once()
    if interrupt == "ready":
        ros.spin.assert_not_called()
    else:
        ros.spin.assert_called_once_with(node, executor=ros.get_global_executor.return_value)
    node.close.assert_called_once_with()
    node.destroy_node.assert_called_once_with()
    ros.signals.uninstall_signal_handlers.assert_called_once_with()
    ros.try_shutdown.assert_called_once_with()


def _interrupt_video_cleanup(first_signal):
    """在独立进程使用真实 ROS 信号守卫，仅替换视频节点和设备。"""
    from video_service import onboard_video_node as video

    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    completed = []

    def repeat_stop(stage):
        """每个阶段再次请求停机，检查清理没有半途退出。"""
        signal.raise_signal(signal.SIGTERM)
        signal.raise_signal(signal.SIGINT)
        completed.append(stage)

    shutdown = video.rclpy.try_shutdown

    def finish():
        repeat_stop("shutdown")
        shutdown()

    node = Mock()
    if first_signal is None:
        # 正常返回时，首个信号直到 close 才到达。
        video.rclpy.spin = Mock()
    else:
        node.get_logger.return_value.info.side_effect = lambda _: signal.raise_signal(first_signal)
    node.close.side_effect = lambda: repeat_stop("close")
    node.destroy_node.side_effect = lambda: repeat_stop("destroy")
    video.OnboardVideoNode = lambda: node
    video.rclpy.try_shutdown = finish
    assert video.main() == 0
    assert completed == ["close", "destroy", "shutdown"]
    assert not video.rclpy.ok()
    assert {sig: signal.getsignal(sig) for sig in previous} == previous


@pytest.mark.integration
@pytest.mark.parametrize("first_signal", [signal.SIGINT, signal.SIGTERM, None], ids=["int", "term", "close"])
def test_repeated_stop_signals_finish_video_cleanup(first_signal):
    """子进程自行发信号，不向运行 pytest 的进程或其他服务发送。"""
    probe = multiprocessing.get_context("spawn").Process(
        target=_interrupt_video_cleanup, args=(first_signal,)
    )
    probe.start()
    try:
        probe.join(timeout=10.0)
        assert probe.exitcode == 0
    finally:
        if probe.is_alive():
            probe.kill()
            probe.join()


@pytest.mark.integration
def test_video_node_process_exits_cleanly_on_sigint(tmp_path) -> None:
    """Jazzy signal handler 已关闭 context 时，主函数不得重复 shutdown 后报错。"""
    _stop_at_ready(tmp_path, signal.SIGINT)


@pytest.mark.integration
@pytest.mark.parametrize("launch", ["script", "bare", "package"])
def test_video_node_process_exits_cleanly_on_sigterm(tmp_path, launch) -> None:
    """SIGTERM 不应在创建 ROS 等待集的过程中让 context 失效。"""
    _stop_at_ready(tmp_path, signal.SIGTERM, launch)


def _stop_at_ready(tmp_path, stop_signal, launch="script") -> None:
    """看到真实就绪日志后立即发送信号，检查进程的真实返回码。"""
    pytest.importorskip("rclpy")
    config = tmp_path / "camera.conf"
    config.write_text(
        "[camera]\ndevice=/dev/video-test\ncodec=h264\nwidth=1280\nheight=720\nfps=30\n"
        "[rtsp]\nadvertise_ip=127.0.0.1\n"
        f"[storage]\nvideo_directory={tmp_path / 'videos'}\nimage_directory={tmp_path / 'images'}\n",
        encoding="utf-8",
    )
    environment = os.environ.copy()
    environment["VIDEO_SERVICE_ONBOARD_CONFIG"] = str(config)
    environment["VIDEO_SERVICE_CONFIG"] = str(tmp_path / "camera.json")
    environment["XDG_RUNTIME_DIR"] = str(tmp_path / "run")
    environment["XDG_STATE_HOME"] = str(tmp_path / "state")
    environment["ROS_DOMAIN_ID"] = "226"
    environment["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    environment["PYTHONUNBUFFERED"] = "1"
    video = PROJECT_ROOT / "video_service"
    cwd = video
    if launch == "package":
        cwd = tmp_path
        environment["PYTHONPATH"] = os.pathsep.join(
            filter(None, (str(PROJECT_ROOT), environment.get("PYTHONPATH")))
        )
        args = ["-m", "video_service.onboard_video_node"]
    elif launch == "bare":
        args = ["-m", "onboard_video_node"]
    else:
        args = [video / "onboard_video_node.py"]
    process = subprocess.Popen(
        [sys.executable, *args],
        cwd=cwd,
        env=environment,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    lines = []
    ready = threading.Event()

    def consume_output():
        """持续排空日志并等待真实就绪，避免固定睡眠遮蔽慢启动。"""
        for line in process.stdout:
            lines.append(line)
            if "独立机载视频服务已启动" in line:
                ready.set()

    reader = threading.Thread(target=consume_output, daemon=True)
    reader.start()
    try:
        assert ready.wait(10.0), "".join(lines)
        assert process.poll() is None
        if launch == "package":
            duplicate = subprocess.run(
                [sys.executable, video / "onboard_video_node.py"], cwd=tmp_path,
                env=environment, text=True, capture_output=True, timeout=8,
            )
            assert duplicate.returncode != 0 and "已有独立机载视频服务" in duplicate.stderr
            assert process.poll() is None
        process.send_signal(stop_signal)
        process.wait(timeout=8.0)
        reader.join(timeout=2.0)
        assert process.returncode == 0, "".join(lines)
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=3.0)


@pytest.mark.integration
def test_video_node_processes_every_capture_and_survives_media_failure() -> None:
    """volatile 抓拍逐条回报，单条失败不结束节点或污染后续命令。"""
    rclpy = pytest.importorskip("rclpy")
    from video_service.onboard_video_node import OnboardVideoNode
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from guided_interfaces.msg import (
        VideoCapture,
        VideoCaptureResult,
        VideoControl,
        VideoStatus,
    )
    from guided_interfaces.srv import SetVideoState

    context = Context()
    rclpy.init(args=[], context=context, domain_id=229)
    fake = _FakeCameraController()
    video_node = OnboardVideoNode(controller=fake, context=context)
    probe = rclpy.create_node("video_service_test_probe", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(video_node)
    executor.add_node(probe)

    transient = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    events = QoSProfile(depth=256, reliability=ReliabilityPolicy.RELIABLE)
    controls = probe.create_publisher(VideoControl, "/video_service/control", transient)
    states = probe.create_client(SetVideoState, "/video_service/set_video_state")
    captures = probe.create_publisher(VideoCapture, "/video_service/capture", events)
    results: list[VideoCaptureResult] = []
    statuses: list[VideoStatus] = []
    probe.create_subscription(
        VideoCaptureResult,
        "/video_service/capture_result",
        results.append,
        events,
    )
    probe.create_subscription(
        VideoStatus,
        "/video_service/status",
        statuses.append,
        transient,
    )

    def spin_until(predicate, timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return True
        return False

    try:
        assert spin_until(lambda: bool(statuses) and states.service_is_ready())
        start = SetVideoState.Request()
        start.stamp = probe.get_clock().now().to_msg()
        # 模拟飞机无外网且绝对墙钟比地面端慢 30 天。
        start.stamp.sec += 30 * 24 * 60 * 60
        start.source_id = "pytest-direct-video"
        start.sequence = 1
        start.ttl_ms = 5000
        start.enabled = True
        start_future = states.call_async(start)
        assert spin_until(start_future.done)
        assert start_future.result().accepted
        assert "已排队" in start_future.result().message
        assert spin_until(lambda: fake.start_calls == 1)
        assert spin_until(lambda: statuses and statuses[-1].running)

        duplicate_future = states.call_async(start)
        assert spin_until(duplicate_future.done)
        assert not duplicate_future.result().accepted
        assert "重复或乱序" in duplicate_future.result().message
        assert fake.start_calls == 1

        stale = SetVideoState.Request()
        stale.stamp = probe.get_clock().now().to_msg()
        stale.stamp.sec += 30 * 24 * 60 * 60 - 30
        stale.source_id = start.source_id
        stale.sequence = 2
        stale.ttl_ms = 100
        stale.enabled = False
        stale_future = states.call_async(stale)
        assert spin_until(stale_future.done)
        assert not stale_future.result().accepted
        assert stale_future.result().message == "视频命令已过期"
        assert fake.stop_calls == 0

        for sequence, photo_no in enumerate(("A", "fail", "C"), start=10):
            message = VideoCapture()
            message.source_id = "pytest"
            message.sequence = sequence
            message.kind = VideoCapture.KIND_UPSTREAM_WAYPOINT
            message.mission_sequence = 77
            message.lease_generation = 41
            message.header.stamp = probe.get_clock().now().to_msg()
            message.waypoint_index = sequence - 9
            message.photo_no = photo_no
            captures.publish(message)
        assert spin_until(lambda: len(results) == 3)
        assert [item.sequence for item in results] == [10, 11, 12]
        assert [item.lease_generation for item in results] == [41, 41, 41]
        assert [item.success for item in results] == [True, False, True]
        assert [item.waypoint_index for item in results] == [1, 2, 3]
        assert fake.capture_calls == [
            ("upstream", "A"),
            ("upstream", "fail"),
            ("upstream", "C"),
        ]
        assert "模拟抓拍失败" in results[1].message

        # 飞控进程重启会复用抓拍计数；新任务的相同点位必须继续出结果。
        for sequence, photo_no in enumerate(("A", "fail", "C"), start=10):
            message = VideoCapture()
            message.source_id = "pytest"
            message.sequence = sequence
            message.kind = VideoCapture.KIND_UPSTREAM_WAYPOINT
            message.mission_sequence = 78
            message.lease_generation = 42
            message.header.stamp = probe.get_clock().now().to_msg()
            message.waypoint_index = sequence - 9
            message.photo_no = photo_no
            captures.publish(message)
            captures.publish(message)
        assert spin_until(lambda: len(results) == 6)
        assert [item.mission_sequence for item in results] == [77, 77, 77, 78, 78, 78]
        assert [item.success for item in results[3:]] == [True, False, True]
        assert [item.waypoint_index for item in results[3:]] == [1, 2, 3]
        assert [item.lease_generation for item in results[3:]] == [42, 42, 42]
        assert fake.capture_calls[3:] == [
            ("upstream", "A"), ("upstream", "fail"), ("upstream", "C"),
        ]

        stop = VideoControl()
        stop.source_id = "pytest"
        stop.sequence = 2
        stop.enabled = False
        controls.publish(stop)
        assert spin_until(lambda: fake.stop_calls == 1)
        assert spin_until(lambda: statuses and not statuses[-1].running)
        assert len(results) == 6 and len(fake.capture_calls) == 6
        assert statuses[-1].interface_version == "3.3"
        assert statuses[-1].rtsp_url == "rtsp://aircraft.test:8554/camera"
    finally:
        video_node.close()
        executor.remove_node(video_node)
        executor.remove_node(probe)
        video_node.destroy_node()
        probe.destroy_node()
        context.shutdown()
    assert fake.closed


@pytest.mark.integration
def test_onboard_extended_state_is_the_only_onboard_video_state_path() -> None:
    """飞行节点只按 ExtendedState 发布视频状态，不暴露纯视频手动入口。"""
    rclpy = pytest.importorskip("rclpy")
    from mavros_msgs.msg import ExtendedState, State
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from guided_interfaces.msg import ControlStatus, VideoControl

    executable = (
        PROJECT_ROOT
        / "install"
        / "onboard_control"
        / "lib"
        / "onboard_control"
        / "onboard_control_node"
    )
    if not executable.is_file():
        pytest.skip("onboard_control 尚未构建")

    domain_id = 228
    previous_discovery = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    context = Context()
    rclpy.init(args=[], context=context, domain_id=domain_id)
    probe = rclpy.create_node("video_edge_test_probe", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    extended_states = probe.create_publisher(
        ExtendedState, "/video_truth_mavros/extended_state", 10
    )
    states = probe.create_publisher(State, "/video_truth_mavros/state", 10)
    statuses: list[ControlStatus] = []
    status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    probe.create_subscription(ControlStatus, "/video_truth_onboard/status", statuses.append, status_qos)
    transient = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    observed: list[VideoControl] = []
    probe.create_subscription(
        VideoControl, "/video_truth/control", observed.append, transient
    )
    environment = os.environ.copy()
    environment["ROS_DOMAIN_ID"] = str(domain_id)
    environment["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    process = subprocess.Popen(
        [
            str(executable),
            "--ros-args",
            "-p",
            "mavros_prefix:=/video_truth_mavros",
            "-p",
            "interface_prefix:=/video_truth_onboard",
            "-p",
            "video_prefix:=/video_truth",
            "-p",
            "fcu_parameter_check_initial_delay_seconds:=60.0",
        ],
        cwd=PROJECT_ROOT,
        env=environment,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )

    def spin_until(predicate, timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return True
        return False

    def publish_landed_state(value: int) -> None:
        message = ExtendedState()
        message.landed_state = value
        extended_states.publish(message)

    try:
        assert spin_until(
            lambda: probe.count_subscribers("/video_truth_mavros/extended_state") == 1
        )
        service_names = {
            name for name, _types in probe.get_service_names_and_types()
        }
        assert "/video_truth_onboard/set_video_state" not in service_names
        publish_landed_state(ExtendedState.LANDED_STATE_ON_GROUND)
        assert spin_until(lambda: len(observed) >= 1)
        publish_landed_state(ExtendedState.LANDED_STATE_IN_AIR)
        assert spin_until(lambda: len(observed) >= 2)
        publish_landed_state(ExtendedState.LANDED_STATE_ON_GROUND)
        assert spin_until(lambda: len(observed) >= 3)
        assert [message.enabled for message in observed[:3]] == [False, True, False]
        assert spin_until(lambda: statuses and states.get_subscription_count())
        assert not statuses[-1].on_ground
        states.publish(State(connected=True))
        assert spin_until(lambda: statuses[-1].fcu_connected)
        assert not statuses[-1].on_ground
        publish_landed_state(ExtendedState.LANDED_STATE_IN_AIR)
        assert spin_until(lambda: len(observed) == 4 and observed[-1].enabled)
        states.publish(State(connected=False))
        assert spin_until(lambda: not statuses[-1].fcu_connected)
        publish_landed_state(ExtendedState.LANDED_STATE_ON_GROUND)
        assert not spin_until(lambda: len(observed) > 4, timeout=.4)
        assert not statuses[-1].on_ground
        assert process.poll() is None
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=3.0)
        executor.remove_node(probe)
        probe.destroy_node()
        context.shutdown()
        if previous_discovery is None:
            os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
        else:
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = previous_discovery


@pytest.mark.integration
def test_panel_ros_client_discovers_status_and_closes_without_stop_command() -> None:
    """面板独立 context 可自动发现地址；close 只销毁客户端，不发布关闭。"""
    rclpy = pytest.importorskip("rclpy")
    from video_service.camera_app.ros_client import OnboardVideoClient
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from guided_interfaces.msg import VideoCapture, VideoStatus
    from guided_interfaces.srv import SetVideoState

    context = Context()
    rclpy.init(args=[], context=context, domain_id=227)
    server = rclpy.create_node("panel_video_client_test_server", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(server)
    transient = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    events = QoSProfile(depth=256, reliability=ReliabilityPolicy.RELIABLE)
    statuses = server.create_publisher(VideoStatus, "/video_service/status", transient)
    captures: list[VideoCapture] = []
    server.create_subscription(
        VideoCapture, "/video_service/capture", captures.append, events
    )
    state_requests: list[bool] = []

    def set_state(request, response):
        state_requests.append(bool(request.enabled))
        response.accepted = True
        response.message = "视频期望状态已发布"
        return response

    client = OnboardVideoClient(domain_id=227)
    client.start()

    def spin_until(predicate, timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return True
        return False

    try:
        # 客户端线程先就绪并立即收到命令，服务端稍后出现；首次点击必须
        # 在有限发现窗口内继续等待，不能在第一次 50 ms spin 后误报失败。
        assert client._ready.wait(timeout=3.0)
        state_done = threading.Event()
        state_errors: list[str] = []
        client.request_state(
            True,
            lambda _result, error: (
                state_errors.append(error),
                state_done.set(),
            ),
        )
        time.sleep(0.15)
        assert not state_done.is_set()
        server.create_service(
            SetVideoState, "/video_service/set_video_state", set_state
        )

        message = VideoStatus()
        message.interface_version = "3.3"
        message.service_available = True
        message.running = True
        message.state = "running"
        message.rtsp_url = "rtsp://aircraft.test:8554/camera"
        message.video_directory = "/home/share"
        message.image_directory = "/home/share/jpg"
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not client.status().get(
            "service_available"
        ):
            statuses.publish(message)
            executor.spin_once(timeout_sec=0.05)
            time.sleep(0.02)
        assert client.status()["rtsp_url"] == message.rtsp_url
        assert spin_until(
            lambda: server.count_clients("/video_service/set_video_state") == 1
        )

        assert spin_until(state_done.is_set)
        assert state_errors == [""]
        assert state_requests == [True]

        capture_done = threading.Event()
        client.request_snapshot(
            lambda _result, _error: capture_done.set()
        )
        assert spin_until(lambda: capture_done.is_set() and len(captures) == 1)
        assert captures[0].kind == VideoCapture.KIND_MANUAL
        assert captures[0].source_id == client.source_id
        assert captures[0].source_id.startswith("ground-camera-panel-")

        client.STATUS_STALE_SECONDS = 0.05
        time.sleep(0.08)
        stale = client.status()
        assert not stale["service_available"]
        assert stale["state"] == "stale"
    finally:
        client.close()
        executor.remove_node(server)
        server.destroy_node()
        context.shutdown()
    assert state_requests == [True]
