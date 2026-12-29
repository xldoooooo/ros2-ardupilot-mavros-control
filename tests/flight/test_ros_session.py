"""用内存线程和受控时钟校验地面 ROS 连接切换，不创建 ROS 节点。"""

import threading
from types import SimpleNamespace

import pytest

from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.service_telemetry import VideoTelemetry


class _Worker:
    """只模拟线程启动和退出，故意不执行真实 ROS 入口。"""

    def __init__(self, **kwargs):
        self.alive = False
        self.stuck = False

    def start(self):
        self.alive = True

    def is_alive(self):
        return self.alive

    def join(self, timeout):
        self.alive = self.stuck


def test_reconnect_retains_tickets_and_video_cursor_but_drops_old_data(monkeypatch):
    """同域启动幂等，切换后丢弃旧域请求和视频缓存，跨域票号和事件序号仍递增。"""
    workers = []

    def spawn(**kwargs):
        workers.append(_Worker(**kwargs))
        return workers[-1]

    monkeypatch.setattr(threading, "Thread", spawn)
    client = GroundStationRosController(source_id="offline")
    first = client.request_hover()
    client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
    second = client.request_land()
    client._video.update(SimpleNamespace(service_available=True, running=True))
    client._video.add_capture(SimpleNamespace(sequence=4, photo_no="old"))
    client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
    assert len(workers) == 1 and workers[0].is_alive()
    assert client.video_snapshot().running
    assert client.video_capture_results_after(0)[0].photo_no == "old"
    assert [item.ticket for item in client.results_after(0)] == [first]

    client.start(timeout=0, domain_id=229, discovery_range="LOCALHOST")
    assert len(workers) == 2 and not workers[0].is_alive()
    assert not client.video_snapshot().service_available
    assert not client.video_capture_results_after(0)
    client._video.add_capture(SimpleNamespace(sequence=1, photo_no="new"))
    event, = client.video_capture_results_after(1)
    assert (event.event_sequence, event.command_sequence, event.photo_no) == (2, 1, "new")
    assert [(item.sequence, item.ticket, item.success, item.final) for item in client.results_after(0)] == [
        (1, first, False, True), (2, second, False, True),
    ]
    assert client.request_hover() == second + 1
    client.stop()
    assert client.domain_id is None and not workers[1].is_alive()


def test_stuck_worker_keeps_domain_and_rejects_replacement(monkeypatch):
    worker = _Worker()
    worker.stuck = True
    monkeypatch.setattr(threading, "Thread", lambda **kwargs: worker)
    client = GroundStationRosController(source_id="offline")
    client.start(timeout=0, domain_id=229, discovery_range="LOCALHOST")
    with pytest.raises(RuntimeError, match="旧 ROS context"):
        client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
    assert client.domain_id == 229 and not client.ready and not client.control_enabled
    assert client.error == "ROS 2 客户端线程停止超时"
    worker.stuck = False
    client.stop()
    assert client.domain_id is None


def test_video_cache_expires_strictly_after_three_seconds():
    stamp = 20.
    video = VideoTelemetry(clock=lambda: stamp)
    video.update(SimpleNamespace(service_available=True, running=True, state="live"))
    stamp = 23.
    assert video.snapshot().running
    stamp = 23.01
    stale = video.snapshot()
    assert not stale.service_available and not stale.running and stale.state == "stale"


def test_partial_ros_open_reports_original_error_and_attempts_all_cleanup(monkeypatch):
    """首个发布者创建失败时，清理中的异常不能吞掉原故障或跳过后续释放。"""
    import rclpy
    import rclpy.executors

    calls = []

    def fail(label):
        calls.append(label)
        raise RuntimeError(label)

    context = SimpleNamespace(ok=lambda: True, shutdown=lambda: calls.append("context"))
    node = SimpleNamespace(
        create_publisher=lambda *_: fail("publisher"), destroy_node=lambda: fail("node"),
    )
    executor = SimpleNamespace(
        add_node=lambda _: calls.append("add_node"), shutdown=lambda **_: fail("executor"),
    )
    monkeypatch.setattr(rclpy, "Context", lambda: context)
    monkeypatch.setattr(rclpy, "init", lambda **kwargs: calls.append(("init", kwargs["domain_id"])))
    monkeypatch.setattr(rclpy, "create_node", lambda *args, **kwargs: node)
    monkeypatch.setattr(rclpy.executors, "SingleThreadedExecutor", lambda **kwargs: executor)
    monkeypatch.setattr(threading, "Thread", lambda target, args, **_: SimpleNamespace(
        start=lambda: target(*args), is_alive=lambda: False,
    ))
    client = GroundStationRosController(source_id="offline")
    client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
    assert calls == [("init", 228), "add_node", "publisher", "executor", "node", "context"]
    assert not client.ready and client.error == "publisher"
    assert any("线程异常：publisher" in item.message for item in client.event_log.snapshot())
