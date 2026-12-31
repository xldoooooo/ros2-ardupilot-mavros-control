"""用内存线程和受控时钟校验地面 ROS 连接切换，不创建 ROS 节点。"""

import threading
from types import SimpleNamespace

import pytest

from ground_station_core.command_transport import CommandEndpoints, ServiceEndpoint
from ground_station_core.config import INTERFACE_VERSION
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
    # Qt 在清理线程停止 DDS 后，仍须结算最后一次刷新之后到达的抓拍。
    assert client.video_capture_results_after(1) == [event]
    assert not client.video_snapshot().service_available
    client.start(timeout=0, domain_id=229, discovery_range="LOCALHOST")
    assert not client.video_capture_results_after(0)
    client.stop()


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
    with pytest.raises(RuntimeError, match="旧 ROS context"):
        client.stop()
    # 线程可能在上次超时后自行退出，重试清理时必须注销域。
    worker.stuck = worker.alive = False
    client.stop()
    assert client.domain_id is None


@pytest.mark.parametrize("restart", [False, True], ids=["same-worker", "same-domain-reconnect"])
def test_delayed_put_cannot_replay_intent_in_a_new_context(monkeypatch, restart):
    """在取票和投递之间重建同域连接，迟到的旧票不能通过新持权检查发出去。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import FlightCommand

    real_thread = threading.Thread
    monkeypatch.setattr(threading, "Thread", lambda **kwargs: _Worker(**kwargs))
    client = GroundStationRosController(source_id="offline")
    client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
    grant = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_owner="offline", lease_active=True,
        lease_generation=41, lease_client_instance=client._lease.client_instance,
        lease_grant_sequence=client._lease.next_sequence(),
    )
    client._state.update(grant)
    client.enable_control()
    put = client._command_queue.put
    held, resume = threading.Event(), threading.Event()

    def delayed_put(command):
        """让重连清队列时还看不见这张票。"""
        held.set()
        resume.wait(5)
        put(command)

    monkeypatch.setattr(client._command_queue, "put", delayed_put)
    producer = real_thread(target=client.request_land)
    producer.start()
    try:
        assert held.wait(5)
        if restart:
            client.stop()
        client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
    finally:
        resume.set()
        producer.join(5)
    assert not producer.is_alive()
    if restart:
        grant.lease_grant_sequence = client._lease.next_sequence()
    client._state.update(grant)
    client.enable_control()
    sent = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    flight = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: sent.append(request.sequence))
    link = client._command_transport(CommandEndpoints(
        node=SimpleNamespace(get_clock=lambda: clock), flight=ServiceEndpoint(flight, FlightCommand.Request),
    ))
    assert client.request_land() == 2
    link.send_one()
    link.send_one()
    assert sent == ([2] if restart else [1, 2])
    if restart:
        result = client.wait_for_result(1, 0)
        assert result and not result.success and "旧命令已取消" in result.message
    link.disconnect()
    client.stop()


@pytest.mark.parametrize("operation", ["takeoff", "waypoints", "tag-csv"])
def test_reconnect_during_preparation_cannot_replay_a_request(monkeypatch, operation):
    """读出旧快照或组装完 Tag 后同域重连，新端点只接受第二次主动提交。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import ControlStatus, Waypoint as RosWaypoint
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand
    from ground_station_core import ros_controller
    from ground_station_core.waypoint_io import RouteTag, Waypoint

    monkeypatch.setattr(threading, "Thread", _Worker)
    monkeypatch.setattr(ros_controller, "HARDWARE_DOMAIN_ID", 228)
    client = GroundStationRosController(source_id="offline")

    def start():
        """构造同来源、同坐标系的内存控制端。"""
        client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
        client._state.update(ControlStatus(
            interface_version=INTERFACE_VERSION, navigation_frame="odom",
            lease_owner=client.source_id, lease_active=True,
            fcu_connected=True, on_ground=True, local_position_valid=True, navigation_ready=True,
            origin_confirmed=True, home_altitude_received=True, message_rates_configured=True,
            thrust_mode_verified=True, height_ready=True, minimum_takeoff_z=.2, maximum_takeoff_z=20.,
            lease_generation=41, lease_client_instance=client._lease.client_instance,
            lease_grant_sequence=client._lease.next_sequence(),
        ))

    def submit():
        """旧调用方仅传入经确认的导航坐标。"""
        options = {"confirmed_navigation": ("odom", "")}
        if operation == "takeoff":
            return client.request_takeoff(1., **options)
        if operation == "tag-csv":
            return client.request_waypoints(
                (Waypoint(0., 0., 1., 0., False, True, 4),),
                route_tags={4: RouteTag(0., 0., 0., 0., .15)}, **options,
            )
        return client.request_waypoints(((1., 0., 1., 0.),), **options)

    start()
    owner, name = (ros_controller, "route_tag_payload") if operation == "tag-csv" else (client, "snapshot")
    original = getattr(owner, name)

    def reconnect(*args, **kwargs):
        """在旧值返回前换代，跨越客户端入口与入队之间的窗口。"""
        value = original(*args, **kwargs)
        client.stop()
        start()
        return value

    with monkeypatch.context() as during:
        during.setattr(owner, name, reconnect)
        old = submit()
    assert client.connection_generation == 2
    client.enable_control()
    sent, tags = [], []
    service = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: sent.append(request.sequence))
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    link = client._command_transport(CommandEndpoints(
        node=SimpleNamespace(get_clock=lambda: clock), waypoint_type=RosWaypoint,
        flight=ServiceEndpoint(service, FlightCommand.Request),
        waypoints=ServiceEndpoint(service, ExecuteWaypoints.Request),
    ))
    monkeypatch.setattr(link._tags, "start", lambda command: tags.append(command.ticket))
    current = submit()
    link.send_one()
    link.send_one()
    assert (sent, tags) == (([], [current]) if operation == "tag-csv" else ([current], []))
    result = client.wait_for_result(old, 0)
    assert result and not result.success and "旧命令已取消" in result.message
    link.disconnect()
    client.stop()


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


@pytest.mark.parametrize("name, missing", [
    ("MotionIntent", "lease_generation"), ("ControlStatus", "lease_grant_sequence"),
])
def test_stale_motion_overlay_fails_before_creating_a_ros_context(monkeypatch, name, missing):
    """本机混装一个旧类型也要明确拒绝，不能直到第一次操作才出现属性错误。"""
    import rclpy
    from guided_interfaces import msg

    kind = getattr(msg, name)
    fields = kind.get_fields_and_field_types().copy()
    del fields[missing]
    monkeypatch.setattr(kind, "get_fields_and_field_types", staticmethod(lambda: fields))
    monkeypatch.setattr(rclpy, "Context", lambda: pytest.fail("旧生成物不得建立连接"))
    monkeypatch.setattr(threading, "Thread", lambda target, args, **_: SimpleNamespace(
        start=lambda: target(*args), is_alive=lambda: False,
    ))
    client = GroundStationRosController(source_id="offline")
    client.start(timeout=0, domain_id=228, discovery_range="LOCALHOST")
    assert not client.ready and f"{name}.{missing}" in client.error
