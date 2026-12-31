"""以真实 ROS 类型和内存端点验证地面命令、服务回执及租约交互。"""

import queue
import threading
import time
from concurrent.futures import Future
from functools import partial
from types import SimpleNamespace

import pytest

from ground_station_core.command_results import CommandResults, poll_services
from ground_station_core.command_transport import CommandEndpoints, CommandTransport, ServiceEndpoint
from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.control_lease import ControlLease, LeaseEndpoints, LeaseProgress
from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.models import CommandRequest, CommandResult, VehicleSnapshot
from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.ros_session import RosSession
from ground_station_core.upstream.sequence import StationTask


def _clock(stamp):
    """仅在发送线程请求 ROS 时间时取戳。"""
    return SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=stamp)))


def _observe_grant(client, generation):
    """Deliver an active grant for this client, as distinct from another same-named process."""
    from guided_interfaces.msg import ControlStatus

    client._state.update(ControlStatus(
        interface_version=INTERFACE_VERSION, lease_owner=client.source_id, lease_active=True,
        lease_client_instance=client._lease.client_instance, lease_generation=generation,
        lease_grant_sequence=client._lease.next_sequence(),
    ))


@pytest.mark.parametrize("operation", ["takeoff", "motion", "waypoints"])
def test_station_stop_revokes_only_unsent_tickets(operation):
    """停止遇到组包和排队中的票时保留真实在途结果，收尾仍可单独提交 LAND。"""
    from builtin_interfaces.msg import Time

    from guided_interfaces.msg import MotionIntent, Waypoint
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand

    client = GroundStationRosController(source_id="station")
    guard = client.guard_dispatch(lambda: False)
    client.enable_control()
    _observe_grant(client, 41)
    assembling, release = threading.Event(), threading.Event()
    sent = []

    def stamp():
        if sent:
            assembling.set()
            assert release.wait(5)
        return Time(sec=12)

    def transmit(request):
        sent.append(request.sequence)
        return Future()

    service = SimpleNamespace(service_is_ready=lambda: True, call_async=transmit)
    transport = client._command_transport(CommandEndpoints(
        node=_clock(stamp), motion_type=MotionIntent, motion_publisher=SimpleNamespace(publish=transmit),
        flight=ServiceEndpoint(service, FlightCommand.Request),
        waypoints=ServiceEndpoint(service, ExecuteWaypoints.Request), waypoint_type=Waypoint,
    ))
    first = client.request_land()
    transport.send_one()
    assert sent == [first]
    if operation == "takeoff":
        active = client.request_takeoff(1.25)
    elif operation == "motion":
        active = client.adjust_velocity(.1, 0, 0, 0)
    else:
        active = client.request_waypoints([(1., 0., 1.25, 0.)])
    worker = threading.Thread(target=transport.send_one)
    worker.start()
    try:
        assert assembling.wait(5)
        queued = client.request_land()
        guard.revoke()
    finally:
        release.set()
        worker.join(5)
    assert not worker.is_alive() and sent == [first]
    for ticket in (active, queued):
        result = client.wait_for_result(ticket, 0)
        assert result.final and not result.success and "未发送" in result.message
    assert client.wait_for_result(first, 0) is None and list(transport.pending_deadlines()) == [first]
    with pytest.raises(ValueError, match="已停止"):
        client.request_hover()
    with pytest.raises(ValueError, match="已停止"):
        client.request_land(confirmed_generation=client.connection_generation, confirmed_lease_generation=41)
    cleanup = client.request_land()
    transport.send_one()
    assert sent == [first, cleanup]
    client._command_results.ingest(SimpleNamespace(
        sequence=first, command="land", source_id=client.source_id, lease_generation=41, message="已落地",
    ), True)
    transport.poll_services()
    assert client.wait_for_result(first, 0).success
    assert list(transport.pending_deadlines()) == [cleanup]


def test_station_stop_cannot_miss_a_ticket_between_assignment_and_enqueue(monkeypatch):
    """已经分配但尚未 put 的旧票必须落在同一个撤销边界里。"""
    client = GroundStationRosController(source_id="station")
    guard = client.guard_dispatch(lambda: False)
    assigning, stopping, release = threading.Event(), threading.Event(), threading.Event()
    put = client._command_queue.put

    def delayed_put(command):
        assigning.set()
        assert release.wait(5)
        put(command)

    def revoke():
        stopping.set()
        guard.revoke()

    monkeypatch.setattr(client._command_queue, "put", delayed_put)
    producer, consumer = threading.Thread(target=client.request_hover), threading.Thread(target=revoke)
    producer.start()
    try:
        assert assigning.wait(5)
        consumer.start()
        assert stopping.wait(5)
    finally:
        release.set()
        producer.join(5)
        if consumer.ident:
            consumer.join(5)
    assert not producer.is_alive() and not consumer.is_alive()
    result, = client.results_after(0)
    assert not result.success and result.final and result.ticket == 1
    assert client._command_queue.empty()


def test_ticket_assignment_and_dispatch_share_one_order(monkeypatch):
    """G9：暂停第一张票的投递，维护线程和界面 LAND 必须按取号顺序发送。"""
    client = GroundStationRosController(source_id="local")
    original_put = client._command_queue.put
    first_waiting, release, second_started, second_posted = (threading.Event() for _ in range(4))

    def delayed_put(command):
        """让第二个生产者有机会在第一次 put 返回前竞争。"""
        if command.ticket == 1:
            first_waiting.set()
            release.wait(5)
        original_put(command)
        if command.ticket == 2:
            second_posted.set()

    def land():
        """模拟界面生产者。"""
        second_started.set()
        client.request_land()

    monkeypatch.setattr(client._command_queue, "put", delayed_put)
    worker = threading.Thread(target=client.request_set_rates)
    operator = threading.Thread(target=land)
    worker.start()
    try:
        assert first_waiting.wait(5)
        operator.start()
        assert second_started.wait(5)
        second_posted.wait(0.1)
    finally:
        release.set()
        worker.join(5)
        if operator.ident:
            operator.join(5)
    assert not worker.is_alive() and not operator.is_alive()
    commands = [client._command_queue.get_nowait() for _ in range(2)]
    assert [(item.ticket, item.name) for item in commands] == [(1, "set_rates"), (2, "land")]


def test_command_queue_sends_one_stamped_message_at_a_time(monkeypatch) -> None:
    """运动、两次独立 LAND 与维护命令共用序号，每轮只取一次发送戳。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import MotionIntent
    from guided_interfaces.srv import FlightCommand, SetGpsOrigin, SetNavigationMode
    from rclpy.serialization import deserialize_message, serialize_message

    monkeypatch.setattr(time, "monotonic", lambda: 20.)
    client = GroundStationRosController(source_id="local")
    _observe_grant(client, 41)
    client.enable_control()
    sent, stamps = [], []

    def stamp():
        stamps.append(Time(sec=100 + len(stamps)))
        return stamps[-1]

    def record(endpoint, message):
        sent.append((endpoint, deserialize_message(serialize_message(message), type(message))))
        return Future()

    def endpoint(key, service):
        client_stub = SimpleNamespace(service_is_ready=lambda: True, call_async=partial(record, key))
        return ServiceEndpoint(client_stub, service.Request)

    transport = client._command_transport(CommandEndpoints(
        node=_clock(stamp), motion_type=MotionIntent,
        motion_publisher=SimpleNamespace(publish=partial(record, "motion")),
        flight=endpoint("flight", FlightCommand), origin=endpoint("origin", SetGpsOrigin),
        navigation=endpoint("navigation_mode", SetNavigationMode),
    ))
    client.adjust_velocity(.25, -.5, .125, -.25)
    client.request_land()
    client.request_land()
    client.request_takeoff(1.25)
    client.request_hover()
    client.reset_controls()
    client.request_set_rates()
    client.request_clear_abnormal()
    client.request_reboot_fcu()
    client.request_set_gp_origin(31., 119., 17.)
    client.request_navigation_mode("map")
    assert not stamps
    for ticket in range(1, 12):
        transport.send_one()
        assert len(sent) == len(stamps) == ticket
        _, message = sent[-1]
        assert (message.source_id, message.sequence, message.ttl_ms) == ("local", ticket, 1500)
        assert message.lease_generation == 41
        assert (message.header.stamp if ticket == 1 else message.stamp) == stamps[-1]

    endpoints, messages = zip(*sent)
    assert endpoints == ("motion",) + ("flight",) * 8 + ("origin", "navigation_mode")
    motion, *flight, origin, navigation = messages
    delta = motion.velocity_delta
    assert (delta.x, delta.y, delta.z, motion.yaw_rate_delta) == (.25, -.5, .125, -.25)
    assert [request.command for request in flight] == [2, 2, 1, 3, 4, 5, 6, 7]
    assert flight[2].value == 1.25
    assert (origin.origin.latitude, origin.origin.longitude, origin.origin.altitude) == (31., 119., 17.)
    assert navigation.mode == "map"
    assert list(transport.pending_deadlines()) == list(range(2, 12))
    assert all(deadline == 26. for deadline in transport.pending_deadlines().values())
    progress, = client.results_after(0)
    assert progress.ticket == 1 and progress.success and not progress.final


def test_in_flight_service_cannot_complete_in_next_connection():
    """迟到回执和本机断开都不产生机载结论，新连接只处理自己的 future。"""
    events = EventLog()
    results = CommandResults(events)
    lease = ControlLease("local", events)
    lease.enable()
    commands = queue.Queue()
    snapshot = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION,
                               control_authority=True, lease_generation=41)

    def connect(future):
        service = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: future)
        return CommandTransport(
            CommandEndpoints(node=_clock(lambda: 10), navigation=ServiceEndpoint(service, SimpleNamespace)),
            source_id="local", tag_source="tag", hardware=False, commands=commands, results=results,
            events=events, lease=lease, read_snapshot=lambda: snapshot, read_backend=lambda: None,
        )

    first, second = Future(), Future()
    old = connect(first)
    commands.put(CommandRequest(1, "navigation_mode", "map", lease_generation=41))
    old.send_one()
    assert 1 in old.pending_deadlines()
    old.disconnect()
    first.set_result(SimpleNamespace(accepted=False, message="旧域拒绝"))
    assert not old.pending_deadlines() and not results.results_after(0)

    active = connect(second)
    commands.put(CommandRequest(2, "navigation_mode", "odom", lease_generation=41))
    active.send_one()
    second.set_result(SimpleNamespace(accepted=True, message="新域接受"))
    active.poll_services()
    assert results.results_after(0) == [CommandResult(1, 2, "navigation_mode", True, "新域接受")]


def test_service_acknowledgement_precedes_timeout_at_deadline(monkeypatch) -> None:
    """同轮先读取已完成的服务响应，飞行命令被接收后仍须另等执行结果。"""
    from guided_interfaces.srv import FlightCommand

    client = GroundStationRosController(source_id="local")
    monkeypatch.setattr(time, "monotonic", lambda: 26.)
    pending = {i: (Future(), CommandRequest(i, "land"), 26.) for i in range(1, 6)}
    pending[1][0].set_result(FlightCommand.Response(accepted=True))
    pending[2][0].set_result(FlightCommand.Response(accepted=False, message="拒绝"))
    pending[3][0].set_result(None)
    pending[4][0].set_exception(RuntimeError("断开"))

    poll_services(pending, client._command_results.record)
    # 唯一没有完成的 future 继续保留，其他四个已归并并清退。
    assert list(pending) == [5] and pending[5][2] is None
    assert client.wait_for_result(1, timeout=0, require_final=False) is None
    assert client.results_after(0) == [
        CommandResult(1, 2, "land", False, "拒绝"),
        CommandResult(2, 3, "land", False, "机载服务无响应，结果未知", False),
        CommandResult(3, 4, "land", False, "机载服务调用异常: 断开，结果未知", False),
        CommandResult(4, 5, "land", False, "等待机载服务接收确认超时，结果未知", False),
    ]
    for ticket in (3, 4, 5):
        assert client.wait_for_result(ticket, timeout=0) is None
    pending[5][0].set_result(FlightCommand.Response(accepted=True))
    poll_services(pending, client._command_results.record)
    assert not pending and not client.results_after(4)


def test_navigation_ack_timeout_does_not_fabricate_a_rejection_or_accept_a_topic():
    """只有服务回执的切换请求超时后，仍由状态回读独立判定是否切换。"""
    results = CommandResults(EventLog())
    request = CommandRequest(1, "navigation_mode", "map", lease_generation=41)
    results.submitted(request, "local")
    topic = SimpleNamespace(sequence=1, source_id="local", command=request.name, lease_generation=41,
                            message="错误话题", final=True)
    results.ingest(topic, True)
    future = Future()
    pending = {1: (future, request, 0.)}
    poll_services(pending, results.service_result)
    results.ingest(topic, True)
    unknown, = results.results_after(0)
    assert not unknown.success and not unknown.final and "结果未知" in unknown.message
    assert results.wait_for_result(1, 0) is None
    future.set_result(SimpleNamespace(accepted=True, message="已受理重启"))
    poll_services(pending, results.service_result)
    assert results.wait_for_result(1, 0) == CommandResult(2, 1, request.name, True, "已受理重启")
    assert not pending


def test_takeoff_late_service_rejection_releases_the_original_station_ticket():
    """超时并非拒绝，真正的服务拒绝可能没有对应话题，必须能单独结束原票。"""
    task = StationTask()
    results = CommandResults(EventLog())
    request = CommandRequest(1, "takeoff")
    future = Future()
    pending = {1: (future, request, 0.)}
    task.queued(request.name, request.ticket)
    for _ in range(3):
        poll_services(pending, results.record)
    unknown, = results.results_after(0)
    assert not unknown.final and "结果未知" in unknown.message
    assert task.receive(unknown) and task.pending_tickets == (1,)
    future.set_result(SimpleNamespace(accepted=False, message="飞控或本地位置尚未就绪"))
    poll_services(pending, results.record)
    rejection, = results.results_after(unknown.sequence)
    assert rejection == CommandResult(2, 1, "takeoff", False, "飞控或本地位置尚未就绪")
    assert task.receive(rejection) and not task.pending_tickets
    assert results.wait_for_result(1, 0) == rejection and not pending


def _flight_link(*, motion=None, stamp=None):
    """让真实地面客户端提交内存服务请求，保留每张票对应的 future。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import MotionIntent
    from guided_interfaces.srv import FlightCommand, SetNavigationMode

    client = GroundStationRosController(source_id="local")
    _observe_grant(client, 41)
    client.enable_control()
    sent = {}

    def submit(request):
        """重复发送同一票视为回归。"""
        assert request.sequence not in sent
        sent[request.sequence] = Future()
        return sent[request.sequence]

    endpoint = ServiceEndpoint(SimpleNamespace(service_is_ready=lambda: True, call_async=submit), FlightCommand.Request)
    ports = CommandEndpoints(
        node=_clock(stamp or Time), flight=endpoint,
        navigation=ServiceEndpoint(endpoint.client, SetNavigationMode.Request),
        motion_type=MotionIntent, motion_publisher=SimpleNamespace(publish=motion),
    )
    return client, client._command_transport(ports), sent


@pytest.mark.parametrize("late", [False, True], ids=["empty-reply", "exception-after-timeout"])
def test_finished_unknown_service_only_request_is_not_permanently_in_flight(monkeypatch, late):
    """没有结果话题时，仅未完成的服务能在历史窗外保留未知票。"""
    client, link, sent = _flight_link()
    ticket = client.request_navigation_mode("map")
    link.send_one()
    if late:
        deadline = link.pending_deadlines()[ticket]
        monkeypatch.setattr(time, "monotonic", lambda: deadline)
    else:
        sent[ticket].set_result(None)
    link.poll_services()
    unknown, = client.results_after(0)
    assert not unknown.final and "结果未知" in unknown.message
    for later in range(ticket + 1, ticket + 513):
        client._command_results.record(later, "navigation_mode", True, "后续回执")
    if late:
        assert client.wait_for_result(ticket, 0, False) == unknown
        sent[ticket].set_exception(RuntimeError("服务退出"))
        link.poll_services()
    assert not link.pending_deadlines() and not client.results_after(513)
    assert client.wait_for_result(ticket, 0, False) is None


def _queue_profiles(client):
    """提取本地等待分布，供显式 -s 离线比较，不把时延数值作为性能门限。"""
    profiles = [event.message for event in client.event_log.snapshot() if "本地排队(ms)" in event.message]
    for row in profiles:
        print("G8", row)
    return profiles


def test_queue_wait_distribution_on_immediate_memory_dispatch():
    """常规对照用本地单线程立即取件，按命令分开记录，运动样本有界。"""
    published = []
    client, link, sent = _flight_link(motion=published.append)
    for _ in range(20):
        _observe_grant(client, 41)
        for _ in range(26):
            client.adjust_velocity(0.125, 0., 0., 0.)
            link.send_one()
        client.request_hover()
        link.send_one()
        client.request_land()
        link.send_one()
    assert len(published) == 520 and len(sent) == 40
    link.disconnect()
    profiles = _queue_profiles(client)
    for name, count in (("motion", 512), ("hover", 20), ("land", 20)):
        row, = [item for item in profiles if f"{name} n={count} " in item]
        assert all(metric in row for metric in ("p50=", "p95=", "max="))


@pytest.mark.parametrize("takeover", ["same-time-land", "land", "hover"])
def test_queue_wait_measures_backlog_without_changing_increment_policy(monkeypatch, takeover):
    """G8：受控堵塞下对照原 FIFO 与假设只丢弃超期增量，后者可能漏掉归零。"""
    from builtin_interfaces.msg import Time

    now = 90.
    monkeypatch.setattr(time, "monotonic", lambda: now)
    published = []
    client, link, sent = _flight_link(motion=published.append, stamp=lambda: Time(sec=int(now)))
    simultaneous = takeover == "same-time-land"
    if not simultaneous:
        client.adjust_velocity(.25, 0., 0., 0.)
        link.send_one()
    now = 100.
    motion = client.adjust_velocity(.25 if simultaneous else -.25, 0., 0., 0.)
    now = 100. if simultaneous else 105.
    operator = client.request_hover() if takeover == "hover" else client.request_land()
    now = 110.
    # 保持机载遥测新鲜，单独注入本地队列延迟。
    _observe_grant(client, 41)
    link.send_one()
    message = published[-1]
    assert (message.sequence, message.header.stamp.sec, message.ttl_ms) == (motion, 110, 1500)
    assert not sent and client._command_queue.qsize() == 1
    fifo = sum(item.velocity_delta.x for item in published)
    dropped = sum(item.velocity_delta.x for item in published[:-1])
    print(f"G8 {takeover} stamp={message.header.stamp.sec} ttl_ms={message.ttl_ms} FIFO={fifo} drop_stale={dropped}")
    if not simultaneous:
        assert (fifo, dropped) == (0., .25)
    now += .02
    link.send_one()
    assert list(sent) == [operator]
    link.disconnect()
    profiles = _queue_profiles(client)
    assert any("motion n=" in row and "max=10000.000" in row for row in profiles)
    name = "hover" if takeover == "hover" else "land"
    wait = 10020 if simultaneous else 5020
    assert any(f"{name} n=1 " in row and f"max={wait}.000" in row for row in profiles)


@pytest.mark.parametrize("first", ["progress", "timeout", "success", "rejected", "accepted"])
def test_service_and_reliable_topic_have_one_conclusion(monkeypatch, first):
    """3.3：服务和可靠回执两种顺序，迟到取消与重复进度均不改终态。"""
    from guided_interfaces.msg import CommandResult as RemoteResult

    client, link, sent = _flight_link()
    ticket = client.request_land()
    link.send_one()
    topic = RemoteResult(sequence=ticket, lease_generation=41, source_id="local", command="land",
                         message="申请中", final=False)
    results = client._command_results
    if first in {"progress", "success"}:
        results.ingest(topic, True)
    if first == "success":
        topic.message, topic.final = "已降落", True
        results.ingest(topic, True)
    if first in {"rejected", "accepted"}:
        sent[ticket].set_result(SimpleNamespace(accepted=first == "accepted", message=first))
    deadline = link.pending_deadlines()[ticket]
    monkeypatch.setattr(time, "monotonic", lambda: deadline)
    link.poll_services()
    if first in {"progress", "timeout", "accepted"}:
        assert client.wait_for_result(ticket, 0) is None
        if first == "progress":
            assert client.wait_for_result(ticket, 0, False).message == "申请中"
        if first == "timeout":
            assert "结果未知" in client.wait_for_result(ticket, 0, False).message
    topic.message, topic.final = "已降落", True
    results.ingest(topic, True)
    topic.message = "迟到取消"
    results.ingest(topic, False)
    topic.final = False
    results.ingest(topic, True)
    link.poll_services()
    link.send_one()
    terminal, = [result for result in client.results_after(0) if result.final]
    assert terminal == client.wait_for_result(ticket, 0, False) == client.wait_for_result(ticket, 0)
    assert terminal.message == ("rejected" if first == "rejected" else "已降落")
    assert terminal.success == (first != "rejected")
    assert list(sent) == [ticket] and not link.pending_deadlines()


@pytest.mark.parametrize("later", ["rejected", "accepted", "topic", "progress", "disconnect", "exception"])
def test_service_timeout_keeps_current_future_until_resolution_or_disconnect(monkeypatch, later):
    """真实发送后只提示一次未知。迟到回执按原票处理，断开和先到终态均封口。"""
    client, link, sent = _flight_link()
    ticket = client.request_takeoff(1.)
    link.send_one()
    future = sent[ticket]
    deadline = link.pending_deadlines()[ticket]
    monkeypatch.setattr(time, "monotonic", lambda: deadline)
    for _ in range(3):
        link.poll_services()
        link.send_one()
    unknown, = client.results_after(0)
    assert not unknown.final and "结果未知" in unknown.message
    topic = SimpleNamespace(sequence=ticket, lease_generation=41, source_id="local", command="takeoff",
                            message="到达", final=True)
    if later == "progress":
        topic.message, topic.final = "上升中", False
        client._command_results.ingest(topic, True)
        topic.message, topic.final = "到达", True
        link.poll_services()
        assert client.wait_for_result(ticket, 0, False).message == "上升中"
        assert link.pending_deadlines() == {ticket: None}
    if later == "topic":
        client._command_results.ingest(topic, True)
        link.poll_services()
        assert not link.pending_deadlines()
    if later == "disconnect":
        link.disconnect()
    if later == "exception":
        future.set_exception(RuntimeError("服务退出"))
    else:
        future.set_result(SimpleNamespace(accepted=later == "accepted", message="迟到回执"))
    link.poll_services()
    assert not link.pending_deadlines()
    if later in {"accepted", "exception"}:
        assert client.results_after(0) == [unknown]
        assert client.wait_for_result(ticket, 0) is None
    client._command_results.ingest(topic, True)
    link.poll_services()
    link.send_one()
    assert list(sent) == [ticket]
    if later == "disconnect":
        assert client.results_after(0) == [unknown]
    else:
        final, = [event for event in client.results_after(0) if event.final]
        rejected = later in {"rejected", "progress"}
        assert final.success == (not rejected)
        assert final.message == ("迟到回执" if rejected else "到达")


def test_result_requires_current_connection_source_ticket_and_command():
    """3.3：旧连接、同号错命令、其他来源和未发票均不能释放邻票。"""
    from guided_interfaces.msg import CommandResult as RemoteResult

    client, link, sent = _flight_link()
    first, second = client.request_land(), client.request_hover()
    link.send_one()
    link.send_one()
    topic = RemoteResult(sequence=first, lease_generation=41, source_id="other", command="land", final=True)
    results = client._command_results
    results.ingest(topic, True)
    topic.source_id, topic.command = "local", "hover"
    results.ingest(topic, True)
    topic.sequence = second + 1
    results.ingest(topic, True)
    assert not client.results_after(0)
    topic.sequence = second
    results.ingest(topic, True)
    link.disconnect()
    sent[first].set_result(SimpleNamespace(accepted=False, message="旧请求"))
    link.poll_services()
    topic.sequence, topic.command = first, "land"
    results.ingest(topic, False)
    assert [item.ticket for item in client.results_after(0)] == [second]
    assert client.wait_for_result(first, 0) is None


def test_progress_and_final_results_share_cursor_and_ticket_lookup() -> None:
    """按票等待区分进度和终态，增量游标须跨票保序，并保留机载计数。"""
    from guided_interfaces.msg import CommandResult as RemoteResult

    client = GroundStationRosController(source_id="local")
    client._command_results.submitted(CommandRequest(8, "waypoints", lease_generation=41), client.source_id)
    remote = RemoteResult(sequence=8, source_id="local", command="waypoints", message="执行中", final=False,
                          waypoint_index=2, waypoint_count=3, lease_generation=41)
    client._command_results.ingest(remote, True)
    progress = CommandResult(1, 8, "waypoints", True, "执行中", False, 2, 3, "local", lease_generation=41)
    assert client.wait_for_result(8, timeout=0) is None
    assert client.wait_for_result(8, timeout=0, require_final=False) == progress
    assert client.results_after(0) == [progress]

    client._command_results.record(9, "motion", True, "已发送", final=False)
    remote.message, remote.final = "中止", True
    client._command_results.ingest(remote, False)
    final = CommandResult(3, 8, "waypoints", False, "中止", True, 2, 3, "local", lease_generation=41)
    assert client.results_after(progress.sequence) == [
        CommandResult(2, 9, "motion", True, "已发送", False),
        final,
    ]
    assert not client.results_after(final.sequence)
    assert client.wait_for_result(8, timeout=0) == final
    assert [entry.level for entry in client.event_log.snapshot()] == [
        LogLevel.INFO, LogLevel.DEBUG, LogLevel.ERROR,
    ]


def test_motion_history_keeps_inflight_discrete_results_and_active_waiters(monkeypatch):
    """3.3/G7：让等待线程在通知后晚于 8000 票才重新获得锁，不能漏掉其结果。"""
    results = CommandResults(EventLog())
    waiting = threading.Event()
    observed = []
    wait = results._condition.wait

    def observe_wait(timeout):
        """等按票查询确实进入等待，再提交终态。"""
        waiting.set()
        return wait(timeout)

    monkeypatch.setattr(results._condition, "wait", observe_wait)
    worker = threading.Thread(target=lambda: observed.append(results.wait_for_result(3, 5)))
    worker.start()
    assert waiting.wait(5)
    with results._condition:
        results.submitted(CommandRequest(1, "motion"), "local")
        results.record(1, "motion", True, "等待机载确认", final=False)
        results.record(2, "waypoints", True, "巡检完成")
        results.record(3, "motion", True, "等待者需要的终态")
        for ticket in range(4, 8004):
            results.record(ticket, "motion", True, "已执行")
    worker.join(5)
    assert not worker.is_alive()
    assert observed == [CommandResult(3, 3, "motion", True, "等待者需要的终态")]
    assert results.wait_for_result(1, 0) is None
    assert results.wait_for_result(1, 0, False).message == "等待机载确认"
    assert results.wait_for_result(2, 0).message == "巡检完成"
    assert len(results.results_after(0)) == 512
    assert len(results._ticket_results) <= 514
    assert results.wait_for_result(3, 0) is None and results.wait_for_result(4, 0) is None
    assert results.wait_for_result(8003, 0).message == "已执行"


def test_disconnect_retires_inflight_results_without_inventing_a_terminal():
    """连接仍在时全部未决票可查，关闭后只保留有限的未决历史。"""
    results = CommandResults(EventLog())
    for ticket in range(1, 521):
        results.submitted(CommandRequest(ticket, "motion"), "local")
        results.record(ticket, "motion", True, "已发", final=False)
    assert all(results.wait_for_result(ticket, 0, False) for ticket in range(1, 521))
    results.disconnect()
    assert results.wait_for_result(1, 0, False) is None
    assert results.wait_for_result(520, 0, False).message == "已发"
    assert results.wait_for_result(520, 0) is None


def test_late_land_does_not_replace_the_newer_ticket_outside_the_window():
    """互锁取最高票号，低票号更晚到达不能顶替当前 LAND 的索引。"""
    results = CommandResults(EventLog())
    results.record(2, "land", True, "新票成功")
    results.record(1, "land", False, "旧票取消")
    for ticket in range(3, 515):
        results.record(ticket, "hover", True, "完成")
    assert results.wait_for_result(2, 0).message == "新票成功"
    assert results.wait_for_result(1, 0) is None
    results.record(515, "land", True, "下一票")
    assert results.wait_for_result(2, 0) is None


def test_rebuilt_lease_keeps_sequence_but_ignores_previous_grant(monkeypatch):
    """旧连接的迟到授权不能让新连接直接续租。"""
    monkeypatch.setattr(time, "monotonic", lambda: 20.)
    lease = ControlLease("local", EventLog())
    snapshot = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    requests = []

    def send(request):
        future = Future()
        requests.append((request, future))
        return future

    endpoints = LeaseEndpoints(
        node=_clock(lambda: 20), client=SimpleNamespace(service_is_ready=lambda: True, call_async=send),
        acquire_type=SimpleNamespace(Request=SimpleNamespace),
    )
    lease.enable()
    first = lease.bind(endpoints, lambda: snapshot)
    first()
    lease.reset_for_start()
    second = lease.bind(endpoints, lambda: snapshot)
    requests[0][1].set_result(SimpleNamespace(granted=True))
    second()
    assert len(requests) == 1
    lease.enable()
    second()
    assert [(req.sequence, req.release) for req, _ in requests] == [(1, False), (2, False)]


def test_lease_grant_before_status_and_release_during_reacquisition(monkeypatch) -> None:
    """授权回执先到时短暂续租。重新申请途中撤权，须等申请回执后释放。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import ControlHeartbeat
    from guided_interfaces.srv import AcquireControl

    now = 20.
    monkeypatch.setattr(time, "monotonic", lambda: now)
    client = GroundStationRosController(source_id="local")
    monkeypatch.setattr(RosSession, "running", True)
    client.snapshot = lambda: VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    requests, heartbeats = [], []

    def send(request):
        requests.append(request)
        return Future()

    endpoints = LeaseEndpoints(
        node=_clock(lambda: Time(sec=int(now), nanosec=int(now % 1 * 1e9))),
        client=SimpleNamespace(service_is_ready=lambda: True, call_async=send),
        acquire_type=AcquireControl, heartbeat_type=ControlHeartbeat,
        heartbeat_publisher=SimpleNamespace(publish=heartbeats.append),
    )
    state = LeaseProgress()

    client.enable_control()
    client._lease.update(endpoints, state, client.snapshot)
    state.future.set_result(AcquireControl.Response(granted=True, lease_generation=41))
    for now in (20., 20.125, 20.25, 21.):
        client._lease.update(endpoints, state, client.snapshot)
    assert [beat.lease_generation for beat in heartbeats] == [41, 41]
    assert [(beat.sequence, beat.header.stamp) for beat in heartbeats] == [
        (2, Time(sec=20)), (3, Time(sec=20, nanosec=250_000_000)),
    ]
    assert [(req.sequence, req.release) for req in requests] == [(1, False), (4, False)]

    assert not client.release_control(timeout=0)
    assert not client.control_enabled
    client._lease.update(endpoints, state, client.snapshot)
    assert len(requests) == 2
    state.future.set_result(AcquireControl.Response(granted=True, lease_generation=42))
    client._lease.update(endpoints, state, client.snapshot)
    release = requests[-1]
    assert [req.lease_generation for req in requests] == [0, 0, 42]
    assert all(req.client_instance == client._lease.client_instance != 0 for req in requests)
    assert release.release and release.sequence == 5 and release.stamp == Time(sec=21)
    state.release_future.set_result(AcquireControl.Response(granted=True))
    now = 23.
    client._lease.update(endpoints, state, client.snapshot)
    assert state.release_future is None and not client.control_enabled
    assert len(requests) == 3 and len(heartbeats) == 2
    assert all((msg.source_id, msg.lease_duration_ms) == ("local", 1500) for msg in requests + heartbeats)


def test_queued_command_and_results_cannot_borrow_a_reacquired_grant():
    """同名、同连接重获控制后拒绝旧输入，但仍按原票接收已发送命令的终态。"""
    from guided_interfaces.msg import CommandResult as RemoteResult

    client, link, sent = _flight_link()
    earlier = client.request_land()
    link.send_one()
    stale = client.request_hover(confirmed_generation=client.connection_generation, confirmed_lease_generation=41)
    _observe_grant(client, 42)
    fresh = client.request_hover()
    link.send_one()
    link.send_one()
    assert list(sent) == [earlier, fresh]
    cancelled = client.wait_for_result(stale, 0)
    assert not cancelled.success and "持权" in cancelled.message

    topic = RemoteResult(sequence=fresh, source_id="local", command="hover", final=True)
    for wrong in (0, 41):
        topic.lease_generation = wrong
        client._command_results.ingest(topic, True)
    assert client.wait_for_result(fresh, 0) is None
    topic.lease_generation = 42
    client._command_results.ingest(topic, True)
    assert client.wait_for_result(fresh, 0).success
    assert client.wait_for_result(fresh, 0).lease_generation == 42
    topic.sequence, topic.command, topic.lease_generation = earlier, "land", 41
    client._command_results.ingest(topic, True)
    assert client.wait_for_result(earlier, 0).success
    assert client.wait_for_result(earlier, 0).lease_generation == 41


def test_confirmation_cannot_complete_a_missing_grant_or_a_reconnecting_snapshot(monkeypatch):
    """明确确认的两个代次不可缺失、拼接，也不能在读取快照期间跨越同域重连。"""
    client, _, _ = _flight_link()
    snapshot, instance, generation, grant = client.command_context()
    assert instance == client.client_instance and snapshot.control_authority and grant == 41
    for options in (
        {"confirmed_generation": generation},
        {"confirmed_lease_generation": grant},
        {"confirmed_generation": generation, "confirmed_lease_generation": 0},
    ):
        with pytest.raises(ValueError, match="持权代次"):
            client.request_clear_abnormal(**options)

    def reconnect():
        client._session._generation += 1
        return snapshot

    monkeypatch.setattr(client, "snapshot", reconnect)
    with pytest.raises(ValueError, match="持权代次"):
        client.request_clear_abnormal(confirmed_generation=generation, confirmed_lease_generation=grant)
    assert client._command_queue.empty()
