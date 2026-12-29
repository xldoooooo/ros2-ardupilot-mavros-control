"""Observe FCU maintenance races through the production node and isolated ROS services."""
import pytest

from tests.support.avoidance_node import avoidance_node

pytestmark = pytest.mark.integration


def _connection(h, connected):
    """Wait for the native node to consume this connection edge."""
    h.state.connected = connected
    h.until(lambda: h.status[-1].fcu_connected == connected)


def _hold_replies(service, monkeypatch):
    """Keep the real request header so old and current responses can arrive out of order."""
    pending = []
    send = service.send_response
    monkeypatch.setattr(service, "send_response", lambda reply, header: pending.append((reply, header)))

    def release():
        send(*pending.pop(0))

    return pending, release


def test_interval_ack_belongs_to_one_connection_and_ticket(avoidance_node, monkeypatch):
    """A late ACK cannot advance a new chain. Only mandatory streams gate readiness."""
    from guided_interfaces.msg import CommandResult
    from guided_interfaces.srv import FlightCommand
    from mavros_msgs.srv import MessageInterval

    h = avoidance_node
    h.until(lambda: h.status[-1].message_rates_configured)
    service = next(s for s in h.node.services if s.srv_type is MessageInterval)
    requests = []

    def configure(request, response):
        requests.append((request.message_id, request.message_rate))
        response.success = request.message_id != 83
        return response

    monkeypatch.setattr(service, "callback", configure)
    pending, release = _hold_replies(service, monkeypatch)
    for count in (1, 2):
        _connection(h, False)
        _connection(h, True)
        h.until(lambda: len(pending) == count)
    assert requests == [(32, 100.), (32, 100.)]
    command = FlightCommand.Request.COMMAND_CONFIGURE_RATES
    joined = h.command(command)
    assert joined.accepted and joined.message == "消息频率配置已在执行"
    h.until(lambda: h.results and h.results[-1].command == "set_rates")
    ticket = h.results[-1]
    assert ticket.status == CommandResult.STATUS_RUNNING and not ticket.final

    release()  # stale success
    pending[0][0].success = False
    release()  # current failure
    h.until(lambda: h.results[-1].final)
    failure = h.results[-1]
    assert failure.sequence == ticket.sequence and failure.status == CommandResult.STATUS_FAILED
    assert failure.message == "飞控拒绝消息 32 的频率配置"
    assert requests == [(32, 100.), (32, 100.)] and not h.status[-1].message_rates_configured

    started = h.command(command)
    assert started.accepted and started.message == "消息频率配置已启动"
    for interval in [(32, 100.), (31, 100.), (105, 100.), (1, 1.), (33, 5.), (245, 2.)]:
        h.until(lambda: len(pending) == 1)
        assert requests[-1] == interval
        release()
    h.until(lambda: pending and h.status[-1].message_rates_configured
            and h.results[-1].sequence != ticket.sequence and h.results[-1].final)
    assert requests[-1] == (83, 50.)
    completed = h.results[-1]
    assert completed.status == CommandResult.STATUS_SUCCEEDED
    release()
    configured = h.command(command)
    assert configured.accepted and configured.message == "消息频率已经配置"
    h.until(lambda: h.results[-1].sequence != completed.sequence)
    assert h.results[-1].final and h.results[-1].status == CommandResult.STATUS_SUCCEEDED
    assert len(requests) == 9


@pytest.mark.parametrize("outcome", ["complete", "disconnect", "timeout"])
def test_joined_rate_requests_each_finish_once(avoidance_node, monkeypatch, outcome):
    """Two accepted tickets share one chain. An unanswered or obsolete reply cannot strand either."""
    from guided_interfaces.msg import CommandResult
    from guided_interfaces.srv import FlightCommand
    from mavros_msgs.srv import MessageInterval

    h = avoidance_node
    h.until(lambda: h.status[-1].message_rates_configured)
    service = next(s for s in h.node.services if s.srv_type is MessageInterval)
    pending, release = _hold_replies(service, monkeypatch)
    _connection(h, False)
    _connection(h, True)
    h.until(lambda: len(pending) == 1)
    tickets = []
    for _ in range(2):
        request = h.request(FlightCommand)
        request.command, request.ttl_ms = request.COMMAND_CONFIGURE_RATES, 3000
        assert h.call(h.flight, request).accepted
        tickets.append(request.sequence)

    def finals():
        """Preserve all final events including duplicates, in publication order."""
        return [(r.sequence, r.status) for r in h.results if r.sequence in tickets and r.final]

    if outcome == "disconnect":
        _connection(h, False)
    elif outcome == "complete":
        for _ in range(6):
            h.until(lambda: len(pending) == 1)
            release()
    h.until(lambda: len(finals()) == 2, 7. if outcome == "timeout" else 2.)
    expected = CommandResult.STATUS_SUCCEEDED if outcome == "complete" else CommandResult.STATUS_FAILED
    assert finals() == [(ticket, expected) for ticket in tickets]
    if outcome != "complete":
        if outcome == "disconnect":
            _connection(h, True)
        h.until(lambda: len(pending) == 2, 6.)
        release()  # An old ACK must not advance the new chain.
        h.spin(.2)
        assert len(pending) == 1 and not h.status[-1].message_rates_configured
        for _ in range(6):
            h.until(lambda: len(pending) == 1)
            release()
    h.until(lambda: h.status[-1].message_rates_configured)
    h.spin(.3)  # No reply for optional feedback 83.
    assert finals() == [(ticket, expected) for ticket in tickets]


@pytest.mark.parametrize("avoidance_node", [{"fcu_parameter_check_initial_delay_seconds": .1}], indirect=True)
@pytest.mark.parametrize("reconnect", [False, True])
def test_unanswered_parameter_read_cannot_block_new_checks(avoidance_node, monkeypatch, reconnect):
    """A late invalid cache result cannot revoke verification from the replacement read."""
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import Parameter

    h = avoidance_node
    monkeypatch.setattr(h.pubs["param/event"], "publish", lambda _: None)
    _connection(h, False)
    server = rclpy.create_node("param", namespace=h.mavros, context=h.node.context)
    h.executor.add_node(server)
    try:
        server.declare_parameter("GUID_OPTIONS", 0)
        server.declare_parameter("MOT_THST_HOVER", .22)
        service = next(s for s in server.services if s.srv_type is GetParameters)
        pending, release = _hold_replies(service, monkeypatch)
        _connection(h, True)
        h.until(lambda: len(pending) == 1)
        assert not h.status[-1].thrust_mode_verified
        server.set_parameters([Parameter("GUID_OPTIONS", value=8)])
        if reconnect:
            _connection(h, False)
            _connection(h, True)
        h.until(lambda: len(pending) == 2, 2. if reconnect else 7.)
        pending.reverse()
        release()
        h.until(lambda: h.status[-1].thrust_mode_verified)
        release()
        h.spin(.3)
        assert h.status[-1].thrust_mode_verified and not pending
    finally:
        h.executor.remove_node(server)
        server.destroy_node()


@pytest.mark.parametrize("avoidance_node", [{"fcu_parameter_check_initial_delay_seconds": .1}], indirect=True)
def test_parameter_events_supersede_pending_cache_reads(avoidance_node, monkeypatch):
    """A valid but obsolete cache cannot override an intervening negative event."""
    from mavros_msgs.msg import ParamEvent
    from rcl_interfaces.srv import GetParameters
    import rclpy
    from rclpy.parameter import Parameter

    h = avoidance_node
    publisher = h.pubs["param/event"]
    publish = publisher.publish
    monkeypatch.setattr(publisher, "publish", lambda event: None)

    def event(name, value):
        publish(ParamEvent(param_id=name, value=Parameter(name, value=value).get_parameter_value()))

    _connection(h, False)
    server = rclpy.create_node("param", namespace=h.mavros, context=h.node.context)
    h.executor.add_node(server)
    try:
        server.declare_parameter("GUID_OPTIONS", 8)
        server.declare_parameter("MOT_THST_HOVER", .22)
        service = next(s for s in server.services if s.srv_type is GetParameters)
        pending, release = _hold_replies(service, monkeypatch)
        _connection(h, True)
        h.until(lambda: pending and h.status[-1].message_rates_configured)
        event("GUID_OPTIONS", 0)
        event("MOT_THST_HOVER", .25)
        h.until(lambda: "GUID_OPTIONS bit 3 未启用" in h.status[-1].status_message)
        release()
        h.until(lambda: pending)
        assert not h.status[-1].thrust_mode_verified
        release()
        h.until(lambda: h.status[-1].thrust_mode_verified)
        event("MOT_THST_HOVER", 1)
        h.until(lambda: not h.status[-1].thrust_mode_verified)
        assert h.status[-1].status_message == "飞控推力参数事件类型错误: MOT_THST_HOVER"
        event("MOT_THST_HOVER", .24)
        h.until(lambda: h.status[-1].thrust_mode_verified)
    finally:
        h.executor.remove_node(server)
        server.destroy_node()


def test_origin_disconnect_invalidates_echo_and_fails_pending_write(avoidance_node):
    """A confirmed origin is idempotent only until the current FCU connection ends."""
    from geographic_msgs.msg import GeoPointStamped
    from guided_interfaces.msg import CommandResult
    from guided_interfaces.srv import SetGpsOrigin
    from rclpy.qos import DurabilityPolicy, QoSProfile

    h = avoidance_node
    prefix = h.flight.srv_name.rsplit("/", 1)[0]
    client = h.node.create_client(SetGpsOrigin, prefix + "/set_gps_origin")
    writes = []
    subscriber = h.node.create_subscription(
        GeoPointStamped, h.mavros + "/global_position/set_gp_origin", writes.append, 10)
    echo = h.node.create_publisher(
        GeoPointStamped, h.mavros + "/global_position/gp_origin",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    h.until(lambda: client.service_is_ready() and subscriber.get_publisher_count()
            and echo.get_subscription_count())

    def submit():
        request = h.request(SetGpsOrigin)
        request.ttl_ms = 3000
        request.origin.latitude, request.origin.longitude, request.origin.altitude = 30., 120., 15.
        return h.call(client, request)

    assert submit().accepted
    h.until(lambda: len(writes) == 5)
    echo.publish(writes[-1])
    h.until(lambda: h.results and h.results[-1].final)
    assert h.results[-1].status == CommandResult.STATUS_SUCCEEDED
    assert "无需重复写入" in submit().message
    _connection(h, False)
    _connection(h, True)
    assert submit().accepted
    h.until(lambda: len(writes) == 10 and not h.results[-1].final)
    ticket = h.results[-1]
    duplicate = submit()
    assert not duplicate.accepted and duplicate.message == "已有 GPS 原点请求正在等待飞控回读确认"
    _connection(h, False)
    h.until(lambda: h.results[-1].final)
    result = h.results[-1]
    assert result.sequence == ticket.sequence and result.status == CommandResult.STATUS_FAILED
    assert result.message == "飞控连接中断，GPS 原点未能完成回读确认"
