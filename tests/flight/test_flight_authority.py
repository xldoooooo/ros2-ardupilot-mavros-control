"""Observe lease arbitration and command admission on the isolated native executor."""
import pytest

from tests.support.avoidance_node import avoidance_node

pytestmark = pytest.mark.integration


def test_lease_arbitration_keeps_source_history_across_release(avoidance_node):
    """Invalid fields do not spend a sequence. A valid request refused for ownership does."""
    from guided_interfaces.srv import AcquireControl

    h = avoidance_node
    h.leased = False
    other = h.request(AcquireControl)
    other.source_id, other.sequence, other.lease_duration_ms = "alternate", 1, 299
    other.lease_generation = 0
    denied = h.call(h.lease, other)
    assert not denied.granted and denied.message == "租约时长超出允许范围"
    other.lease_duration_ms = 5000
    denied = h.call(h.lease, other)
    assert not denied.granted and denied.message == "控制权正由另一客户端持有"
    assert denied.owner == "avoidance-test" and 0 < denied.lease_remaining_ms <= 3000

    release = h.request(AcquireControl)
    release.release, release.lease_duration_ms = True, 300
    result = h.call(h.lease, release)
    assert result.granted and result.owner == "" and result.lease_remaining_ms == 0
    for request in (release, other):
        denied = h.call(h.lease, request)
        assert not denied.granted and denied.message == "租约请求序号重复或乱序"
    restarted = AcquireControl.Request(source_id=release.source_id, stamp=release.stamp,
                                       client_instance=release.client_instance, lease_duration_ms=1500)
    for sequence in (1, 2):
        restarted.sequence = sequence
        denied = h.call(h.lease, restarted)
        assert not denied.granted and denied.message == "租约请求序号重复或乱序"
    other.sequence += 1
    result = h.call(h.lease, other)
    assert result.granted and result.owner == other.source_id and 0 < result.lease_remaining_ms <= 5000
    release.sequence += 1
    denied = h.call(h.lease, release)
    assert not denied.granted and denied.message == "当前客户端不是控制权持有者"
    h.until(lambda: h.status[-1].lease_active and h.status[-1].lease_owner == other.source_id)


def test_sender_clock_and_command_sequence_are_shared_by_all_flight_inputs(avoidance_node):
    """A wall-clock offset is legal. Only a valid envelope spends a flight sequence."""
    from guided_interfaces.msg import CommandResult, MotionIntent
    from guided_interfaces.srv import AcquireControl, ExecuteWaypoints, FlightCommand, SetGpsOrigin, SetNavigationMode

    h = avoidance_node
    h.leased = False
    prefix = h.flight.srv_name.rsplit("/", 1)[0]
    origin = h.node.create_client(SetGpsOrigin, prefix + "/set_gps_origin")
    navigation = h.node.create_client(SetNavigationMode, prefix + "/set_navigation_mode")
    h.until(lambda: origin.service_is_ready() and navigation.service_is_ready()
            and h.motion.get_subscription_count())
    lease = h.request(AcquireControl)
    lease.lease_duration_ms = 5000
    lease.stamp.sec += 4 * 86400
    assert h.call(h.lease, lease).granted

    def denied(client, request, reason):
        result = h.call(client, request)
        assert not result.accepted and result.message == reason

    flight = h.request(FlightCommand)
    flight.command, flight.sequence, flight.ttl_ms = 255, lease.sequence, 49
    denied(h.flight, flight, "命令有效期超出允许范围")
    flight.ttl_ms = 3000
    denied(h.flight, flight, "命令已过期")
    flight.stamp.sec = lease.stamp.sec + 10
    denied(h.flight, flight, "命令发送时间快于当前地面站本地时间基准")
    flight.stamp = lease.stamp
    flight.source_id = "alternate"
    denied(h.flight, flight, "地面站本地时间基准未建立，请重新申请控制权")
    flight.source_id = lease.source_id
    denied(h.flight, flight, "未知飞行命令")

    for client, service in ((h.flight, FlightCommand), (h.waypoints, ExecuteWaypoints),
                            (origin, SetGpsOrigin), (navigation, SetNavigationMode)):
        duplicate = service.Request(stamp=lease.stamp, source_id=lease.source_id,
                                    sequence=flight.sequence, ttl_ms=3000, lease_generation=h.lease_generation)
        denied(client, duplicate, "命令序号重复或乱序")
    motion = MotionIntent(source_id=lease.source_id, sequence=flight.sequence, ttl_ms=3000, lease_generation=h.lease_generation)
    motion.header.stamp = lease.stamp
    h.motion.publish(motion)
    h.until(lambda: h.results)
    result = h.results[-1]
    assert (result.source_id, result.sequence, result.command) == (lease.source_id, flight.sequence, "motion")
    assert result.final and result.status == CommandResult.STATUS_REJECTED and result.message == "命令序号重复或乱序"


@pytest.mark.parametrize("handover", [
    "renew", "released", "reacquire", "peer", "expired", "spent", "clock-step",
])
def test_lease_boundary_for_first_delivery(avoidance_node, handover):
    """Contrast an old first delivery with a new command after a small sender clock step."""
    from guided_interfaces.srv import AcquireControl, FlightCommand

    h = avoidance_node
    h.leased = False

    def lease(*, release=False, source="avoidance-test"):
        """Check each explicit transition on the real node, without background heartbeats."""
        grant = h.request(AcquireControl)
        grant.source_id = source
        grant.release, grant.lease_duration_ms = release, 3000
        state = h.call(h.lease, grant)
        assert state.granted and state.owner == ("" if release else source)

    lease()
    stamp = h.node.get_clock().now().to_msg()

    def make_hover():
        """Flight tickets and lease sequences have independent counters on a real client."""
        return FlightCommand.Request(
            source_id="avoidance-test", sequence=1, command=FlightCommand.Request.COMMAND_HOVER,
            ttl_ms=1500, stamp=stamp, lease_generation=h.lease_generation,
        )

    command = None if handover == "clock-step" else make_hover()
    if handover == "spent":
        assert h.call(h.flight, command).accepted
    h.spin(.08)
    if handover != "renew":
        lease(release=True)
    if handover != "released":
        lease(source="peer" if handover == "peer" else "avoidance-test")
    h.spin(1.55 if handover == "expired" else .06)
    if handover == "clock-step":
        # Same source, stamp and ticket. Only the new grant distinguishes this sender clock step.
        command = make_hover()
    reply = h.call(h.flight, command)
    h.spin(.18)
    print("first-delivery", handover, command.sequence, reply.accepted, reply.message,
          h.status[-1].lease_owner, h.status[-1].control_mode, "attitudes", len(h.attitudes))
    assert reply.accepted == (handover in ("renew", "clock-step"))
    if handover == "reacquire":
        assert command.lease_generation != h.lease_generation
        assert reply.message == "命令与当前持权代次不符"
        assert not h.attitudes
        # A stale packet cannot consume even the new owner's first flight ticket.
        assert h.call(h.flight, make_hover()).accepted


def test_every_flight_channel_rejects_previous_term_before_spending_ticket(avoidance_node):
    """One old ticket cannot cancel, replace, steer or maintain the next owner's flight."""
    from guided_interfaces.msg import CommandResult, MotionIntent
    from guided_interfaces.srv import AcquireControl, ExecuteWaypoints, FlightCommand, SetGpsOrigin, SetNavigationMode

    h = avoidance_node
    h.leased = False
    prefix = h.flight.srv_name.rsplit("/", 1)[0]
    origin = h.node.create_client(SetGpsOrigin, prefix + "/set_gps_origin")
    navigation = h.node.create_client(SetNavigationMode, prefix + "/set_navigation_mode")
    h.until(lambda: origin.service_is_ready() and navigation.service_is_ready()
            and h.motion.get_subscription_count())
    old = h.lease_generation
    stamp = h.node.get_clock().now().to_msg()
    for release in (True, False):
        lease = h.request(AcquireControl)
        lease.release, lease.lease_duration_ms = release, 3000
        assert h.call(h.lease, lease).granted
    assert h.lease_generation and h.lease_generation != old

    for generation in (old, 0):
        kwargs = dict(source_id="avoidance-test", sequence=1, ttl_ms=3000, lease_generation=generation)
        for client, service in ((h.flight, FlightCommand), (h.waypoints, ExecuteWaypoints),
                                (origin, SetGpsOrigin), (navigation, SetNavigationMode)):
            command = service.Request(stamp=stamp, **kwargs)
            if service is FlightCommand:
                command.command = command.COMMAND_LAND
            reply = h.call(client, command)
            assert not reply.accepted and reply.message == "命令与当前持权代次不符"
        motion = MotionIntent(**kwargs)
        motion.header.stamp = stamp
        h.motion.publish(motion)
        h.until(lambda: any(r.command == "motion" and r.lease_generation == generation for r in h.results))
        result = h.results[-1]
        assert result.status == CommandResult.STATUS_REJECTED and result.final
        assert result.sequence == 1 and result.message == "命令与当前持权代次不符"
    assert not h.attitudes
    current = h.request(FlightCommand)
    current.command, current.ttl_ms, current.sequence = current.COMMAND_HOVER, 3000, 1
    assert h.call(h.flight, current).accepted
    h.until(lambda: any(r.command == "hover" and r.lease_generation == h.lease_generation and r.final
                        and r.status == CommandResult.STATUS_SUCCEEDED for r in h.results))


def test_restarted_client_with_same_name_cannot_borrow_previous_grant(avoidance_node):
    """A rebooted ground process has a new instance and its own two sequence histories."""
    from guided_interfaces.msg import ControlHeartbeat
    from guided_interfaces.srv import AcquireControl, FlightCommand

    h = avoidance_node
    h.leased = False
    first = h.request(FlightCommand)
    first.command, first.ttl_ms = first.COMMAND_HOVER, 3000
    assert h.call(h.flight, first).accepted
    old = h.lease_generation
    late_release = h.request(AcquireControl)
    late_release.release, late_release.lease_duration_ms, late_release.sequence = True, 3000, 999
    h.until(lambda: h.heartbeat.get_subscription_count())
    restarted = AcquireControl.Request(source_id=first.source_id, client_instance=811,
                                       stamp=first.stamp, sequence=1, lease_duration_ms=1500)
    assert not h.call(h.lease, restarted).granted
    release = h.request(AcquireControl)
    release.release, release.lease_duration_ms = True, 3000
    assert h.call(h.lease, release).granted
    restarted.sequence = 2
    assert h.call(h.lease, restarted).granted
    current = h.lease_generation
    h.until(lambda: h.status[-1].lease_active and h.status[-1].lease_generation == current)
    assert current != old and h.status[-1].lease_client_instance == restarted.client_instance
    stale = ControlHeartbeat(source_id=first.source_id, sequence=998, lease_generation=old, lease_duration_ms=5000)
    stale.header.stamp = first.stamp
    h.heartbeat.publish(stale)
    assert not h.call(h.lease, late_release).granted
    h.spin(.2)
    status = h.status[-1]
    assert status.lease_generation == current and 0 < status.lease_remaining_ms <= 1500
    command = h.request(FlightCommand)
    command.sequence, command.command, command.ttl_ms = 1, first.COMMAND_HOVER, 3000
    assert h.call(h.flight, command).accepted


def test_ground_client_renews_reports_and_restarts_in_one_private_domain(avoidance_node, monkeypatch):
    """Exercise the real worker, status identity, heartbeat and reliable result over ROS."""
    from guided_interfaces.srv import AcquireControl

    from ground_station_core import ros_connection
    from ground_station_core.config import LEASE_DURATION_MS
    from ground_station_core.ros_controller import GroundStationRosController

    h = avoidance_node
    h.leased = False
    release = h.request(AcquireControl)
    release.release, release.lease_duration_ms = True, 3000
    assert h.call(h.lease, release).granted
    prefix = h.flight.srv_name.rsplit("/", 1)[0]
    monkeypatch.setattr(ros_connection, "INTERFACE_PREFIX", prefix)
    monkeypatch.setattr(ros_connection, "STATUS_TOPIC", prefix + "/status")

    previous = 0
    for _ in range(2):
        client = GroundStationRosController(source_id="fixed-name")
        try:
            client.start(domain_id=h.node.context.get_domain_id(), discovery_range="LOCALHOST")
            assert client.ready, client.error
            client.enable_control()
            h.until(lambda: client.snapshot().control_authority)
            generation = client.snapshot().lease_generation
            assert generation and generation != previous
            h.spin(LEASE_DURATION_MS / 1000 + .3)
            assert client.snapshot().control_authority and client.snapshot().lease_generation == generation
            ticket = client.request_hover()
            assert ticket == 1
            h.until(lambda: client.wait_for_result(ticket, 0) is not None)
            assert client.wait_for_result(ticket, 0).success
            assert client.release_control()
            h.until(lambda: not h.status[-1].lease_active and not client.snapshot().control_authority)
            previous = generation
        finally:
            client.stop()


def test_unanswered_applications_cancelled_before_server_receipt_cannot_reacquire(avoidance_node):
    """An expired owner is still recorded. Out-of-order cancellations must also work in this state."""
    from guided_interfaces.srv import AcquireControl

    h = avoidance_node
    h.leased = False
    release = h.request(AcquireControl)
    release.release, release.lease_duration_ms = True, 3000
    assert h.call(h.lease, release).granted

    def request(sequence, cancel=0):
        return AcquireControl.Request(
            stamp=h.node.get_clock().now().to_msg(), source_id=release.source_id, client_instance=701,
            sequence=sequence, lease_duration_ms=300, release=bool(cancel), cancel_acquire_sequence=cancel,
        )

    first = h.call(h.lease, request(1))
    assert first.granted
    h.until(lambda: h.status[-1].lease_generation == first.lease_generation and not h.status[-1].lease_active)
    assert h.status[-1].lease_owner == release.source_id
    pending = [request(10), request(13)]
    for target in reversed(pending):
        assert not h.call(h.lease, request(target.sequence + 1, cancel=target.sequence)).granted
    for delayed in pending:
        assert not h.call(h.lease, delayed).granted
    assert h.call(h.lease, request(12)).granted


@pytest.mark.parametrize("order", ["rejected", "123", "312", "231"])
def test_exit_after_lease_retry_does_not_leave_the_native_node_owned(avoidance_node, monkeypatch, order):
    """Deliver ground requests to the real service in a chosen order, withholding ACKs and status."""
    from concurrent.futures import Future
    from types import SimpleNamespace

    from guided_interfaces.srv import AcquireControl
    from ground_station_core import control_lease
    from ground_station_core.config import INTERFACE_VERSION
    from ground_station_core.event_log import EventLog
    from ground_station_core.models import VehicleSnapshot

    h = avoidance_node
    h.leased = False
    release = h.request(AcquireControl)
    release.release, release.lease_duration_ms = True, 3000
    assert h.call(h.lease, release).granted

    now = 20.
    monkeypatch.setattr(control_lease, "time", SimpleNamespace(monotonic=lambda: now))
    requests = []

    def capture(request):
        future = Future()
        requests.append((request, future))
        return future

    endpoints = control_lease.LeaseEndpoints(
        h.node, SimpleNamespace(service_is_ready=lambda: True, call_async=capture), AcquireControl,
    )
    lease, state = control_lease.ControlLease("delayed", EventLog()), control_lease.LeaseProgress()
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    now += 1.6
    lease.update(endpoints, state, lambda: idle)
    if order == "rejected":
        assert h.call(h.lease, requests[0][0]).granted
        refused = h.call(h.lease, requests[1][0])
        assert not refused.granted and refused.owner == "delayed"
        requests[1][1].set_result(refused)
        lease.update(endpoints, state, lambda: idle)
        order = "3"
    assert not lease.release(True, lambda: idle, timeout=0)
    now += .6
    lease.update(endpoints, state, lambda: idle)
    assert len(requests) == 3 and requests[-1][0].release
    replies = {key: h.call(h.lease, requests[int(key) - 1][0]) for key in order}
    requests[-1][1].set_result(replies["3"])
    lease.update(endpoints, state, lambda: idle)
    last = replies[order[-1]]
    assert last.owner == "" and last.lease_remaining_ms == 0


def test_lost_withdrawal_repeated_after_a_refused_later_request(avoidance_node):
    """A delayed withdrawal cannot lower the shared cursor. Its exact retry can still release."""
    from guided_interfaces.srv import AcquireControl

    h = avoidance_node
    h.leased = False
    release = h.request(AcquireControl)
    release.release, release.lease_duration_ms = True, 3000
    assert h.call(h.lease, release).granted

    def send(sequence, cancel=0):
        return h.call(h.lease, AcquireControl.Request(
            source_id="withdraw", client_instance=701, stamp=h.node.get_clock().now().to_msg(),
            sequence=sequence, lease_duration_ms=1500, release=bool(cancel), cancel_acquire_sequence=cancel,
        ))

    first = send(1)
    assert first.granted
    assert not send(3).granted
    late = send(2, cancel=1)
    assert not late.granted and late.owner == "withdraw"
    h.until(lambda: h.status[-1].lease_generation == first.lease_generation)
    assert h.status[-1].lease_grant_sequence == 1
    retry = send(4, cancel=1)
    assert retry.granted and not retry.owner
    h.until(lambda: not h.status[-1].lease_owner)
    assert h.status[-1].lease_grant_sequence == 0
    repeated = send(5, cancel=1)
    assert not repeated.granted and not repeated.owner
    assert send(6).granted
    assert not send(7, cancel=1).granted
