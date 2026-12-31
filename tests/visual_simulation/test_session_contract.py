"""Station / isolated worker contract over the real socket type, without ROS or an aircraft."""

import socket
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from ground_station_core.command_results import (
    RESULT_WINDOW,
    CommandResults,
    reconcile_gap,
)
from ground_station_core.command_transport import CommandEndpoints, ServiceEndpoint
from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.event_log import EventLog
from ground_station_core.models import (
    CommandResult,
    FlightMode,
    MotionGuardMode,
    MotionGuardState,
    VehicleSnapshot,
)
from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.waypoint_io import Waypoint
from visual_simulation.disturbances import Schedule
from visual_simulation.session import Session
from visual_simulation.sitl import station_link as link
from visual_simulation.sitl import station_packets as packets
from visual_simulation.sitl.mission import Mission

_PROFILE = (0, 2, 1)
_CONFIRM = {"confirmed_generation": 3, "confirmed_lease_generation": 45}


@pytest.fixture
def pair(tmp_path):
    """One grant and an existing session with the ROS endpoints replaced."""
    client = Session(tmp_path)
    client.id, client.worker = "station", Mock()
    mission = Mock(options=client.options, sorties=0)
    mission.rec.manifest = {"scene": client.scene}
    mission.rec.seconds.return_value = 0.4
    mission.node.feed.rig = mission.node.feed.last = None
    mission.node.feed.error = mission.rec.timeline_error = mission.telemetry.error = None
    ctrl = mission.ctrl
    ctrl.source_id, ctrl.client_instance, ctrl.connection_generation = client.source_id, 17, 3
    ctrl.snapshot.return_value = VehicleSnapshot(
        connected=True, onboard_available=True, control_authority=True, lease_active=True,
        lease_owner=ctrl.source_id, lease_client_instance=ctrl.client_instance, lease_generation=45,
        waypoint_configuration_locked=True, flight_strategy=link.Strategy.STRAIGHT,
        locked_reference_generator=link.Generator.TRAPEZOIDAL_PROFILE,
        locked_tracking_controller=link.Tracker.TRAJECTORY_PD_DOB,
    )
    ctrl.command_context.side_effect = lambda: (
        ctrl.snapshot(), ctrl.client_instance, ctrl.connection_generation, ctrl.snapshot().lease_generation,
    )
    ctrl.preview_samples.return_value = [(0.3, 14, ctrl.snapshot())]
    ctrl.results_after.return_value = []
    local, worker = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with local, worker:
        local.settimeout(2)
        client.channel = local
        server = link._Link(mission, worker, client.id)
        server.started = True
        mission.poll_control = server.poll
        server._display()
        client._accept(packets.receive(local))
        yield client, server


def test_stick_release_cannot_cancel_a_subsequent_route(pair):
    client, server = pair
    client._send("waypoints")
    client.send_stick((0., 0., 0., 0.), start=False, sampled_at=time.monotonic(), **_CONFIRM)
    server._drain()
    assert [row["op"] for row in server.queue] == ["waypoints", "stick"]
    client.request_hover()
    server._drain()
    assert [row["op"] for row in server.queue] == ["hover"]


def test_capacity_refuses_new_round_but_allows_takeover_and_landing(pair):
    client, server = pair
    client._budget = Mock()
    client._budget.check.side_effect = ValueError("仅供收尾")
    with pytest.raises(ValueError, match="仅供收尾"):
        client.request_takeoff(1.2, *_PROFILE, **_CONFIRM)
    assert client.request_hover(**_CONFIRM) == 1
    assert client.request_land(**_CONFIRM) == 2
    client._budget.check.assert_called_once_with(next_round=True)
    assert [packets.receive(server.channel)["op"] for _ in range(2)] == ["hover", "land"]


def test_local_preview_and_authorization_expire_together(pair):
    client, server = pair
    snapshot, instance, generation, grant = client.command_context()
    assert snapshot.control_authority and (instance, generation, grant) == (17, 3, 45)
    received, stamp, pose = client.preview_samples(0)[0]
    assert stamp == 14 and pose.lease_generation == 45 and not client.preview_samples(received)
    client._received_at -= 10
    assert not client.ready and not client.preview_samples(0)
    assert not client.snapshot().connected and not client.lease_generation
    with pytest.raises(ValueError, match="未就绪"):
        client.request_land(**_CONFIRM)
    server._display()
    client._accept(packets.receive(client.channel))
    assert client.ready and client.snapshot().connected
    for old in (
        {"confirmed_generation": 3}, {"confirmed_lease_generation": 45},
        dict(_CONFIRM, confirmed_generation=2), dict(_CONFIRM, confirmed_lease_generation=0),
        dict(_CONFIRM, confirmed_lease_generation=44),
    ):
        with pytest.raises(ValueError, match="持权"):
            client.request_hover(**old)
    with pytest.raises(ValueError, match="地图"):
        client.request_takeoff(1, *_PROFILE, confirmed_navigation=("map", "old"))
    assert client.number == 0


@pytest.mark.parametrize("change", ["connection", "client", "lease"])
def test_reconnect_or_new_grant_cannot_reuse_authorization(pair, change):
    client, server = pair
    client.request_takeoff(1, *_PROFILE, **_CONFIRM)
    request = packets.receive(server.channel)
    ctrl = server.ctrl
    if change == "connection":
        ctrl.connection_generation += 1
    elif change == "client":
        ctrl.client_instance += 1
    else:
        ctrl.snapshot.return_value = replace(ctrl.snapshot(), lease_generation=46)
    with pytest.raises(ValueError, match="持权"):
        link._dispatch(server.mission, request, server.channel)
    ctrl.request_takeoff.assert_not_called()
    server.mission._gate.assert_not_called()


@pytest.mark.parametrize("during_gate", [False, True])
def test_pending_takeoff_before_arming_cannot_be_repeated(pair, during_gate):
    client, server = pair
    client.request_takeoff(1.2, *_PROFILE, **_CONFIRM)
    request = packets.receive(server.channel)

    def starting():
        server.ctrl.snapshot.return_value = replace(server.ctrl.snapshot(), active_mode=FlightMode.TAKEOFF)

    if during_gate:
        server.mission._gate.side_effect = starting
    else:
        starting()
    with pytest.raises(ValueError, match="重复起飞"):
        link._dispatch(server.mission, request, server.channel)
    assert server.mission._gate.call_count == int(during_gate)
    server.ctrl.request_takeoff.assert_not_called()


def test_actual_enqueue_receives_original_grant_for_every_command(pair, monkeypatch):
    client, server = pair
    monkeypatch.setattr(link, "verify_sockets", lambda *_: None)
    ctrl = server.ctrl
    for action, args in (
        ("request_takeoff", (1.2, *_PROFILE)),
        ("request_hover", ()), ("adjust_velocity", (0.1, 0, 0, 0)),
        ("request_land", ()), ("request_clear_abnormal", ()),
        ("request_waypoints", ((Waypoint(1, 0, 1, 0),), *_PROFILE, ("photo-A",))),
    ):
        if action == "request_waypoints":
            ctrl.snapshot.return_value = replace(ctrl.snapshot(), armed=True)
        ticket = getattr(client, action)(*args, **_CONFIRM)
        request = packets.receive(server.channel)
        assert request["number"] == ticket and request["client_instance"] == ctrl.client_instance
        link._dispatch(server.mission, request, server.channel)
        if action == "request_takeoff":
            assert server.mission.flight_requested is True
        kwargs = getattr(ctrl, action).call_args.kwargs
        assert _CONFIRM.items() <= kwargs.items()
        if action in ("request_takeoff", "request_waypoints"):
            assert kwargs["confirmed_navigation"] == ("odom", "")
    assert ctrl.request_waypoints.call_args.args[-1] == ["photo-A"]


def test_motion_guard_crosses_both_station_hops_and_rechecks_lock(pair, monkeypatch):
    client, server = pair
    server.next_frame = float("inf")  # Only deliver the two explicit snapshots below.
    monkeypatch.setattr(link, "verify_sockets", lambda *_: None)
    ctrl = server.ctrl
    ctrl.snapshot.return_value = replace(ctrl.snapshot(), waypoint_configuration_locked=False)
    server._display()
    client._accept(packets.receive(client.channel))
    client.request_takeoff(1, *_PROFILE, motion_guard=MotionGuardMode.ENFORCE)
    request = packets.receive(server.channel)
    link._dispatch(server.mission, request, server.channel)
    assert ctrl.request_takeoff.call_args.kwargs["motion_guard"] == MotionGuardMode.ENFORCE
    ctrl.snapshot.return_value = replace(
        ctrl.snapshot(), armed=True, waypoint_configuration_locked=True,
        locked_motion_guard=MotionGuardMode.ENFORCE, motion_guard_state=MotionGuardState.NORMAL,
    )
    server._display()
    client._accept(packets.receive(client.channel))
    assert client.snapshot().locked_motion_guard is MotionGuardMode.ENFORCE
    assert client.snapshot().motion_guard_state is MotionGuardState.NORMAL
    points = (Waypoint(1, 0, 1, 0),)
    with pytest.raises(ValueError, match="运动保护"):
        client.request_waypoints(points, *_PROFILE)
    client.request_waypoints(points, *_PROFILE, motion_guard=MotionGuardMode.ENFORCE)
    request = packets.receive(server.channel)
    with pytest.raises(ValueError, match="运动保护"):
        link._dispatch(server.mission, dict(request, profile=[*_PROFILE, 1]), server.channel)
    ctrl.request_waypoints.assert_not_called()
    link._dispatch(server.mission, request, server.channel)
    assert ctrl.request_waypoints.call_args.kwargs["motion_guard"] == MotionGuardMode.ENFORCE


@pytest.fixture
def tag_request(pair, tmp_path, monkeypatch):
    """A single route table sent over the station channel, with the calibration service in memory."""
    client, server = pair
    monkeypatch.setattr(link, "verify_sockets", lambda *_: None)
    ctrl, mission = server.ctrl, server.mission
    ctrl.snapshot.return_value = replace(ctrl.snapshot(), armed=True)
    mission.rec.path = tmp_path
    mission.cleaning = False
    server.next_frame = float("inf")
    mission.node.tag = SimpleNamespace(
        service_available=True, active=False, automatic_owner="", application_state=0, APPLICATION_UNKNOWN=9,
        service_instance_id="simulation", window_revision=3, configured_tag_ids=[2],
    )
    mission.node.count_services.return_value = 1
    service = mission.node.create_client.return_value
    service.service_is_ready.return_value = True
    point = Waypoint(1, 0, 1, 0, is_calibration=True, calibration_tag_id=2)
    client.request_waypoints([point], *_PROFILE, route_tags={2: (1, 0, 0, 6, .15)})
    server.active = packets.receive(server.channel)
    yield client, server, service
    mission.node.destroy_client.assert_called_once_with(service)


@pytest.mark.integration
@pytest.mark.parametrize("boundary", ["before_save", "during_readback"])
def test_tag_transaction_checks_authority_before_save_and_while_waiting(tag_request, boundary):
    client, server, service = tag_request
    ctrl, mission = server.ctrl, server.mission

    def waiting(_predicate, _timeout, label):
        if boundary == "before_save":
            ctrl.snapshot.return_value = replace(ctrl.snapshot(), lease_generation=46)
        elif label == "Tag 保存":
            client.request_hover()
            mission.poll_control()

    mission.wait.side_effect = waiting
    with pytest.raises(ValueError, match="持权|接管"):
        link._dispatch(mission, server.active, server.channel)
    assert service.call_async.call_count == int(boundary == "during_readback")
    ctrl.request_waypoints.assert_not_called()


@pytest.mark.integration
@pytest.mark.parametrize("boundary", ["stop", "takeover", "wrong_table", "wrong_path", "wrong_yaw", "yaw_roundtrip"])
def test_tag_save_accepted_is_not_waypoint_authority(tag_request, tmp_path, boundary):
    """An accepted save still requires a matching table and the active operator at status readback."""
    from correction_service.config import format_tag_csv, parse_tag_csv

    client, server, service = tag_request
    ctrl, mission = server.ctrl, server.mission
    node = mission.node

    def save(request):
        assert request.save and request.source_id == ctrl.source_id
        assert (request.expected_service_instance_id, request.expected_window_revision) == ("simulation", 3)
        node.tag = SimpleNamespace(**dict(vars(node.tag), window_revision=4))
        path = tmp_path / "config/correction/tag_pose.csv"
        # save_tag_config canonicalizes to disk, then ConfigureTags serializes the loaded table.
        tags = parse_tag_csv(format_tag_csv(parse_tag_csv(request.csv)))
        if boundary == "wrong_path":
            path = tmp_path / "other/tag_pose.csv"
        if boundary == "wrong_table":
            tags[2] = replace(tags[2], x=1.01)
        if boundary == "wrong_yaw":
            tags[2] = replace(tags[2], yaw_rad=tags[2].yaw_rad + 1e-7)
        response = SimpleNamespace(accepted=True, service_instance_id=node.tag.service_instance_id,
                                   window_revision=4, config_path=str(path), csv=format_tag_csv(tags), message="saved")
        return SimpleNamespace(done=lambda: True, result=lambda: response)

    def wait(predicate, timeout, label):
        def read():
            result = predicate()
            if result and label == "Tag 缓存生效":
                if boundary == "stop":
                    client.cleanup()
                elif boundary == "takeover":
                    client.request_hover()
            return result

        return Mission.wait(mission, read, timeout, label)

    service.call_async.side_effect = save
    mission.wait.side_effect = wait
    if boundary == "yaw_roundtrip":
        ctrl.request_waypoints.return_value = 67
        assert link._dispatch(mission, server.active, server.channel) == 67
    elif boundary == "stop":
        with pytest.raises(link._Stop):
            link._dispatch(mission, server.active, server.channel)
        assert server.stop()[0] == "cancelled"
        client._accept(packets.receive(client.channel))
        assert not client.wait_for_result(server.active["number"], 0).success
    else:
        with pytest.raises(ValueError, match="接管" if boundary == "takeover" else "回读不一致"):
            link._dispatch(mission, server.active, server.channel)
        if boundary == "takeover":
            assert [row["op"] for row in server.queue] == ["hover"]
    assert ctrl.request_waypoints.call_count == int(boundary == "yaw_roundtrip")


@pytest.mark.parametrize(("action", "backend", "grant", "allowed"), [
    ("hide_tags", "opencv", 45, True), ("camera_stop", "opencv", 45, True),
    ("hide_tags", "ue", 45, False), ("camera_stop", "ue", 45, True),
    ("hide_tags", "none", 45, False), ("camera_stop", "none", 45, False),
    ("odin_outage", "none", 45, True), ("odin_outage", "opencv", 46, False),
])
def test_station_injection_uses_the_authorized_session_and_source_clock(pair, action, backend, grant, allowed):
    """Only an accepted request can become a disturbance at the next simulated source sample."""
    client, server = pair
    mission, feed = server.mission, server.mission.node.feed
    mission.options["video"]["backend"] = backend
    if backend == "none":
        mission.options.update(correction="off", tag_search=False)
    mission.rec.manifest["experiment"] = mission.options
    feed.ue = backend == "ue"
    feed.schedule = Schedule(mission.rec)
    server.next_frame = float("inf")
    ticket = client._send("inject", action=action, duration_s=2)
    server.ctrl.snapshot.return_value = replace(server.ctrl.snapshot(), lease_generation=grant)
    mission.stack.check.side_effect = lambda: client.cleanup() if mission.stack.check.call_count == 2 else None
    with pytest.raises(link._Stop):
        server.run()
    server.stop()
    client._accept(packets.receive(client.channel))
    result = client.wait_for_result(ticket, 0)
    assert result.success is allowed
    if backend == "ue" and action == "hide_tags":
        assert "UE" in result.message
    assert not feed.schedule.until
    feed.schedule.tick(25., .5, 0)
    assert feed.schedule.until == ({action: 27.} if allowed else {})
    raw = ({"pose": (1, 2, 3)}, {})
    assert feed.schedule.odin(raw) == (None if allowed and action == "odin_outage" else raw)
    feed.schedule.tick(27., .6, 0)
    assert not feed.schedule.until and feed.schedule.odin(raw) == raw
    assert sum(c.args[0] == "manual_injection" for c in mission.rec.event.call_args_list) == int(allowed)


@pytest.mark.parametrize("grant", [45, 46])
def test_pole_change_acknowledges_only_this_authorized_session_and_waits_for_scan(pair, grant):
    """Local scene changes cannot manufacture a flight receipt or an applied scan."""
    client, server = pair
    mission = server.mission
    with pytest.raises(ValueError, match="仅圆柱"):
        client.request_obstacle(True)
    client.options.update(native_planner=True, correction="off", tag_search=False, strategy="avoid")
    client.scene["world"] = {"cylinder_demo": {"automatic": True}}
    lidar = mission.node.lidar
    lidar.preview = {"t": .3, "revision": 0, "cylinder": None, "path": "scans/0.npy", "count": 25}
    lidar.set_obstacle.return_value = 1
    server._display()
    client._accept(packets.receive(client.channel))
    assert client.scan == lidar.preview
    server.next_frame = float("inf")
    ticket = client.request_obstacle(True, center_xy=(1.5, 0), **_CONFIRM)
    server.ctrl.snapshot.return_value = replace(server.ctrl.snapshot(), lease_generation=grant)
    mission.stack.check.side_effect = lambda: client.cleanup() if mission.stack.check.call_count == 2 else None
    with pytest.raises(link._Stop):
        server.run()
    server.stop()
    client._accept(packets.receive(client.channel))
    assert client.wait_for_result(ticket, 0).success == (grant == 45)
    if grant == 45:
        lidar.set_obstacle.assert_called_once_with(True, center_xy=[1.5, 0])
    else:
        lidar.set_obstacle.assert_not_called()
    assert client.scan["revision"] == 0 and not server.tickets


def _finish(server):
    """Drive the same serve loop with the test thread acting as its private operator."""
    with server.channel:
        return link.serve(server.mission, server.channel, server.session)


@pytest.fixture
def dispatch(pair):
    """Install a real queue behind the private socket, with in-memory ROS endpoints only."""
    from builtin_interfaces.msg import Time

    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import FlightCommand

    client, previous = pair
    ctrl = GroundStationRosController(source_id=client.source_id)
    previous.mission.ctrl = ctrl
    server = link._Link(previous.mission, previous.channel, client.id)
    previous.mission.poll_control = server.poll
    server.started = True
    ctrl._session._generation = 3
    ctrl._session._active_domain_id = 229
    ctrl.enable_control()
    ctrl._state.update(ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner=ctrl.source_id,
        lease_generation=45, lease_client_instance=ctrl.client_instance, lease_grant_sequence=ctrl._lease.next_sequence(),
    ))
    server._display()
    client._accept(packets.receive(client.channel))
    node, service = Mock(), Mock()
    node.get_clock().now().to_msg.return_value = Time(sec=12)
    ports = CommandEndpoints(node=node, flight=ServiceEndpoint(service, FlightCommand.Request))
    return client, server, ports


@pytest.mark.integration
@pytest.mark.parametrize("end", ["stop", "saturated_stop", "eof"])
def test_socket_close_blocks_ros_before_mission_thread_reads_it(dispatch, end):
    client, server, ports = dispatch
    ticket = client.request_land()
    request = packets.receive(server.channel)
    raw = link._dispatch(server.mission, request, server.channel)
    server.tickets[raw] = request

    def close_at_stamp():
        if end == "stop":
            client.cleanup()
        elif end == "saturated_stop":
            client.channel.shutdown(socket.SHUT_WR)
        else:
            client.channel.close()
        return stamp.return_value

    stamp = ports.node.get_clock().now().to_msg
    stamp.side_effect = close_at_stamp
    server.ctrl._command_transport(ports).send_one()
    stamp.assert_called_once()
    ports.flight.client.call_async.assert_not_called()
    assert not server.ctrl.wait_for_result(raw, 0).success
    if end == "eof":
        with pytest.raises(ConnectionError):
            server._drain()
        return
    with pytest.raises(link._Stop):
        server._drain()
    assert server.stop()[0] == "cancelled"
    client._accept(packets.receive(client.channel))
    result = client.wait_for_result(ticket, 0)
    assert not result.success and "未发送" in result.message and not client._pending


@pytest.mark.integration
def test_stick_sample_keeps_both_axes_grant_and_age_across_worker(dispatch):
    """Exercise the actual station socket, controller queue and generated stick message."""
    from guided_interfaces.msg import ControlStatus, StickIntent

    client, server, ports = dispatch
    ctrl = server.ctrl
    ctrl._state.update(ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner=ctrl.source_id,
        lease_generation=45, lease_client_instance=ctrl.client_instance, lease_grant_sequence=ctrl._lease.next_sequence(),
        fcu_connected=True, armed=True, control_mode=ControlStatus.MODE_HOVER, autopilot_mode="GUIDED",
    ), stick_available=True)
    publisher = Mock()
    publisher.get_subscription_count.return_value = 1
    transport = ctrl._command_transport(replace(ports, stick_publisher=publisher, stick_type=StickIntent))
    axes = (.25, -.5, .75, -.125)

    def sample(age):
        client.send_stick(axes, start=True, sampled_at=time.monotonic() - age, **_CONFIRM)
        server._drain()
        raw = link._dispatch(server.mission, server.queue.popleft(), server.channel)
        transport.send_one()
        return raw

    stale = sample(1.)
    assert "过期" in ctrl.wait_for_result(stale, 0).message
    publisher.publish.assert_not_called()
    ticket = sample(0.)
    publisher.publish.assert_called_once()
    message = publisher.publish.call_args.args[0]
    assert (message.sequence, message.source_id, message.lease_generation) == (ticket, ctrl.source_id, 45)
    assert message.start and (message.forward, message.left, message.up, message.yaw_left) == axes
    publisher.get_subscription_count.return_value = 0
    assert not ctrl.wait_for_result(sample(0.), 0).success
    publisher.publish.assert_called_once()


@pytest.mark.integration
def test_only_current_authority_can_preempt_the_controller_queue(dispatch):
    client, server, ports = dispatch
    ctrl = server.ctrl
    takeoff = ctrl.request_takeoff(1.25)
    land = ctrl.request_land()
    velocity = ctrl.adjust_velocity(.1, 0., 0., 0.)
    ctrl._session._generation += 1  # Same domain, a new connection. The station still holds the old generation.
    client.request_hover()
    server._drain()
    assert not server.queue and not ctrl.results_after(0)
    transport = ctrl._command_transport(ports)
    transport.send_one()
    assert "切换" in ctrl.wait_for_result(takeoff, 0).message
    ports.flight.client.call_async.assert_not_called()
    server._display()
    client._accept(packets.receive(client.channel))
    current_land = ctrl.request_land()
    route = ctrl.request_waypoints([(1., 0., 1.25, 0.)])
    client.request_hover()
    server._drain()
    for ticket in (velocity, route):
        assert "接管" in ctrl.wait_for_result(ticket, 0).message
    hover = link._dispatch(server.mission, server.queue.popleft(), server.channel)
    for _ in range(3):
        transport.send_one()
    assert "切换" in ctrl.wait_for_result(land, 0).message
    assert [call.args[0].sequence for call in ports.flight.client.call_async.call_args_list] == [current_land, hover]


@pytest.mark.parametrize("takeover", ["hover", "land", "motion"])
def test_takeover_between_pop_and_controller_enqueue(pair, takeover):
    client, server = pair
    client.adjust_velocity(.1, 0., 0., 0.)
    server._drain()
    server.active = server.queue.popleft()
    if takeover == "motion":
        # Two consecutive deltas are additive, so neither of them can replace the other.
        client.adjust_velocity(.2, 0., 0., 0.)
        link._dispatch(server.mission, server.active, server.channel)
        server.ctrl.adjust_velocity.assert_called_once()
    else:
        getattr(client, f"request_{takeover}")()
        with pytest.raises(ValueError, match="接管"):
            link._dispatch(server.mission, server.active, server.channel)
        server.ctrl.adjust_velocity.assert_not_called()
    assert [request["op"] for request in server.queue] == [takeover]


def test_queued_takeoff_followed_by_stop_is_cancelled_and_settled(pair):
    client, server = pair
    ticket = client.request_takeoff(1, *_PROFILE)
    assert client.cleanup().success and client.cleanup().success
    assert _finish(server)[0] == "cancelled"
    server.ctrl.request_takeoff.assert_not_called()
    server.mission._gate.assert_not_called()
    client._accept(packets.receive(client.channel))
    result = client.wait_for_result(ticket, 0)
    assert not result.success and "未发送" in result.message
    assert not client._pending and packets.receive(client.channel) is None


def test_owner_vanishes_with_queued_request(pair):
    client, server = pair
    client.request_takeoff(1, *_PROFILE)
    client.channel.close()
    with pytest.raises(ConnectionError, match="断开"):
        _finish(server)
    server.ctrl.request_takeoff.assert_not_called()


def test_full_writer_still_cancels_with_half_close(pair):
    client, server = pair
    client.channel.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2048)
    with pytest.raises(ValueError, match="未送达"):
        for _ in range(100):
            client.request_takeoff(1, *_PROFILE)
    assert client.number and client.cleanup().success
    assert _finish(server)[0] == "cancelled"
    server.ctrl.request_takeoff.assert_not_called()
    while (row := packets.receive(client.channel)) is not None:
        client._accept(row)
    assert not client._pending
    assert all(not result.success for result in client.results_after(0))


def test_stop_drains_the_takeoff_terminal_generated_by_protective_land(pair):
    client, server = pair
    ticket = client.request_takeoff(1.2, *_PROFILE, **_CONFIRM)
    server.tickets[67] = packets.receive(server.channel)
    client.channel.shutdown(socket.SHUT_WR)
    server.mission._landed.return_value = False
    progress = CommandResult(1, 67, "takeoff", True, "起飞中", final=False,
                             source_id=client.source_id, lease_generation=45)
    final = replace(progress, sequence=2, final=True, success=False, message="已被降落覆盖")
    server.ctrl.results_after.side_effect = lambda seq: (
        [progress] if not seq else [final] if server.mission.settle_flight.called else []
    )
    assert server.stop()[0] == "cancelled"
    assert not server.tickets
    for _ in range(2):
        client._accept(packets.receive(client.channel))
    assert client.wait_for_result(ticket, 0) == replace(final, ticket=ticket)
    assert not client._pending


def test_close_clears_pending_without_claiming_a_flight_outcome(pair):
    client, server = pair
    ticket = client.request_land()
    server.tickets[67] = packets.receive(server.channel)
    assert server.stop()[0] == "cancelled"
    status = Mock()
    client._settle_unknown(status)
    assert not client._pending and client.wait_for_result(ticket, 0) is None
    assert "结果未知" in client.wait_for_result(ticket, 0, require_final=False).message
    assert "结果未知" in status.call_args.args[-1]


def test_explicit_stop_while_mission_is_starting(pair):
    client, server = pair
    client._received_at = None

    def waiting():
        client.cleanup()
        server.mission.poll_control()
        pytest.fail("Explicit stop missed in Mission.wait")

    server.mission.start.side_effect = waiting
    assert _finish(server)[0] == "cancelled"
    client.worker.stdin.close.assert_not_called()


@pytest.mark.parametrize("action", ["stop", "hover"])
def test_slow_gate_pumps_display_and_allows_takeover_or_stop(pair, action):
    client, server = pair
    takeoff = client.request_takeoff(1, *_PROFILE)
    ctrl = server.ctrl
    receipts = CommandResults(EventLog())
    ctrl.results_after.side_effect = receipts.results_after

    def waiting():
        client._accept(packets.receive(client.channel))
        if action == "hover":
            client.request_hover(**_CONFIRM)
        else:
            client.cleanup()
        server.mission.poll_control()
        pytest.fail("Operator takeover did not preempt preflight")

    def hover(**kwargs):
        assert kwargs == _CONFIRM
        receipts.record(22, "hover", True, "已悬停", source_id=client.source_id, lease_generation=45)
        client.cleanup()
        return 22

    ctrl.request_hover.side_effect = hover
    server.mission._gate.side_effect = waiting
    assert _finish(server)[0] == ("cancelled" if action == "stop" else "complete")
    while (row := packets.receive(client.channel)) is not None:
        client._accept(row)
    assert not client.wait_for_result(takeoff, 0).success
    ctrl.request_takeoff.assert_not_called()
    assert ctrl.request_hover.call_count == int(action == "hover")
    if action == "hover":
        assert client.wait_for_result(takeoff + 1, 0).success
    assert not client._pending


@pytest.mark.parametrize("change", ["matching", "other_command", "lost_grant", "stop"])
def test_waypoints_after_hover_require_its_status_before_tag_checks(pair, monkeypatch, change):
    """A reliable hover result may arrive one status frame before the confirmed takeover."""
    client, server = pair
    ctrl = server.ctrl
    ctrl.snapshot.return_value = replace(
        ctrl.snapshot(), armed=True, active_mode=FlightMode.KEYBOARD,
        active_command_source_id=client.source_id, active_command_lease_generation=45, active_command_sequence=21,
    )
    hover = client.request_hover(**_CONFIRM)
    server.tickets[22] = packets.receive(server.channel)
    ctrl.results_after.return_value = [
        CommandResult(1, 22, "hover", True, "悬停已接管", source_id=client.source_id, lease_generation=45)
    ]
    server._receipts()
    server._flush()
    client._accept(packets.receive(client.channel))
    assert client.wait_for_result(hover, 0).success
    ctrl.results_after.return_value = []
    client.request_waypoints((Waypoint(1, 0, 1, 0),), *_PROFILE, **_CONFIRM)
    confirmed = replace(ctrl.snapshot(), active_mode=FlightMode.HOVER, active_command_sequence=22)

    def next_status(predicate, _timeout, _label):
        assert not predicate()
        if change == "stop":
            client.cleanup()
            server.mission.poll_control()
            pytest.fail("STOP did not interrupt the status wait")
        ctrl.snapshot.return_value = replace(confirmed, lease_generation=46) if change == "lost_grant" else confirmed
        server.mission.poll_control()
        assert predicate()

    def check_sockets(*_args):
        # Without synchronization this is when the hover first becomes visible.
        ctrl.snapshot.return_value = (
            replace(confirmed, active_command_sequence=23) if change == "other_command" else confirmed
        )

    monkeypatch.setattr(link, "verify_sockets", check_sockets)
    server.mission.wait.side_effect = next_status
    ctrl.request_waypoints.return_value = 24
    server.mission.stack.check.side_effect = [None, link._Stop]
    with pytest.raises(link._Stop):
        server.run()
    assert ctrl.request_waypoints.call_count == int(change == "matching")
    server.mission.wait.assert_called_once()
    if change == "matching":
        server._display()
        while client.snapshot().active_mode != FlightMode.HOVER:
            client._accept(packets.receive(client.channel))
        assert client.snapshot().active_command_sequence == hover
        ctrl.connection_generation += 1
        server._display()
        client._accept(packets.receive(client.channel))
        assert client.snapshot().active_command_sequence == 0


def test_same_number_late_receipts_do_not_cross_owner_or_grant(pair):
    client, server = pair
    ticket = client.request_land()
    server.tickets[123] = packets.receive(server.channel)
    source = client.source_id
    final = CommandResult(4, 123, "land", True, "落地", source_id=source, lease_generation=45)
    server.ctrl.results_after.return_value = [
        replace(final, sequence=1, source_id="old"), replace(final, sequence=2, lease_generation=44),
        replace(final, sequence=3, source_id="", lease_generation=0), final,
    ]
    for owner, grant in (("old", 45), (source, 44), (source, 45)):
        snapshot = replace(server.ctrl.snapshot(), active_command_sequence=123, active_command_source_id=owner,
                           active_command_lease_generation=grant)
        mapped = link._display_snapshot(snapshot, {(source, 45, 123): ticket})["active_command_sequence"]
        assert mapped == (ticket if owner == source and grant == 45 else 0)
    server._receipts()
    server._flush()
    assert len(server.outcomes) == server.mission.sorties == 1
    assert server.outcomes[0]["ticket"] == 123 and server.outcomes[0]["number"] == ticket
    row = packets.receive(client.channel)
    with pytest.raises(ValueError, match="会话不一致"):
        client._accept(dict(row, session="old"))
    client._accept(dict(row, result=dict(row["result"], lease_generation=44)))
    assert not client.results_after(0)
    client._accept(row)
    assert client.results_after(0)[0] == replace(final, sequence=1, ticket=ticket)


def test_reconcile_both_receipt_windows_without_inventing_a_final(pair):
    client, server = pair
    ticket = client.request_land()
    server.tickets[321] = packets.receive(server.channel)
    server.tickets[322] = {"op": "waypoints", "number": 2, "lease_generation": 45}
    controller = CommandResults(EventLog())
    controller.record(321, "land", True, "落地", source_id=client.source_id, lease_generation=45)
    for index in range(RESULT_WINDOW):
        controller.record(index + 400, "motion", True, "模拟后续结果")
    server.ctrl.results_after.side_effect = controller.results_after
    server.ctrl.wait_for_result.side_effect = controller.wait_for_result
    server._receipts()
    server._flush()
    client._accept(packets.receive(client.channel))
    assert tuple(server.tickets) == (322,)
    assert not client.wait_for_result(2, 0)
    for index in range(RESULT_WINDOW):
        client._results.record(index + 10, "motion", True, "模拟后续结果")
    gap, results = reconcile_gap(0, client.results_after(0), (ticket, 2), client.wait_for_result)
    assert list(gap) == [1] and results[0].ticket == ticket and results[0].success
    assert all(result.ticket != 2 for result in results)


@pytest.mark.parametrize("operation", ["hover", "stop"])
def test_revoked_burst_keeps_every_pending_final_until_both_readers_advance(pair, operation):
    """A real ROS command queue can cancel more than one history window in a single poll."""
    client, original = pair
    ctrl = GroundStationRosController(source_id=client.source_id)
    server = link._Link(Mock(ctrl=ctrl, sorties=0), original.channel, client.id)
    count = RESULT_WINDOW + 1
    if operation == "stop":
        # A successful LAND and a later cancelled retry must keep separate identities.
        for _ in range(2):
            raw = ctrl.request_land()
            server.tickets[raw] = {"op": "land", "number": raw, "lease_generation": 45}
            client._pending[raw] = "land", 45
        sent = server.guard.take()
        server.guard.deliver(sent, lambda: ctrl._command_results.record(
            sent.ticket, "land", True, "落地", source_id=ctrl.source_id, lease_generation=45,
        ))
    for _ in range(count - len(server.tickets)):
        raw = ctrl.adjust_velocity(.1, 0, 0, 0)
        server.tickets[raw] = {"op": "motion", "number": raw, "lease_generation": 45}
        client._pending[raw] = "motion", 45
    if operation == "stop":
        server.guard.revoke()
    else:
        server._preempt(operation)
    server._receipts()
    assert not server.tickets and len(server.replies) == count
    for _ in range(count):
        server._flush()
        client._accept(packets.receive(client.channel))
    assert not client._pending
    tickets = tuple(range(1, count + 1))
    gap, results = reconcile_gap(0, client.results_after(0), tickets, client.wait_for_result)
    assert list(gap) == [1] and tuple(r.ticket for r in results) == tickets
    assert [r.ticket for r in results if r.success] == ([1] if operation == "stop" else [])
    assert all(r.final for r in results)
    assert server.mission.sorties == int(operation == "stop")
    # Acknowledged overflow must not grow into a second history.
    assert not ctrl.results_after(server.cursor) and not ctrl.wait_for_result(1, 0)
    assert not client.results_after(results[-1].sequence) and not client.wait_for_result(1, 0)


def test_seqpacket_limits_and_output_backpressure(pair, monkeypatch):
    client, server = pair
    client.channel.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
    with pytest.raises(ValueError, match="超过上限"):
        client._send("waypoints", points=["中" * 8192])
    assert not client.number and not client._pending
    with monkeypatch.context() as patch:
        patch.setattr(packets, "MAX_PACKET", 64)
        client.channel.send(b" " * 96 + b"{}")
        with pytest.raises(ValueError, match="接收上限"):
            packets.receive(server.channel)
    server.channel.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
    for index in range(64):
        server._reply({"ticket": index, "message": "测试" * 600})
    server._flush()
    assert server.replies
    for index in range(64):
        assert packets.receive(client.channel)["result"]["ticket"] == index
        server._flush()
    assert not server.replies
