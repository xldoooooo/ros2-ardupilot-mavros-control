"""Real waypoint triggers over the private station channel, without starting a ROS graph."""

import socket
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from ground_station_core.models import CommandResult, VehicleSnapshot
from ground_station_core.upstream.models import SimulationCapture
from ground_station_core.upstream.sequence import ExecutionPlan
from ground_station_core.waypoint_io import Waypoint
from visual_simulation.session import Session
from visual_simulation.sitl import station_link as link
from visual_simulation.sitl import station_packets as packets

_POINTS = (
    Waypoint(0, 0, 1.25, 0),
    Waypoint(.5, 0, 1.25, 0, is_calibration=True),
    Waypoint(1, 0, 1.25, 0, is_inspection=True, is_calibration=True, calibration_tag_id=2),
    Waypoint(0, 0, 1.25, 0, is_inspection=True),
)
_PHOTOS = ("plain", "", "photo-A", "photo-B")
_INDEXES = (1, 0, 2, 97)


@pytest.fixture
def pair(tmp_path):
    """A no-image station with real private sockets and a stub controller."""
    client = Session(tmp_path, experiment={"video": {"backend": "none"}, "timed_calibration": True})
    client.id, client.worker = "station", Mock()
    mission = Mock(options=client.options)
    mission.rec.manifest = {"scene": client.scene, "preflight": {"simulation_calibration": True}}
    mission.rec.seconds.side_effect = lambda ns=None: ns / 1e9 if ns else 0.
    mission.node.feed.rig = mission.node.feed.last = None
    mission.node.feed.error = mission.rec.timeline_error = mission.telemetry.error = None
    mission.ctrl.source_id = client.source_id
    snapshot = VehicleSnapshot(
        connected=True, armed=True, onboard_available=True, control_authority=True, lease_active=True,
        lease_owner=client.source_id, lease_client_instance=17, lease_generation=45,
        waypoint_configuration_locked=True, flight_strategy=link.Strategy.STRAIGHT,
        locked_reference_generator=link.Generator.TRAPEZOIDAL_PROFILE,
        locked_tracking_controller=link.Tracker.TRAJECTORY_PD_DOB,
    )
    mission.ctrl.command_context.return_value = snapshot, 17, 3, 45
    mission.ctrl.snapshot.return_value = snapshot
    mission.ctrl.results_after.return_value = mission.ctrl.preview_samples.return_value = []
    local, worker = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with local, worker:
        local.settimeout(2)
        client.channel = local
        server = link._Link(mission, worker, client.id)
        server._display()
        client._accept(packets.receive(local))
        yield client, server


def _event(raw, index, sequence, **extra):
    row = {"source_id": Session.source_id, "mission_sequence": raw, "lease_generation": 45,
           "waypoint_index": index, "photo_no": _PHOTOS[index - 1], "kind": 2, "sequence": sequence}
    return {**row, **extra}


def _submit(client, server, raw, photos=_PHOTOS):
    ticket = client.request_waypoints(_POINTS, 0, 2, 1, photos, point_indexes=_INDEXES, command_id=str(raw))
    request = packets.receive(server.channel)
    server.tickets[raw] = request
    server._bind_capture(raw, request, link.CaptureRoute(_POINTS, photos, _INDEXES))
    server._flush()
    client._accept(packets.receive(client.channel))
    return ticket


def test_preflight_uses_actual_packet_limit_without_consuming_a_ticket(pair):
    client, server = pair
    plan = ExecutionPlan(waypoints=_POINTS, point_indexes=_INDEXES, photo_nos=_PHOTOS)
    number = client.number
    client.validate_inspection(plan)
    oversized = replace(plan, photo_nos=(*_PHOTOS[:3], "X" * 300_000))
    with pytest.raises(ValueError, match="数据包过大"):
        client.validate_inspection(oversized)
    assert client.number == number and not client._pending
    with pytest.raises(BlockingIOError):
        server.channel.recv(1, socket.MSG_DONTWAIT)


def test_manual_and_upstream_capture_kinds_preserve_late_results(pair):
    client, server = pair
    first = _submit(client, server, raw=22)
    server.ctrl.results_after.return_value = [
        CommandResult(1, 22, "waypoints", True, "完成", source_id=client.source_id, lease_generation=45),
    ]
    server._receipts()
    server._flush()
    client._accept(packets.receive(client.channel))
    assert client.wait_for_result(first, 0).success
    second = _submit(client, server, raw=25, photos=())
    for event in (_event(25, 3, 8, photo_no=""), _event(25, 3, 8, kind=1, photo_no=""), _event(22, 4, 7)):
        server.mission.node.station_capture((501, 600, event))
    server._captures()
    assert len(server.replies) == 2
    server._flush()
    for _ in range(2):
        client._accept(packets.receive(client.channel))
    assert client.take_captures() == (
        SimulationCapture(client.id, second, 25, client.source_id, 45, 3, "", 1, 8),
        SimulationCapture(client.id, first, 22, client.source_id, 45, 4, "photo-B", 2, 7),
    )
    assert not client.take_captures()


def test_local_03_has_explicit_blank_photo_numbers_and_cannot_be_rebound(pair):
    client, server = pair
    ticket = _submit(client, server, raw=36, photos=("",) * len(_POINTS))
    duplicate = {"ticket": ticket, "mission_sequence": 37, "source_id": client.source_id, "lease_generation": 45}
    client._accept({"session": client.id, "capture_task": duplicate})
    server.mission.node.station_capture((501, 600, _event(36, 3, 8, photo_no="")))
    server._captures()
    server._flush()
    client._accept(packets.receive(client.channel))
    event, = client.take_captures()
    assert (event.mission_sequence, event.kind, event.photo_no) == (36, 2, "")


def test_trigger_requires_exact_identity_and_a_unique_inspection_row_on_both_sides(pair):
    client, server = pair
    ticket = _submit(client, server, 51)
    valid = _event(51, 3, 5)
    invalid = [
        _event(51, 1, 1), _event(51, 2, 2), dict(valid, sequence=0), dict(valid, waypoint_index=0),
        dict(valid, lease_generation=44), dict(valid, mission_sequence=50), dict(valid, kind=1),
        dict(valid, source_id="old"), dict(valid, photo_no="photo-B"),
    ]
    for row in (*invalid, valid, valid, _event(51, 3, 6), _event(51, 4, 5), _event(51, 4, 7)):
        server.mission.node.station_capture((501, 600, row))
    server._captures()
    assert len(server.replies) == 2
    server._flush()
    first = packets.receive(client.channel)
    for row in invalid:
        client._accept(dict(first, capture=dict(row, session_id=client.id, ticket=ticket)))
    client._accept(dict(first, point_no=97))
    client._accept(dict(first, capture=dict(first["capture"], session_id="old")))
    client._accept(dict(first, capture=dict(first["capture"], ticket=ticket + 1)))
    assert not client.take_captures()
    client._accept(first)
    client._accept(first)
    client._accept(packets.receive(client.channel))
    assert [event.sequence for event in client.take_captures()] == [5, 7]
    assert not client._capture_routes and not server.capture_routes


def test_incomplete_mapping_or_network_context_is_rejected_before_sending(pair):
    client, _ = pair
    with pytest.raises(ValueError, match="点号"):
        client.request_waypoints(_POINTS, 0, 2, 1, _PHOTOS, point_indexes=(1, 2))
    with pytest.raises(ValueError, match="photoNo"):
        client.request_waypoints(_POINTS, 0, 2, 1, ("missing",))
    with pytest.raises(TypeError):
        client.request_waypoints(_POINTS, 0, 2, 1, _PHOTOS, station_url="ws://127.0.0.1")
    assert not client.number


@pytest.mark.integration
def test_station_alone_subscribes_to_reliable_video_capture(monkeypatch):
    from rclpy.qos import ReliabilityPolicy

    from guided_interfaces.msg import VideoCapture
    from visual_simulation.sitl import observer

    monkeypatch.setattr(observer.Node, "__init__", lambda *_: None)
    monkeypatch.setattr(observer, "Feed", Mock())
    subscribe = Mock()
    monkeypatch.setattr(observer.Observer, "create_subscription", subscribe)
    for driver in ("ground_station", "v5", None):
        subscribe.reset_mock()
        observer.Observer(SimpleNamespace(manifest={
            "scene": {"waypoints": []}, "driver": driver,
            "experiment": {"tag_search": False, "native_planner": False, "correction": "off", "strategy": "straight"},
        }))
        matches = [call.args for call in subscribe.call_args_list if call.args[1] == "/video_service/capture"]
        if driver:
            assert len(matches) == 1 and matches[0][0] is VideoCapture
            assert matches[0][3].reliability == ReliabilityPolicy.RELIABLE
        else:
            assert not matches


@pytest.mark.integration
def test_early_onboard_arrival_uses_frozen_metadata_even_before_first_receipt(pair, monkeypatch):
    from guided_interfaces.msg import VideoCapture
    from visual_simulation.sitl.observer import Observer

    client, server = pair
    monkeypatch.setattr(link, "verify_sockets", lambda *_: None)
    monkeypatch.setattr(link._Link, "_reject", lambda _self, _request, reason: pytest.fail(reason))
    mission = server.mission
    photos, indexes = list(_PHOTOS), list(_INDEXES)
    ticket = client.request_waypoints(_POINTS, 0, 2, 1, photos, point_indexes=indexes,
                                      command_id="03-id", staged_command_id="02-id", profile_version="mixed-v1")
    photos.clear()
    indexes.clear()

    def enqueue(*_args, **_kwargs):
        msg = VideoCapture(**_event(63, 3, 9))
        msg.header.stamp.sec, msg.header.stamp.nanosec = 10, 123
        Observer._station_capture(mission.node, msg)
        client.cleanup()
        return 63

    mission.ctrl.request_waypoints.side_effect = enqueue
    with server.channel:
        assert link.serve(mission, server.channel, server.session)[0] == "cancelled"
    while (packet := packets.receive(client.channel)) is not None:
        client._accept(packet)
    event, = client.take_captures()
    assert event.ticket == ticket and event.mission_sequence == 63 and event.waypoint_index == 3
    assert event.kind == VideoCapture.KIND_UPSTREAM_WAYPOINT and event.photo_no == "photo-A"
    request, = [c.kwargs for c in mission.rec.event.call_args_list if c.args[:2] == ("request", "waypoints")]
    assert request == {
        "ticket": 63, "number": ticket, "source_id": client.source_id, "lease_generation": 45,
        "profile": [0, 2, 1, 0], "point_indexes": list(_INDEXES), "photo_nos": list(_PHOTOS),
        "command_id": "03-id", "staged_command_id": "02-id", "profile_version": "mixed-v1",
    }
    logged, = [call.kwargs for call in mission.rec.event.call_args_list if call.args[0] == "gimbal_capture"]
    assert logged["stamp_ns"] == 10_000_000_123 and logged["t"] == pytest.approx(10.000000123)
    assert logged["point_no"] == 2 and logged["profile_version"] == "mixed-v1"
    assert (logged["command_id"], logged["staged_command_id"]) == ("03-id", "02-id")
    assert logged["session_id"] == client.id and logged["sequence"] == 9 and logged["lease_generation"] == 45
