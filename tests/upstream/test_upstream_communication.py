"""上位机映射、状态投影和独立 WebSocket 会话的回归测试。"""

from __future__ import annotations

import asyncio
import json
import math
import time
from dataclasses import replace
from types import SimpleNamespace
from uuid import UUID

import pytest

from ground_station_core.command_results import CommandResults
from ground_station_core.event_log import EventLog
from ground_station_core.models import (
    CommandRequest,
    CommandResult,
    FlightMode,
    VideoCaptureEvent,
    VideoServiceSnapshot,
    VehicleSnapshot,
)
from ground_station_core.upstream.mapping import (
    UpstreamProtocolError,
    parse_command,
)
from ground_station_core.upstream.models import UpstreamStandbyPolicy
from ground_station_core.upstream import protocol
from ground_station_core.upstream.protocol import (
    command_ack,
    command_topic,
    json_examples,
    make_status,
    status_topic,
)
from ground_station_core.upstream.service import UpstreamCommunicationService
from ground_station_core.upstream.status_projector import (
    UpstreamStatusProjector,
)


def _task_payload(client_no: str = "UAV01001") -> dict[str, object]:
    """返回覆盖角度转换与暂忽略相机字段的两点任务。"""
    return {
        "clientNo": client_no,
        "commandNo": "02",
        "taskPoints": [
            {
                "index": 10,
                "x": 1.0,
                "y": -2.0,
                "z": 1.2,
                "forwardAngle": 270.0,
                "cameraAngle": 1495,
                "photoNo": 3,
            },
            {
                "index": 20,
                "x": 3.0,
                "y": 4.0,
                "z": 2.5,
                "forwardAngle": 45.0,
                "cameraAngle": 1200,
                "photoNo": 4,
            },
        ],
    }


def _telemetry_snapshot() -> VehicleSnapshot:
    """返回已连接且遥测有效的仿真权威快照。"""
    return VehicleSnapshot(
        onboard_available=True,
        connected=True,
        armed=True,
        x=1.2345,
        y=-2.3456,
        z=3.4567,
        battery_valid=True,
        battery_voltage=21.9,
        battery_percentage=0.19,
        local_position_valid=True,
        active_mode=FlightMode.HOVER,
    )


def test_command_mapping_converts_yaw_and_covers_added_interfaces() -> None:
    """02 保留点号并做角度到弧度转换，01/06 使用同一业务格式。"""
    command = parse_command(_task_payload(), "UAV01001")
    assert command.command_no == "02"
    assert command.command_id == ""
    assert command.flight_type == 0
    assert command.timestamp_ms is None
    assert command.point_indexes == (10, 20)
    assert command.photo_nos == ("3", "4")
    assert command.ignored_camera_fields
    assert all(point.is_inspection and not point.is_calibration for point in command.waypoints)
    assert command.waypoints[0][:3] == (1.0, -2.0, 1.2)
    assert math.isclose(command.waypoints[0][3], -math.pi / 2.0)
    assert math.isclose(command.waypoints[1][3], math.pi / 4.0)

    assert (
        parse_command(
            {"clientNo": "UAV01001", "commandNo": "01"}, "UAV01001"
        ).action.value
        == "takeoff"
    )
    assert (
        parse_command(
            {"clientNo": "UAV01001", "commandNo": "06"}, "UAV01001"
        ).action.value
        == "land"
    )
    assert (
        parse_command(
            {"clientNo": "UAV01001", "commandNo": "05"}, "UAV01001"
        ).action.value
        == "emergency_land"
    )
    assert command_topic("UAV01001") == "drone/UAV01001/command"
    assert status_topic("UAV01001") == "drone/UAV01001/status"


def test_command_mapping_preserves_duplicate_negative_photo_numbers() -> None:
    """photoNo 只作为文件标识传递，不校正重复、负数或先后关系。"""
    payload = _task_payload()
    payload["taskPoints"][0]["photoNo"] = -7  # type: ignore[index]
    payload["taskPoints"][1]["photoNo"] = -7  # type: ignore[index]

    command = parse_command(payload, "UAV01001")

    assert command.photo_nos == ("-7", "-7")


@pytest.mark.parametrize(
    ("mutation", "message"),
    (
        (lambda value: value.update(clientNo="UAV99999"), "编号不一致"),
        (lambda value: value.update(commandNo=["02"]), "不支持的 commandNo"),
        (
            lambda value: value["taskPoints"][0].update(z=0.05),  # type: ignore[index]
            "[0.1, 50]",
        ),
        (
            lambda value: value["taskPoints"][0].update(x=float("nan")),  # type: ignore[index]
            "有限数值",
        ),
        (
            lambda value: value["taskPoints"][1].update(index=10),  # type: ignore[index]
            "重复",
        ),
    ),
)
def test_command_mapping_rejects_unsafe_or_ambiguous_values(
    mutation, message: str
) -> None:
    """协议边界错误在进入 Qt/ROS 前被完整拒绝。"""
    payload = _task_payload()
    mutation(payload)
    with pytest.raises(UpstreamProtocolError, match=message):
        parse_command(payload, "UAV01001")


@pytest.mark.parametrize(
    ("flight_type", "timestamp_ms"), ((0, 0), (1, 1), (1, 4_102_444_800_000))
)
def test_command_mapping_v22_metadata(flight_type: int, timestamp_ms: int) -> None:
    """保留标准 UUID 原值与毫秒时间戳，不拒绝旧时间或未来时间。"""
    payload = _task_payload()
    command_id = "550E8400-E29B-41D4-A716-446655440000"
    payload.update(id=command_id, type=flight_type, timestamp=timestamp_ms)
    command = parse_command(payload, "UAV01001")
    assert command.command_id == command_id
    assert command.flight_type == flight_type
    assert command.timestamp_ms == timestamp_ms
    assert command.raw_payload == payload
    payload["id"] = "changed"
    assert command.raw_payload["id"] == command_id


@pytest.mark.parametrize(
    ("field", "value"),
    (
        ("id", None),
        ("id", 123),
        ("id", ""),
        ("id", "not-a-uuid"),
        ("id", "550e8400e29b41d4a716446655440000"),
        ("id", "{550e8400-e29b-41d4-a716-446655440000}"),
        ("id", "urn:uuid:550e8400-e29b-41d4-a716-446655440000"),
        ("type", None),
        ("type", True),
        ("type", 1.0),
        ("type", "1"),
        ("type", -1),
        ("type", 2),
        ("timestamp", None),
        ("timestamp", False),
        ("timestamp", -1),
        ("timestamp", 1.5),
        ("timestamp", "1793350657000"),
    ),
)
def test_command_mapping_rejects_invalid_v22_metadata(field: str, value) -> None:
    """显式提供的 UUID、飞行类型和时间戳不接受错误格式或隐式转换。"""
    payload = {"clientNo": "UAV01001", "commandNo": "03", field: value}
    with pytest.raises(UpstreamProtocolError, match=field):
        parse_command(payload, "UAV01001")


@pytest.mark.parametrize("flight_type", (0, 1))
def test_protocol_v22_ack_and_status_metadata(monkeypatch, flight_type: int) -> None:
    """确认与状态保留原编号、UUID 和飞行类型，统一使用整数 Unix 毫秒。"""
    monkeypatch.setattr(protocol, "time_ns", lambda: 1_793_350_657_987_654_321)
    command_id = "550E8400-E29B-41D4-A716-446655440000"
    metadata = {"command_id": command_id, "flight_type": flight_type}
    expected = {
        "clientNo": "UAV01001", "id": command_id,
        "type": flight_type, "timestamp": 1_793_350_657_987,
    }
    ack = command_ack("UAV01001", "03", **metadata)
    assert ack == {**expected, "commandNo": "03"}
    data = {"videoPath": "/video.mp4", "details": {"points": [1]}}
    status = make_status("UAV01001", "08", data, **metadata)
    assert status == {**expected, "uavStatus": "08", "data": data}
    assert type(status["timestamp"]) is int
    assert type(status["type"]) is int
    assert type(ack["timestamp"]) is int
    assert type(ack["type"]) is int
    data["details"]["points"].append(2)
    assert status["data"]["details"]["points"] == [1]

    # 旧调用无需补参；未关联命令时不伪造 UUID。
    assert command_ack("UAV01001", "02") == {
        "clientNo": "UAV01001", "commandNo": "02",
        "type": 0, "timestamp": 1_793_350_657_987,
    }
    assert make_status("UAV01001", "01") == {
        "clientNo": "UAV01001", "uavStatus": "01",
        "type": 0, "timestamp": 1_793_350_657_987,
    }


def test_protocol_v22_examples_keep_command_ids_and_power_units() -> None:
    """示例均使用 V2.2 元数据，08/09 关联 03，实机电压与仿真百分比不变。"""
    before_ms = time.time_ns() // 1_000_000
    examples = json_examples("UAV01001")
    after_ms = time.time_ns() // 1_000_000
    commands = {}
    statuses = {}
    for _title, envelope in examples:
        if envelope["type"] == "SUBSCRIBE":
            assert envelope == {
                "type": "SUBSCRIBE", "topic": command_topic("UAV01001")
            }
            continue
        payload = envelope["data"]
        assert str(UUID(payload["id"])) == payload["id"].lower()
        assert type(payload["type"]) is int and payload["type"] in (0, 1)
        assert type(payload["timestamp"]) is int
        assert before_ms <= payload["timestamp"] <= after_ms
        if envelope["type"] == "BROADCAST":
            command = parse_command(payload, "UAV01001")
            commands[command.command_no] = command
            assert envelope["topic"] == command_topic("UAV01001")
        else:
            assert envelope["type"] == "PUBLISH"
            assert envelope["topic"] == status_topic("UAV01001")
            if "commandNo" in payload:
                assert payload["id"] == commands[payload["commandNo"]].command_id
            else:
                statuses[(payload["uavStatus"], payload["type"])] = payload
    assert set(commands) == {"01", "02", "03", "05", "06", "07"}
    assert len({command.command_id for command in commands.values()}) == len(commands)
    for status, command_no in (
        ("02", "02"), ("03", "03"), ("05", "05"),
        ("07", "07"), ("08", "03"), ("09", "03"),
    ):
        assert statuses[(status, 0)]["id"] == commands[command_no].command_id
    assert statuses[("0A", 0)]["data"] == {"uavPower": 22.8}
    assert statuses[("0A", 1)]["data"] == {"uavPower": 55.6}


def test_status_projector_matches_gui_progress_and_telemetry_rules() -> None:
    """03/09/08 与已完成格数一致，仿真遥测1Hz且不触发低电量返航。"""
    sent: list[dict[str, object]] = []
    events = EventLog()
    projector = UpstreamStatusProjector(
        lambda: "UAV01001", lambda payload: not sent.append(dict(payload)), events
    )
    snapshot = _telemetry_snapshot()

    assert not projector.observe_vehicle(snapshot, "simulation", now=10.0)
    projector.observe_vehicle(snapshot, "simulation", now=10.5)
    statuses = [payload["uavStatus"] for payload in sent]
    assert statuses == ["0A", "0B"]
    assert sent[0]["data"] == {"uavPower": 19.0}
    assert sent[1]["data"] == {"X": 1.234, "Y": -2.346, "Z": 3.457}

    assert not projector.observe_vehicle(snapshot, "simulation", now=11.1)
    assert [payload["uavStatus"] for payload in sent].count("0C") == 0
    assert [payload["uavStatus"] for payload in sent].count("0A") == 2
    assert [payload["uavStatus"] for payload in sent].count("0B") == 2

    projector.begin_mission(7, "inspection", (10, 20))
    flying_to_first = replace(
        snapshot,
        active_mode=FlightMode.WAYPOINT,
        active_command_sequence=7,
        waypoint_index=1,
        waypoint_count=2,
    )
    projector.observe_vehicle(flying_to_first, "simulation", now=11.2)
    assert [payload["uavStatus"] for payload in sent][-1] == "03"
    assert "09" not in [payload["uavStatus"] for payload in sent]

    flying_to_second = replace(flying_to_first, waypoint_index=2)
    projector.observe_vehicle(flying_to_second, "simulation", now=11.3)
    assert [payload["uavStatus"] for payload in sent][-1] == "03"
    projector.observe_ground_media((
        {"kind": "image", "variant": "experiment", "state": "ready",
         "mission_sequence": 7, "waypoint_index": 1, "photo_no": "3",
         "ftp_path": "/jpg/point-3.jpg",
         "metadata": {"source_id": "UAV01001", "sequence": 101}},
        {"kind": "image", "variant": "experiment", "state": "ready",
         "mission_sequence": 7, "waypoint_index": 2, "photo_no": "4",
         "ftp_path": "/jpg/point-4.jpg",
         "metadata": {"source_id": "UAV01001", "sequence": 102}},
        {"kind": "video", "variant": "rebuilt", "state": "ready",
         "mission_sequence": 7, "ftp_path": "/jpg/recording.mp4",
         "metadata": {"source_id": "UAV01001"}},
    ))
    projector.observe_video_capture(
        VideoCaptureEvent(
            1,
            "UAV01001",
            101,
            True,
            2,
            7,
            1,
            "3",
            "/home/share/jpg/point-3.jpg",
            "完成",
        )
    )
    first_point = sent[-1]
    assert first_point["uavStatus"] == "09"
    assert first_point["data"] == {
        "pointNo": "10",
        "pointName": "巡检点位 10",
        "pointPic": "/jpg/point-3.jpg",
    }

    projector.observe_result(
        CommandResult(1, 7, "waypoints", True, "航点任务完成", True)
    )
    projector.observe_video_capture(
        VideoCaptureEvent(
            2,
            "UAV01001",
            102,
            True,
            2,
            7,
            2,
            "4",
            "/home/share/jpg/point-4.jpg",
            "完成",
        )
    )
    projector.begin_landing(8)
    projector.observe_result(CommandResult(2, 8, "land", True, "降落完成", True))
    assert [payload["uavStatus"] for payload in sent][-2:] == ["07", "08"]
    projector.observe_video_status(
        VideoServiceSnapshot(
            service_available=True,
            interface_version="3.3",
            running=False,
            state="stopped",
            video_directory="/home/share",
            image_directory="/home/share/jpg",
            last_video_path="/home/share/recording.mp4",
            last_image_path="/home/share/jpg/point-4.jpg",
            age_seconds=0.0,
        )
    )
    mission_statuses = [payload["uavStatus"] for payload in sent]
    assert mission_statuses.count("09") == 2
    assert mission_statuses[-2:] == ["07", "08"]
    assert sent[-1]["data"] == {"videoPath": "/jpg/recording.mp4", "JPGPath": "/jpg/"}
    assert "01" not in [payload["uavStatus"] for payload in sent]


def test_status_projector_standby_hangar_blocking_and_return_completion_rules() -> None:
    """01 只在可起飞、入库且未锁定时发一次，返航绝不发 08。"""
    sent: list[dict[str, object]] = []
    policy = UpstreamStandbyPolicy(
        x_tolerance_meters=1.0,
        y_tolerance_meters=1.0,
        z_tolerance_meters=0.5,
        inspection_delay_seconds=60.0,
    )
    projector = UpstreamStatusProjector(
        lambda: "UAV01001",
        lambda payload: not sent.append(dict(payload)),
        EventLog(),
        policy,
    )
    ready = VehicleSnapshot(
        local_position_valid=True,
        x=0.99,
        y=-0.99,
        z=0.49,
    )

    projector.observe_vehicle(ready, "hardware", now=0.0, can_takeoff=True)
    projector.observe_vehicle(ready, "hardware", now=0.5, can_takeoff=True)
    assert [payload["uavStatus"] for payload in sent] == ["01"]

    # 武装后产生新待机边沿，但任务锁定期仍不可发送。
    projector.observe_vehicle(
        replace(ready, armed=True), "hardware", now=0.6, can_takeoff=False
    )
    projector.block_standby()
    projector.observe_vehicle(ready, "hardware", now=0.7, can_takeoff=True)
    assert [payload["uavStatus"] for payload in sent].count("01") == 1
    projector.release_standby()
    projector.observe_vehicle(ready, "hardware", now=0.8, can_takeoff=True)
    assert [payload["uavStatus"] for payload in sent].count("01") == 2

    outside = replace(ready, x=1.0)
    projector.observe_vehicle(
        replace(ready, armed=True), "hardware", now=0.9, can_takeoff=False
    )
    projector.observe_vehicle(outside, "hardware", now=1.0, can_takeoff=True)
    assert [payload["uavStatus"] for payload in sent].count("01") == 2

    projector.begin_mission(12, "return", (1,))
    returning = replace(
        ready,
        armed=True,
        active_mode=FlightMode.WAYPOINT,
        active_command_sequence=12,
        waypoint_index=1,
        waypoint_count=1,
    )
    projector.observe_vehicle(returning, "hardware", now=1.1)
    projector.observe_result(
        CommandResult(1, 12, "waypoints", True, "返航点完成", True)
    )
    statuses = [payload["uavStatus"] for payload in sent]
    assert statuses.count("05") == 1
    assert "08" not in statuses
    assert "09" not in statuses


def test_status_projector_never_reports_unfinalized_recording_as_video_path() -> None:
    """运行中的预留文件名不能冒充已封装录像，也不发送空路径08。"""
    sent: list[dict[str, object]] = []
    projector = UpstreamStatusProjector(
        lambda: "UAV01001",
        lambda payload: not sent.append(dict(payload)),
        EventLog(),
    )
    projector.begin_mission(21, "inspection", (5,))
    projector.observe_result(
        CommandResult(1, 21, "waypoints", True, "航点任务完成", True)
    )
    projector.observe_video_capture(
        VideoCaptureEvent(
            1,
            "UAV01001",
            1,
            True,
            2,
            21,
            1,
            "raw",
            "/home/share/jpg/point.jpg",
            "完成",
        )
    )
    projector.observe_video_status(
        VideoServiceSnapshot(
            service_available=True,
            interface_version="3.3",
            running=True,
            state="running",
            image_directory="/home/share/jpg",
            current_video_path="/home/share/not-finalized.mp4",
        )
    )
    projector.begin_landing(22)
    projector.observe_result(
        CommandResult(2, 22, "land", True, "降落完成", True)
    )

    assert not any(item["uavStatus"] == "08" for item in sent)


def test_status_projector_waits_when_video_is_unavailable() -> None:
    """地面媒体尚未就绪时，不发送生产环境无法下载的空路径08。"""
    sent: list[dict[str, object]] = []
    projector = UpstreamStatusProjector(
        lambda: "UAV01001",
        lambda payload: not sent.append(dict(payload)),
        EventLog(),
    )
    projector.begin_mission(31, "inspection", ())
    projector.observe_result(
        CommandResult(1, 31, "waypoints", True, "航点任务完成", True)
    )
    projector.begin_landing(32)
    projector.observe_result(
        CommandResult(2, 32, "land", True, "降落完成", True)
    )

    assert not any(item["uavStatus"] == "08" for item in sent)


def _land_progress(
    ticket: int, source: str = "station", message: str = "飞控已回读 LAND，等待落地和解除武装",
) -> CommandResult:
    """从实际可靠消息读取入口产生一条非终态回执。"""
    results = CommandResults(EventLog())
    results.submitted(CommandRequest(ticket, "land", lease_generation=41), source)
    results.ingest(SimpleNamespace(
        sequence=ticket, command="land", source_id=source, lease_generation=41, message=message, final=False,
    ), True)
    return results.results_after(0)[0]


def _landing_snapshot(ticket: int) -> VehicleSnapshot:
    """准备机载与 FCU 回读一致且本来源持权的快照。"""
    return replace(
        _telemetry_snapshot(), active_mode=FlightMode.LAND, active_command_sequence=ticket,
        active_command_source_id="station", active_command_lease_generation=41, lease_generation=41,
        autopilot_mode="LAND", control_authority=True, lease_owner="station", lease_active=True,
    )


def test_status_projector_uses_voltage_for_hardware_and_reports_landing_once() -> None:
    """实机 0A 使用电压；06/07 共用一次进入 LAND 的 07 状态。"""
    sent: list[dict[str, object]] = []
    projector = UpstreamStatusProjector(
        lambda: "UAV01001",
        lambda payload: not sent.append(dict(payload)),
        EventLog(),
    )
    snapshot = replace(_telemetry_snapshot(), battery_voltage=22.1)
    projector.observe_vehicle(snapshot, "hardware", now=5.0)
    assert isinstance(sent[0]["timestamp"], int)
    assert sent[0]["type"] == 0
    assert {k: v for k, v in sent[0].items() if k not in {"type", "timestamp"}} == {
        "clientNo": "UAV01001",
        "uavStatus": "0A",
        "data": {"uavPower": 22.1},
    }
    assert any(payload["uavStatus"] == "0C" for payload in sent)

    projector.begin_landing(9)
    landing = _landing_snapshot(9)
    projector.observe_vehicle(landing, "hardware", now=5.1)
    assert not any(payload["uavStatus"] == "07" for payload in sent)
    projector.observe_result(_land_progress(9))
    assert not any(payload["uavStatus"] == "07" for payload in sent)
    projector.observe_vehicle(landing, "hardware", now=5.2)
    assert [payload["uavStatus"] for payload in sent].count("07") == 1
    projector.observe_vehicle(landing, "hardware", now=5.3)
    projector.observe_result(CommandResult(2, 9, "land", True, "落地"))
    assert [payload["uavStatus"] for payload in sent].count("07") == 1


@pytest.mark.parametrize("message", ["机载端正在请求 LAND", "降落指令已发送，等待飞控 LAND 回读"])
def test_land_request_cannot_relabel_the_previous_fcu_mode(message):
    """新活动票和上一拍的 FCU LAND 同屏时，未经本票回读的请求与派发都不是 07。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV01001", lambda data: not sent.append(data), EventLog())
    projector.begin_landing(6, "retry")
    projector.observe_result(_land_progress(6, message=message))
    projector.observe_vehicle(_landing_snapshot(6), "hardware", now=0)
    projector.observe_result(CommandResult(2, 6, "land", False, "拒绝"))
    assert not sent


@pytest.mark.parametrize("case", [
    "old", "external", "wrong-source", "requested", "disconnected", "conflict", "old-grant", "other-command",
])
def test_land_progress_needs_matching_fcu_evidence_before_07(case):
    """G6：旧状态、同号错源、FCU 未切入及断链均不能把迟到拒绝变成开始降落。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV01001", lambda data: not sent.append(data), EventLog())
    projector.begin_landing(6, "new")
    progress = _land_progress(6, "other" if case == "wrong-source" else "station")
    changes = {
        "old": dict(active_command_sequence=5), "external": dict(lease_owner="pilot", control_authority=False),
        "old-grant": dict(active_command_lease_generation=40), "other-command": dict(active_command_source_id="other"),
        "wrong-source": {}, "requested": dict(autopilot_mode="GUIDED"), "disconnected": dict(connected=False),
        "conflict": dict(endpoint_conflict=True),
    }
    projector.observe_result(progress)
    projector.observe_vehicle(replace(_landing_snapshot(6), **changes[case]), "hardware", now=0)
    projector.observe_result(CommandResult(2, 6, "land", False, "拒绝"))
    projector.observe_result(progress)
    projector.observe_vehicle(_landing_snapshot(6), "hardware", now=0)
    assert not sent


def test_land_rebind_does_not_inherit_previous_progress():
    """G6：旧票的可靠进度和迟到成功均不能替新票触发 07。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV01001", lambda data: not sent.append(data), EventLog())
    projector.begin_landing(5, "old")
    projector.observe_result(_land_progress(5))
    projector.begin_landing(6, "new")
    projector.observe_result(CommandResult(2, 5, "land", True, "旧票成功"))
    projector.observe_vehicle(_landing_snapshot(6), "hardware", now=0)
    assert not sent
    projector.observe_result(CommandResult(3, 6, "land", True, "落地"))
    assert [(item["uavStatus"], item["id"]) for item in sent] == [("07", "new")]


def test_connection_configuration_persists_between_service_instances(
    tmp_path, monkeypatch
) -> None:
    """URL 与无人机编号保存后成为下次面板初始值。"""
    config_path = tmp_path / "upstream.json"
    monkeypatch.delenv("UPSTREAM_WS_URL", raising=False)
    monkeypatch.delenv("UPSTREAM_CLIENT_NO", raising=False)
    first = UpstreamCommunicationService(
        event_log=EventLog(),
        on_command=lambda _command: None,
        auto_connect=False,
        config_path=config_path,
    )
    assert first.snapshot().url == "ws://192.168.80.84:8501/s12-websocket/ws"
    first.save_configuration("wss://example.test:9443/ws", "UAV02002")

    restored = UpstreamCommunicationService(
        event_log=EventLog(),
        on_command=lambda _command: None,
        auto_connect=False,
        config_path=config_path,
    ).snapshot()
    assert restored.url == "wss://example.test:9443/ws"
    assert restored.client_no == "UAV02002"


def test_disconnected_service_never_requests_low_power_return(tmp_path) -> None:
    """状态投影可继续计算，但 WebSocket 断线时服务不得开放动作触发。"""
    service = UpstreamCommunicationService(
        event_log=EventLog(),
        on_command=lambda _command: None,
        auto_connect=False,
        config_path=tmp_path / "upstream-offline.json",
    )

    assert service.snapshot().connected is False
    assert not service.observe_vehicle(replace(_telemetry_snapshot(), armed=False), "simulation")


def test_handshake_timeout_backoff_is_bounded_and_resets_after_success(
    tmp_path,
) -> None:
    """连续失败采用15/20/25/30秒，成功握手后的下一次重连恢复15秒。"""
    observed: list[float] = []
    service = UpstreamCommunicationService(
        event_log=EventLog(),
        on_command=lambda _command: None,
        url="ws://127.0.0.1:1/ws",
        auto_connect=True,
        config_path=tmp_path / "upstream-backoff.json",
    )
    service._RECONNECT_SECONDS = 0.01

    async def fail_session(
        _url: str,
        _client_no: str,
        timeout_seconds: float,
        handshake_completed: asyncio.Event,
    ) -> None:
        observed.append(timeout_seconds)
        if len(observed) == 5:
            handshake_completed.set()
        raise TimeoutError("测试握手失败")

    service._run_session = fail_session  # type: ignore[method-assign]
    service.start()
    deadline = time.monotonic() + 2.0
    try:
        while len(observed) < 6 and time.monotonic() < deadline:
            time.sleep(0.01)
    finally:
        service.stop(3.0)

    assert observed[:6] == [15.0, 20.0, 25.0, 30.0, 30.0, 15.0]


@pytest.mark.integration
def test_websocket_service_uses_topic_envelopes_and_separate_raw_journal(
    tmp_path,
) -> None:
    """真实 WebSocket 握手、订阅、BROADCAST、确认和独立重连均可工作。"""
    import websockets

    async def scenario() -> tuple[
        list[dict[str, object]],
        list[object],
        EventLog,
        tuple[object, ...],
        int,
    ]:
        acknowledgements: list[dict[str, object]] = []
        commands: list[object] = []
        connection_count = 0

        async def handler(websocket) -> None:
            nonlocal connection_count
            connection_count += 1
            await websocket.send(json.dumps({"type": "SYSTEM", "session": "test"}))
            subscription = json.loads(await websocket.recv())
            assert subscription == {
                "type": "SUBSCRIBE",
                "topic": "drone/UAV01001/command",
            }
            await websocket.send(
                json.dumps(
                    {
                        "type": "SUB_ACK",
                        "topic": "drone/UAV01001/command",
                    }
                )
            )
            await websocket.send(
                json.dumps(
                    {
                        "type": "BROADCAST",
                        "topic": "drone/UAV01001/command",
                        "data": {"clientNo": "UAV01001", "commandNo": "06"},
                    }
                )
            )
            raw_ack = await asyncio.wait_for(websocket.recv(), timeout=3.0)
            acknowledgements.append(json.loads(raw_ack))
            with contextlib.suppress(Exception):
                await websocket.wait_closed()

        import contextlib

        server = await websockets.serve(handler, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        events = EventLog()
        service = UpstreamCommunicationService(
            event_log=events,
            on_command=commands.append,
            url=f"ws://127.0.0.1:{port}/ws",
            client_no="UAV01001",
            auto_connect=True,
            config_path=tmp_path / "upstream-websocket.json",
        )
        service.observe_vehicle(replace(_telemetry_snapshot(), armed=False), "hardware")
        service.start()

        async def wait_until(predicate, timeout: float = 5.0) -> None:
            deadline = time.monotonic() + timeout
            while not predicate():
                if time.monotonic() >= deadline:
                    raise AssertionError("等待 WebSocket 条件超时")
                await asyncio.sleep(0.02)

        try:
            await wait_until(lambda: len(commands) >= 1)
            await wait_until(lambda: len(acknowledgements) >= 1)
            assert service.snapshot().connected
            service.disconnect()
            await wait_until(lambda: not service.snapshot().connected)
            service.connect(f"ws://127.0.0.1:{port}/ws", "UAV01001")
            await wait_until(lambda: connection_count >= 2)
            await wait_until(lambda: len(acknowledgements) >= 2)
            frames = service.journal.snapshot()
        finally:
            await asyncio.to_thread(service.stop, 3.0)
            server.close()
            await server.wait_closed()
        return acknowledgements, commands, events, frames, connection_count

    acknowledgements, commands, events, frames, connection_count = asyncio.run(
        scenario()
    )
    assert connection_count >= 2
    assert len(commands) >= 2
    assert acknowledgements[0]["data"]["type"] == 0
    assert isinstance(acknowledgements[0]["data"].pop("timestamp"), int)
    acknowledgements[0]["data"].pop("type")
    assert acknowledgements[0] == {
        "type": "PUBLISH",
        "topic": "drone/UAV01001/status",
        "data": {"clientNo": "UAV01001", "commandNo": "06"},
    }
    assert {frame.direction for frame in frames} == {"RX", "TX"}
    assert any('"type":"PUBLISH"' in frame.payload for frame in frames)
    # 人类维护日志保留语义摘要，不复制原始传输信封。
    human_messages = "\n".join(event.message for event in events.snapshot())
    assert "收到上位机命令 06" in human_messages
    assert '"type":"PUBLISH"' not in human_messages


def test_landing_offline_keeps_notification_after_final_result() -> None:
    """离线LAND及成功终态不吞掉07，重连时只补发一次。"""
    sent = []
    online = False

    def emit(payload):
        """模拟状态入队暂时被拒绝。"""
        if online:
            sent.append(dict(payload))
        return online

    projector = UpstreamStatusProjector(lambda: 'UAV01001', emit, EventLog())
    projector.begin_landing(9, "old")
    landing = VehicleSnapshot(armed=True, active_mode=FlightMode.LAND)
    projector.observe_vehicle(landing, 'hardware', now=0)
    projector.observe_result(CommandResult(1, 9, 'land', True, 'landed', True))
    projector.reset_runtime()
    projector.begin_landing(10, "new")
    online = True
    for _ in range(2):
        projector.observe_vehicle(VehicleSnapshot(), 'hardware', now=.1)
    assert [p['uavStatus'] for p in sent] == ['07']
    assert sent[0]["id"] == "old"


@pytest.mark.parametrize("block_during_abnormal", [False, True])
def test_ground_abnormal_recovery_reports_new_standby_without_arming(block_during_abnormal) -> None:
    """未解锁地面异常恢复和任务解锁都应重新产生01。"""
    sent = []
    projector = UpstreamStatusProjector(
        lambda: 'UAV01001', lambda payload: not sent.append(dict(payload)), EventLog())
    ready = VehicleSnapshot(local_position_valid=True)
    projector.observe_vehicle(ready, 'simulation', now=0, can_takeoff=True)
    if block_during_abnormal:
        projector.block_standby()
    projector.observe_vehicle(replace(ready, vehicle_abnormal=True), 'simulation', now=.1)
    if block_during_abnormal:
        projector.release_standby()
    projector.observe_vehicle(ready, 'simulation', now=.2, can_takeoff=True)
    projector.observe_vehicle(ready, 'simulation', now=.3, can_takeoff=True)
    assert [p['uavStatus'] for p in sent] == ['01', '01']


@pytest.mark.parametrize("interruption", ["failure", "cancellation"])
def test_media_send_failure_retains_inflight_and_queued_events(tmp_path, interruption) -> None:
    """08出队后发送失败、清队列及遥测洪峰均不丢失08/09。"""
    async def scenario():
        """只使用本机内存套接字替身，精确打断发送窗口。"""
        service = UpstreamCommunicationService(
            event_log=EventLog(), on_command=lambda command: None,
            url='ws://127.0.0.1:12345/ws', auto_connect=False,
            config_path=tmp_path / 'upstream.json')
        service._loop = asyncio.get_running_loop()
        service._outbound = asyncio.Queue(maxsize=2)
        service._connected = True
        sent = []
        completed = asyncio.Event()
        sending = asyncio.Event()

        class BrokenSocket:
            """模拟报文已出队但传输抛错。"""

            async def send(self, raw):
                """拒绝发送。"""
                sending.set()
                if interruption == 'cancellation':
                    await asyncio.Event().wait()
                raise OSError('connection lost during send')

        class ReconnectedSocket:
            """收集新连接上的业务帧。"""

            async def send(self, raw):
                """取得两条事件后唤醒断言。"""
                payload = json.loads(raw)['data']
                if payload.get('uavStatus') in {'08', '09'}:
                    sent.append(payload)
                    if len(sent) == 2:
                        completed.set()

        first = {'clientNo': 'UAV01001', 'uavStatus': '08',
                 'data': {'videoPath': '', 'JPGPath': ''}}
        second = {'clientNo': 'UAV01001', 'uavStatus': '09',
                  'data': {'pointNo': '2', 'pointName': 'point2', 'pointPic': '/uav/photo.jpg'}}
        assert service.publish_status(first)
        assert service.publish_status(second)
        await asyncio.sleep(0)
        broken_writer = asyncio.create_task(service._writer(BrokenSocket()))
        await asyncio.wait_for(sending.wait(), 1)
        if interruption == 'cancellation':
            broken_writer.cancel()
        with pytest.raises(asyncio.CancelledError if interruption == 'cancellation' else OSError):
            await broken_writer
        service._clear_outbound()
        for number in range(10):
            service._queue_outbound({'type': 'PUBLISH', 'data': {'uavStatus': '0B', 'n': number}})
        writer = asyncio.create_task(service._writer(ReconnectedSocket()))
        try:
            await asyncio.wait_for(completed.wait(), 1)
            assert sent == [first, second]
        finally:
            writer.cancel()
            with pytest.raises(asyncio.CancelledError):
                await writer
    asyncio.run(scenario())


@pytest.mark.integration
def test_local_websocket_replays_events_after_reconnect_and_refreshes_standby(tmp_path) -> None:
    """本机服务断开后补发07/08/09，并重新判断01，不重放旧遥测。"""
    import websockets

    async def scenario():
        """隔离媒体轮询，只在127.0.0.1进行真实WebSocket通信。"""
        received = [[], []]
        connections = 0
        first_standby = asyncio.Event()
        break_connection = asyncio.Event()
        second_handshake = asyncio.Event()
        delivered = asyncio.Event()

        async def handler(socket):
            """第一次连接主动断开，第二次延迟订阅完成以制造离线窗口。"""
            nonlocal connections
            index = connections
            connections += 1
            await socket.send('{"type":"SYSTEM"}')
            subscription = json.loads(await socket.recv())
            if index == 1:
                await second_handshake.wait()
            await socket.send(json.dumps({'type': 'SUB_ACK', 'topic': subscription['topic']}))
            if index == 0:
                while not first_standby.is_set():
                    message = json.loads(await socket.recv())
                    received[index].append(message['data'])
                    if message['data'].get('uavStatus') == '01':
                        first_standby.set()
                await break_connection.wait()
                await socket.close()
                return
            async for raw in socket:
                received[index].append(json.loads(raw)['data'])
                if sum(p.get('uavStatus') in {'07', '08', '09', '01'} for p in received[index]) == 4:
                    delivered.set()

        async def wait_for_connection(connected):
            """等通讯线程反映握手状态，不连接外部主机。"""
            async with asyncio.timeout(5):
                while service.snapshot().connected is not connected:
                    await asyncio.sleep(.01)

        server = await websockets.serve(handler, '127.0.0.1', 0)
        url = f'ws://127.0.0.1:{server.sockets[0].getsockname()[1]}/ws'
        service = UpstreamCommunicationService(
            event_log=EventLog(), on_command=lambda command: None, url=url,
            client_no='UAV01001', auto_connect=True, config_path=tmp_path / 'upstream.json')
        service._RECONNECT_SECONDS = .05
        ready = VehicleSnapshot(local_position_valid=True)
        service.start()
        try:
            await wait_for_connection(True)
            service.observe_vehicle(ready, 'simulation', can_takeoff=True)
            await asyncio.wait_for(first_standby.wait(), 3)
            break_connection.set()
            await wait_for_connection(False)
            events = [
                {'clientNo': 'UAV01001', 'uavStatus': '07'},
                {'clientNo': 'UAV01001', 'uavStatus': '08',
                 'data': {'videoPath': '', 'JPGPath': ''}},
                {'clientNo': 'UAV01001', 'uavStatus': '09',
                 'data': {'pointNo': '2', 'pointName': 'point2', 'pointPic': '/uav/photo.jpg'}},
            ]
            for payload in events:
                assert service.publish_status(payload)
            assert not service.publish_status({'clientNo': 'UAV01001', 'uavStatus': '0B',
                                               'data': {'X': 999}})
            second_handshake.set()
            await wait_for_connection(True)
            service.observe_vehicle(ready, 'simulation', can_takeoff=True)
            await asyncio.wait_for(delivered.wait(), 3)
            for batch in received:
                notices = [p for p in batch if p.get('uavStatus') == '01']
                assert len(notices) == 1 and notices[0]['type'] == 1
                assert isinstance(notices[0]['timestamp'], int)
            assert [p for p in received[1] if p.get('uavStatus') in {'07', '08', '09'}] == events
            assert not any(p.get('data', {}).get('X') == 999 for p in received[1])
        finally:
            assert await asyncio.to_thread(service.stop, 3)
            server.close()
            await server.wait_closed()
    asyncio.run(scenario())


def test_reader_ignores_idle_and_wrong_flight_type_before_acknowledging(tmp_path) -> None:
    """无飞行会话或type不匹配时既不确认也不投递，正确模式保留命令UUID。"""
    delivered, outbound = [], []
    service = UpstreamCommunicationService(
        event_log=EventLog(), on_command=delivered.append, auto_connect=False,
        config_path=tmp_path / 'upstream.json',
    )
    service._queue_outbound = outbound.append
    ident = '550e8400-e29b-41d4-a716-446655440000'

    async def frames(flight_type):
        """提供一个不涉及网络或飞行器的输入帧。"""
        yield json.dumps({'type': 'BROADCAST', 'topic': command_topic('UAV01001'),
                          'data': {'clientNo': 'UAV01001', 'commandNo': '07',
                                   'type': flight_type, 'id': ident}})

    asyncio.run(service._reader(frames(1), 'UAV01001'))
    assert not delivered and not outbound
    service.observe_vehicle(replace(_telemetry_snapshot(), armed=False), 'simulation')
    asyncio.run(service._reader(frames(0), 'UAV01001'))
    assert not delivered and not outbound
    asyncio.run(service._reader(frames(1), 'UAV01001'))
    assert len(delivered) == 1 and delivered[0].command_id == ident
    assert outbound[-1]['data']['id'] == ident and outbound[-1]['data']['type'] == 1
    service.reset_runtime()
    asyncio.run(service._reader(frames(1), 'UAV01001'))
    assert len(delivered) == 1
    service.stop()


def test_media_and_websocket_failures_recover_independently(tmp_path) -> None:
    """空目录有效，媒体后台告警和通讯连续失败分别计数。"""
    service = UpstreamCommunicationService(
        event_log=EventLog(), on_command=lambda _: None, auto_connect=True, config_path=tmp_path / "ws.json"
    )
    assert service.snapshot().media_error is None
    for count in (1, 2):
        service._set_state("等待重连", "连接失败", connected=False)
        service._observe_ground_media((), "请求超时")
        state = service.snapshot()
        assert state.connection_failures == state.media_failures == count
    service._observe_ground_media(({"kind": "delivery_policy"},), "存储异常")
    state = service.snapshot()
    assert state.media_error == "存储异常" and state.media_failures == 0 and state.connection_failures == 2
    service._set_state("已连接", "", connected=True)
    service._observe_ground_media((), "")
    assert service.snapshot().connection_failures == 0 and service.snapshot().media_error == ""
