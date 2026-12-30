"""从 02 到 08/0D 的终态归属，使用真实投影器与离线队列，不连接飞机。"""

import asyncio
import json
from dataclasses import replace
from types import SimpleNamespace
from uuid import uuid4

import pytest

from ground_station_core.event_log import EventLog
from ground_station_core.models import CommandResult, FlightMode
from ground_station_core.service_telemetry import VideoTelemetry
from ground_station_core.upstream.mapping import parse_command
from ground_station_core.upstream.service import UpstreamCommunicationService
from tests.support.qt import _close_window, _operational_snapshot


def _command(number):
    data = {"commandNo": number, "clientNo": "UAV01001", "id": str(uuid4())}
    if number == "02":
        data["taskPoints"] = [{"index": 1, "x": 0, "y": 0, "z": 1, "forwardAngle": 0,
                               "cameraAngle": 0, "photoNo": 1}]
    return parse_command(data, "UAV01001")


def _service(path):
    return UpstreamCommunicationService(event_log=EventLog(), on_command=lambda cmd: None,
                                        auto_connect=False, config_path=path)


def _terminals(service):
    return [msg["data"] for _, msg in service._pending_events
            if msg["data"]["uavStatus"] in ("08", "0D")]


@pytest.fixture
def ground(tmp_path, make_window):
    window, ros = make_window(_operational_snapshot(armed=False))
    window._environment_active = True
    window._connection_mode = "hardware"
    window._confirm_action = lambda *args, **kw: True
    service = _service(tmp_path / "server.json")
    window._upstream = service
    stage = _command("02")
    window._handle_upstream_command(stage)
    try:
        yield window, ros, service, stage
    finally:
        _close_window(window)


@pytest.mark.parametrize(("failure", "summary"), [
    ("calibration", "校准失败"), ("offline", "机载连接中断"),
    ("failsafe", "失联保护"), ("rc", "外部接管"), ("hover", "地面站手动接管"),
    ("manual_land", "地面站手动接管"), ("emergency", "降落指令接管"),
    ("land", "降落失败"), ("takeoff", "起飞失败"),
])
def test_interrupted_cycle_reports_once(ground, failure, summary):
    window, ros, service, stage = ground
    execute = _command("03")
    window._handle_upstream_command(execute)
    assert window._upstream_sequence.ticket == 1
    detail = "详细错误 /private/path"
    if failure == "takeoff":
        ros.results.append(CommandResult(1, 1, "takeoff", False, detail))
    else:
        ros.current_snapshot = _operational_snapshot(armed=True)
        ros.results.append(CommandResult(1, 1, "takeoff", True, "完成"))
        window._refresh()
        assert window._upstream_sequence.ticket == 2
    if failure == "calibration":
        ros.results.append(CommandResult(2, 2, "waypoints", False, "校准失败 " + detail))
    elif failure == "offline":
        ros.current_snapshot = replace(ros.current_snapshot, onboard_available=False, connected=False)
    elif failure == "failsafe":
        ros.current_snapshot = replace(ros.current_snapshot, active_mode=FlightMode.FAILSAFE,
                                       failsafe_reason=detail)
    elif failure == "rc":
        ros.current_snapshot = replace(ros.current_snapshot, active_mode=FlightMode.IDLE,
                                       failsafe_reason="飞控模式被外部切换，" + detail)
    elif failure == "hover":
        window._hover()
    elif failure == "manual_land":
        window._land()
    elif failure == "emergency":
        window._handle_upstream_command(_command("07"))
    elif failure == "land":
        ros.results.append(CommandResult(2, 2, "waypoints", True, "完成"))
        window._refresh()
        ros.results.append(CommandResult(3, 3, "land", False, detail))
    window._refresh()
    ros.results.append(CommandResult(4, 2, "waypoints", False, detail))
    window._refresh()
    result, = _terminals(service)
    assert result["uavStatus"] == "0D" and result["id"] == execute.command_id
    assert result["type"] == 0 and result["data"] == {"reason": summary}
    assert not service._projector._mission
    assert not window._waypoint_running


@pytest.mark.parametrize("late", ["catalog", "capture", "failure"])
def test_reused_ticket_only_accepts_original_waypoint_grant(ground, late):
    """同名客户端重启后票号重用，过期目录、抓拍和失败都不属于新任务。"""
    window, ros, service, _ = ground
    ros.lease_generation = 42
    ros.current_snapshot = replace(ros.current_snapshot, lease_generation=42)
    takeoff = ros.request_takeoff

    def launch(*args, confirmed_lease_generation, **options):
        assert confirmed_lease_generation == 42
        return takeoff(*args, **options)

    ros.request_takeoff = launch
    window._handle_upstream_command(_command("03"))
    ros.current_snapshot = replace(_operational_snapshot(armed=True), lease_generation=42)
    ros.results.append(CommandResult(1, 1, "takeoff", True, "完成", source_id=ros.source_id, lease_generation=42))
    submit = ros.request_waypoints

    def handover(*args, confirmed_lease_generation, **options):
        assert confirmed_lease_generation == 42
        ticket = submit(*args, **options)
        ros.lease_generation = 43  # 任务已投递，返回 GUI 时控制权已经交接。
        return ticket

    ros.request_waypoints = handover
    window._refresh()
    assert window._upstream_sequence.ticket == 2

    def media(folder, grant):
        return tuple({
            "id": f"{folder}-{kind}", "session_id": folder, "aircraft_id": "refresh",
            "mission_sequence": 2, "waypoint_index": 1, "photo_no": "1", "kind": kind,
            "variant": "experiment" if kind == "image" else "rebuilt",
            "state": "ready", "ftp_path": f"/refresh/{folder}/{kind}",
            "download_url": f"http://ground/api/file?id={folder}-{kind}",
            "metadata": {"source_id": ros.source_id, "sequence": 7, **grant},
        } for kind in ("image", "video"))

    def reports():
        return [msg["data"] for _, msg in service._pending_events
                if msg["data"]["uavStatus"] in ("09", "08", "0D")]

    current = media("NEW", {"lease_generation": 42})
    projector = service._projector
    if late == "capture":
        projector.observe_ground_media(current)
        telemetry = VideoTelemetry()
        for generation, count in ((41, 0), (42, 1)):
            telemetry.add_capture(SimpleNamespace(
                source_id=ros.source_id, sequence=7, success=True, kind=2, photo_no="1",
                mission_sequence=2, waypoint_index=1, lease_generation=generation,
            ))
            service.observe_video_capture(telemetry.captures_after(0)[-1])
            assert len(reports()) == count
        return

    service.observe_result(CommandResult(2, 2, "waypoints", True, "完成"))
    service.begin_landing(3)
    service.observe_result(CommandResult(3, 3, "land", True, "完成"))
    old = media("OLD", {"lease_generation": 41}) + media("LEGACY", {})
    if late == "failure":
        old = (dict(old[1], kind="delivery", state="failed", error="上一轮失败"),)
    projector.observe_ground_media(old)
    assert reports() == []
    projector.observe_ground_media(old + current)
    assert [row["uavStatus"] for row in reports()] == ["09", "08"]
    assert reports()[0]["data"]["pointPic"] == "/refresh/NEW/image"
    assert reports()[1]["data"]["videoPath"] == "/refresh/NEW/video"


def test_replacement_and_concurrent_route_do_not_steal_identity(ground):
    window, ros, service, first = ground
    second = _command("02")
    window._handle_upstream_command(second)
    execute = _command("03")
    window._handle_upstream_command(execute)
    other = _command("02")
    window._handle_upstream_command(other)
    assert [msg["id"] for msg in _terminals(service)] == [first.command_id, other.command_id]
    assert window._upstream_sequence.ticket == 1
    ros.results.append(CommandResult(1, 1, "takeoff", False, "失败"))
    window._refresh()
    assert _terminals(service)[-1]["id"] == execute.command_id


def test_invalid_route_and_replay_after_restart(tmp_path):
    path = tmp_path / "test.json"
    service = _service(path)
    service._connection_mode = "hardware"
    data = dict(_command("02").raw_payload, taskPoints=[])

    async def incoming():
        for _ in range(2):
            yield json.dumps({"type": "BROADCAST", "topic": "drone/UAV01001/command", "data": data})

    asyncio.run(service._reader(incoming(), "UAV01001"))
    restored = _service(path)
    result, = _terminals(restored)
    assert result["id"] == data["id"] and result["data"] == {"reason": "航线数据无效"}
    assert result == _terminals(service)[0]

    async def drain():
        restored._outbound = asyncio.Queue()
        sent = []

        class Socket:
            async def send(self, raw):
                sent.append(json.loads(raw)["data"])

        task = asyncio.create_task(restored._writer(Socket()))
        await asyncio.sleep(0)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert sent == [result]

    asyncio.run(drain())
    assert not _terminals(_service(path))
