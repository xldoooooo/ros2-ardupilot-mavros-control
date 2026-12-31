"""检验宿主通讯与媒体切换，所有网络和发布进程使用替身。"""

import asyncio
import io
import json
import threading
from unittest.mock import AsyncMock, Mock

import pytest

from ground_station_core.event_log import EventLog
from ground_station_core.ground_media_reader import GroundMediaReader
from ground_station_core.models import CommandResult, VehicleSnapshot, VideoCaptureEvent
from ground_station_core.upstream.protocol import command_topic, make_status
from ground_station_core.upstream.service import UpstreamCommunicationService


def _service(tmp_path):
    """保留真实监督器，所有传输由各用例显式替换。"""
    service = UpstreamCommunicationService(
        event_log=EventLog(), on_command=Mock(), auto_connect=True,
        url="ws://127.0.0.1:1/ws", client_no="SITL", config_path=tmp_path / "upstream.json",
    )
    service._media_reader = Mock()
    service._simulation_media = Mock()
    return service


def test_business_panel_keeps_its_own_station_and_never_reconnects_the_default(tmp_path, monkeypatch):
    """隔离巡检改地址、关闭面板、再开仿真均不得写回普通面板的偏好。"""
    for name in ("UPSTREAM_WS_URL", "UPSTREAM_CLIENT_NO"):
        monkeypatch.delenv(name, raising=False)
    target = tmp_path / "upstream.json"
    original = {"url": "ws://field.invalid/ws", "client_no": "UAV01", "extra": 3}
    target.write_text(json.dumps(original))
    service = UpstreamCommunicationService(
        event_log=EventLog(), on_command=Mock(), auto_connect=False, config_path=target,
    )
    service.start = Mock()
    service.set_session_mode("offline")
    service.set_session_mode("sample")
    service.connect("ws://127.0.0.1:1/ws", "SIM")
    service.save_configuration("ws://127.0.0.1:2/ws", "NEXT")
    service.set_session_mode("normal")
    regular = service.snapshot()
    assert not regular.desired_connected and not regular.connected
    assert (regular.url, regular.client_no) == (original["url"], original["client_no"])
    assert json.loads(target.read_text()) == original
    service.set_session_mode("off")
    simulated = service.snapshot()
    assert not simulated.desired_connected
    assert (simulated.url, simulated.client_no) == ("ws://127.0.0.1:2/ws", "NEXT")
    service.start.assert_called_once_with()


def test_switch_stops_unconnected_field_retry_and_restores_simulation_preferences(tmp_path, monkeypatch):
    """现场自动重试还没握手，不能代替操作者连接仿真业务。"""
    for name in ("UPSTREAM_WS_URL", "UPSTREAM_CLIENT_NO"):
        monkeypatch.delenv(name, raising=False)
    target = tmp_path / "upstream.json"
    target.write_text(json.dumps({"url": "ws://field.invalid/ws", "client_no": "UAV01"}))
    target.with_suffix(".simulation.json").write_text(json.dumps({"url": "ws://127.0.0.1:1/ws", "client_no": "SIM"}))
    service = UpstreamCommunicationService(event_log=EventLog(), on_command=Mock(), auto_connect=True, config_path=target)
    assert service.snapshot().desired_connected
    old_revision = service._revision
    service.set_session_mode("sample")
    state = service.snapshot()
    assert not state.desired_connected and not state.connected and service._revision > old_revision
    assert (state.url, state.client_no) == ("ws://127.0.0.1:1/ws", "SIM")
    service.set_session_mode("normal")
    assert service.snapshot().client_no == "UAV01" and not service.snapshot().desired_connected


@pytest.mark.parametrize("state", ["等待重连", "连接中", "已连接"])
def test_return_to_same_station_only_preserves_live_connection(tmp_path, state):
    """即使进入仿真时已连接，回切也不能让断线重试或迟到握手接管现场。"""
    service = _service(tmp_path)
    service._set_state("已连接", "现场", connected=True)
    service.set_session_mode("sample")
    online = state == "已连接"
    service._set_state(state, "仿真", connected=online)
    revision = service._revision
    service.set_session_mode("normal")
    snapshot = service.snapshot()
    assert snapshot.desired_connected == snapshot.connected == online
    assert (service._revision == revision) == online


def test_offline_before_start_and_reenable_without_reconnecting(tmp_path):
    """首帧前禁止自动连接，所有手动飞行回调不得采集或投影。"""
    service = _service(tmp_path)
    service._run_session = AsyncMock()
    service._projector = Mock(wraps=service._projector)
    service.set_session_mode("offline")
    service._projector.set_ground_media_enabled.assert_called_once_with(False)
    service._projector.reset_mock()
    service.start()
    try:
        state = service.snapshot()
        assert not state.connected and not state.desired_connected and state.state == "离线仿真"
        with pytest.raises(ValueError, match="离线"):
            service.restart(state.url, state.client_no)
        assert not service._config_path.exists()
        assert not service.observe_vehicle(VehicleSnapshot(armed=True), "simulation")
        service.observe_result(Mock())
        service.observe_video_capture(Mock())
        service.observe_video_status(Mock())
        service._observe_ground_media((), "迟到回调")
        service.begin_mission(3, "inspection", (17,))
        service.begin_landing(4)
        assert not service._projector.mock_calls
        assert service.snapshot().media_error is None
        service._simulation_media.start.assert_not_called()
        service._media_reader.start.assert_not_called()
        service.set_session_mode("normal")
        service._media_reader.start.assert_called_once_with()
        assert not service.snapshot().desired_connected
        service._simulation_media.close.assert_not_called()
        service._projector.finish_on_shutdown.assert_not_called()
    finally:
        assert service.stop()
    service._run_session.assert_not_called()


@pytest.mark.parametrize("kind,photos", [(1, ()), (2, ("P1",))])
def test_offline_cleanup_retains_failed_field_capture_until_directory_recovers(tmp_path, kind, photos):
    """停现场轮询后仍要收下原票失败，包括本地航线及缺号的抓拍回执。"""
    service = _service(tmp_path)
    service.begin_mission(
        11, "inspection", (18,), source_id="station", lease_generation=9, command_id="field", photo_nos=photos,
    )
    service.observe_result(CommandResult(1, 11, "waypoints", True, "完成"))
    service.begin_landing(12, "field")
    service.observe_result(CommandResult(2, 12, "land", True, "完成"))
    service.reset_runtime()
    service.set_session_mode("offline")
    service.observe_video_capture(VideoCaptureEvent(1, "station", 7, False, kind, 11, 1, "", "", "失败", 9))
    service._media_reader.start.assert_not_called()
    assert not service._terminal_path.exists()
    service.set_session_mode("normal")
    service._observe_ground_media(({
        "kind": "video", "state": "ready", "variant": "experiment", "mission_sequence": 11,
        "lease_generation": 9, "metadata": {"source_id": "station"}, "ftp_path": "/field/ready.mp4",
    },), "")
    assert [msg["data"]["uavStatus"] for _, msg in service._pending_events] == ["07", "0D"]


def test_business_modes_preserve_connection_offline_preserves_terminals(tmp_path):
    """模式切换不反复建连，回到业务模式需手动重连，同一发布者可以恢复。"""
    service = _service(tmp_path)
    started = threading.Event()
    stopped = threading.Event()

    async def session(*args):
        service._set_state("已连接", "", connected=True)
        started.set()
        try:
            await asyncio.Event().wait()
        finally:
            stopped.set()

    service._run_session = session
    service.start()
    snapshot = VehicleSnapshot(connected=True, onboard_available=True, armed=True)
    try:
        assert started.wait(3)
        service.set_session_mode("sample")
        service._media_reader.pause.assert_called_once_with()
        service.observe_vehicle(snapshot, "hardware")
        service._simulation_media.start.assert_not_called()
        service.observe_vehicle(snapshot, "simulation")
        service._simulation_media.start.assert_called_once_with()
        service.set_session_mode("off")
        service.observe_vehicle(snapshot, "simulation")
        service._simulation_media.start.assert_called_once_with()
        assert service.snapshot().connected and not stopped.is_set()
        with pytest.raises(ValueError, match="关闭巡检媒体"):
            service.begin_mission(3, "inspection", (17,))
        assert service.publish_status(make_status("SITL", "08", command_id="prior", flight_type=1))
        prior = service._terminal_path.read_bytes()
        service.set_session_mode("offline")
        assert stopped.wait(3)
        service.set_session_mode("sample")
        assert not service.snapshot().desired_connected and not service.snapshot().connected
        started.clear()
        service.connect(service.snapshot().url, "SITL")
        assert started.wait(3)
        service.observe_vehicle(snapshot, "simulation")
        assert service._simulation_media.start.call_count == 2
        service._simulation_media.close.assert_not_called()
        assert len(service._pending_events) == 1 and service._terminal_path.read_bytes() == prior
    finally:
        assert service.stop()


def test_late_subscription_ack_cannot_resurrect_offline_transport(tmp_path, monkeypatch):
    """在 SUB_ACK 到达前切到离线，不得恢复旧连接或消费待交付终态。"""
    service = _service(tmp_path)
    state = service.snapshot()
    ws = AsyncMock()
    monkeypatch.setattr("websockets.connect", AsyncMock(return_value=ws))

    async def receive():
        if not ws.send.called:
            return json.dumps({"type": "SYSTEM"})
        service.set_session_mode("offline")
        return json.dumps({"type": "SUB_ACK", "topic": command_topic("SITL")})

    ws.recv.side_effect = receive
    ack = asyncio.Event()
    asyncio.run(service._run_session(state.url, state.client_no, 5, ack))
    assert not ack.is_set() and not service.snapshot().connected
    ws.send.assert_awaited_once()
    ws.close.assert_awaited_once()


def test_queued_io_cannot_resume_after_offline_round_trip(tmp_path):
    """旧连接尚未调度完毕，恢复到同址同号也不能投递命令或抢走补发事件。"""
    service = _service(tmp_path)
    service._outbound = asyncio.Queue()
    snapshot = VehicleSnapshot(connected=True, onboard_available=True)
    service.observe_vehicle(snapshot, "simulation")
    prior = service._revision
    service.set_session_mode("offline")
    assert service.publish_status(make_status("SITL", "0D", flight_type=1))
    service.set_session_mode("sample")
    service.observe_vehicle(snapshot, "simulation")

    async def incoming():
        yield json.dumps({
            "type": "BROADCAST", "topic": command_topic("SITL"),
            "data": {"commandNo": "03", "type": 1, "clientNo": "SITL"},
        })

    ws = AsyncMock()
    asyncio.run(service._reader(incoming(), "SITL", revision=prior))
    asyncio.run(asyncio.wait_for(service._writer(ws, revision=prior), 2))
    service._on_command.assert_not_called()
    ws.send.assert_not_awaited()
    assert service._outbound.empty() and len(service._pending_events) == 1


def test_pause_and_resume_during_catalog_request_discards_old_response(tmp_path, monkeypatch):
    """慢目录请求不阻塞切换，快速恢复后仍然丢弃旧数据。"""
    old, resume, fresh = threading.Event(), threading.Event(), threading.Event()
    observed = []

    def fetch(*args, **kwargs):
        if not old.is_set():
            old.set()
            assert resume.wait(3)
            return io.StringIO('{"records":[{"id":"old"}]}')
        return io.StringIO('{"records":[{"id":"fresh"}]}')

    def record(rows, error):
        observed.append(rows[0]["id"])
        fresh.set()

    monkeypatch.setattr("ground_station_core.ground_media_reader.urlopen", fetch)
    reader = GroundMediaReader(record, config_path=tmp_path / "media.json", interval=60)
    reader.start()
    try:
        assert old.wait(3)
        reader.pause()
        reader.start()
        resume.set()
        assert fresh.wait(3)
        assert observed == ["fresh"]
    finally:
        resume.set()
        assert reader.stop()
