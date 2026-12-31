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


def test_temporary_panel_restores_inputs_and_retains_both_preferences(tmp_path, monkeypatch):
    """临时连接生效时关闭、重开面板，编辑区和两个配置文件都须保留原值。"""
    from PySide6.QtCore import QEvent

    from ground_station_core.qt_ui.upstream_panel import UpstreamCommunicationPanel
    from tests.support.qt import _application

    app = _application()
    for key in ("UPSTREAM_WS_URL", "UPSTREAM_CLIENT_NO"):
        monkeypatch.delenv(key, raising=False)
    field = tmp_path / "upstream.json"
    simulation = field.with_suffix(".simulation.json")
    field.write_text('{"url":"ws://field.invalid","client_no":"FIELD"}')
    simulation.write_text('{"url":"ws://sim.invalid","client_no":"SIM"}')
    before = field.read_bytes(), simulation.read_bytes()
    service = UpstreamCommunicationService(
        event_log=EventLog(), on_command=Mock(), auto_connect=False, config_path=field,
    )
    service.start = Mock()
    ordinary = UpstreamCommunicationPanel(service, embedded=True)
    assert not hasattr(ordinary, "temporary_button")
    ordinary.close()
    service.set_session_mode("sample")
    panel = UpstreamCommunicationPanel(service, embedded=True, simulation=True)
    baseline = ("ws://sim.invalid", "SIM")
    temporary = ("ws://127.0.0.1:9000/ws", "TEMP")
    assert panel._connection_draft() == baseline
    panel.url_input.setText(temporary[0])
    panel.client_no_input.setText(temporary[1])
    panel.temporary_button.click()
    assert (panel.active_url.text(), panel.active_client.text()) == temporary
    assert panel._connection_draft() == baseline and not panel.temporary_button.isEnabled()
    panel.close()
    reopened = UpstreamCommunicationPanel(service, embedded=True, simulation=True)
    assert reopened._connection_draft() == baseline
    assert (reopened.active_url.text(), reopened.active_client.text()) == temporary
    reopened.disconnect_button.click()
    assert (reopened.active_url.text(), reopened.active_client.text()) == baseline
    assert reopened.temporary_button.isEnabled() and not service.snapshot().desired_connected
    reopened.url_input.setText("ws://test.invalid/ws")
    reopened.temporary_button.click()
    assert "回环" in reopened.configuration_notice.text()
    service.set_session_mode("normal")
    reopened.close()
    for view in (ordinary, panel, reopened):
        view.deleteLater()
    app.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    app.processEvents()
    assert service.snapshot().client_no == "FIELD" and not service.snapshot().desired_connected
    assert (field.read_bytes(), simulation.read_bytes()) == before
    service.start.assert_called_once()


def test_temporary_station_requires_an_idle_simulation_and_literal_loopback(tmp_path):
    service = _service(tmp_path)
    service.start = Mock()
    local = "ws://[::1]:8901/ws"
    for mode in ("normal", "offline"):
        service.set_session_mode(mode)
        with pytest.raises(ValueError, match="仿真"):
            service.connect_temporary(local, "TEST")
    service.set_session_mode("off")
    for url in ("wss://127.0.0.1", "ws://localhost", "ws://127.0.0.2", "ws://127.0.0.1.test",
                "ws://127.0.0.1@other", "ws://other@[::1]", "ws://[::1].test", "ws://[::1]:65536"):
        with pytest.raises(ValueError):
            service.connect_temporary(url, "TEST")
    assert not service.snapshot().desired_connected
    service.connect_temporary(local, "TEST")
    for online in (False, True):
        service._set_state("已连接" if online else "连接中", "", connected=online)
        with pytest.raises(ValueError, match="断开"):
            service.connect_temporary(local, "NEXT")
    service.set_session_mode("sample")
    assert service.snapshot().client_no == "SITL" and not service.snapshot().desired_connected
    service.connect_temporary(local, "TEST")
    service.set_session_mode("normal")
    assert service.snapshot().client_no == "SITL" and not service.snapshot().desired_connected
    assert not service._config_path.exists() and not service._simulation_config.exists()


def test_regular_restart_replaces_the_temporary_station(tmp_path):
    service = _service(tmp_path)
    service.start = Mock()
    service.set_session_mode("sample")
    service.connect_temporary("ws://127.0.0.1", "TEMP")
    service.restart("ws://saved.invalid", "SAVED")
    service.disconnect()
    assert service.snapshot().client_no == "SAVED"
    assert json.loads(service._simulation_config.read_text()) == {"url": "ws://saved.invalid", "client_no": "SAVED"}
    service.connect_temporary("ws://[::1]", "TEMP")
    assert service.stop()
    assert service.snapshot().client_no == "SAVED" and not service.snapshot().desired_connected


def test_temporary_station_never_shares_fixed_terminals_even_at_same_address(tmp_path):
    """同址同编号也不能交叉消费。迟到的 03 失败归收件时的临时站。"""
    service = _service(tmp_path)
    url = service.snapshot().url
    for status, identifier, mode in (("08", "field", 0), ("0D", "fixed", 1)):
        assert service.publish_status(make_status("SITL", status, command_id=identifier, flight_type=mode))
    previous = service._terminal_path.read_bytes()
    service = _service(tmp_path)
    service.start = Mock()
    service.set_session_mode("sample")
    service.connect_temporary(url, "SITL")
    service.observe_vehicle(VehicleSnapshot(connected=True, onboard_available=True), "simulation")
    service._outbound = asyncio.Queue()
    identifier = "23bf26d6-f6b1-439f-af0d-81ddb7eb42a9"

    async def incoming():
        yield json.dumps({
            "type": "BROADCAST", "topic": command_topic("SITL"),
            "data": {"commandNo": "03", "type": 1, "clientNo": "SITL", "id": identifier},
        })

    def drain():
        sent = []

        async def send(raw):
            envelope = json.loads(raw)
            if envelope.get("done"):
                service.disconnect()
            else:
                sent.append(envelope["data"]["id"])

        service._outbound = asyncio.Queue()
        service._outbound.put_nowait({"done": True})
        asyncio.run(service._writer(Mock(send=send)))
        return sent

    asyncio.run(service._reader(incoming(), "SITL"))
    command = service._on_command.call_args.args[0]
    assert service.publish_status(make_status("SITL", "08", command_id="temporary", flight_type=1))
    service.disconnect()
    assert service.report_inspection_failure(command, "临时连接断开", interrupt=False)
    assert service._terminal_path.read_bytes() == previous
    service.connect_temporary(url, "OTHER")
    assert drain() == []
    service.connect_temporary(url, "SITL")
    assert drain() == ["temporary", identifier]
    assert service._terminal_path.read_bytes() == previous
    service.connect_temporary(url, "SITL")
    assert service.publish_status(make_status("SITL", "0D", command_id="next", flight_type=1))
    service.disconnect()
    service.connect(url, "SITL")
    assert drain() == ["field", "fixed"]
    assert json.loads(service._terminal_path.read_text()) == []
    service.connect_temporary(url, "SITL")
    assert drain() == ["next"]


@pytest.mark.parametrize("identifier", [None, "23bf26d6-f6b1-439f-af0d-81ddb7eb42a9"])
def test_late_failure_uses_received_origin_after_identical_station_reconnect(tmp_path, identifier):
    """同址同号、无 UUID 或重复 UUID 的收件，均不允许改写旧命令的回执去向。"""
    service = _service(tmp_path)
    service.start = Mock()
    service.set_session_mode("off")
    service.observe_vehicle(VehicleSnapshot(connected=True, onboard_available=True), "simulation")
    url = service.snapshot().url
    service._outbound = asyncio.Queue()

    async def incoming():
        data = {"commandNo": "03", "type": 1, "clientNo": "SITL"}
        if identifier:
            data["id"] = identifier
        yield json.dumps({"type": "BROADCAST", "topic": command_topic("SITL"), "data": data})

    for connect in (service.connect_temporary, service.connect) * 2:
        connect(url, "SITL")
        asyncio.run(service._reader(incoming(), "SITL"))
        service.disconnect()
    assert service._outbound.qsize() == 4
    assert service._on_command.call_count == (2 if identifier else 4)
    temporary, fixed = (call.args[0] for call in service._on_command.call_args_list[:2])
    assert service.report_inspection_failure(temporary, "临时站", interrupt=False)
    assert not service._terminal_path.exists()
    assert service.report_inspection_failure(fixed, "固定站", interrupt=False)
    assert [msg["data"]["data"]["reason"] for _, msg in service._temporary_events] == ["临时站"]
    assert [payload["data"]["reason"] for _, payload in json.loads(service._terminal_path.read_text())] == ["固定站"]


@pytest.mark.parametrize("handshake", [True, False])
def test_temporary_connection_never_retries_after_transport_loss(tmp_path, handshake):
    """监督器在一次握手失败或已建立的连接中断后停在原站点。"""
    service = _service(tmp_path)
    service.set_session_mode("off")
    idle = threading.Event()
    set_state = service._set_state

    def observe(state, detail, *, connected):
        set_state(state, detail, connected=connected)
        if state == "已断开" and not service.snapshot().desired_connected:
            idle.set()

    async def session(*args):
        if handshake:
            service._set_state("已连接", "", connected=True)
            return
        raise ConnectionError("测试站拒绝连接")

    service._set_state = observe
    service._run_session = AsyncMock(side_effect=session)
    service.connect_temporary("ws://127.0.0.1/ws", "TEMP")
    try:
        assert idle.wait(3)
        snapshot = service.snapshot()
        assert snapshot.client_no == "SITL" and not snapshot.connected and not snapshot.desired_connected
        service._run_session.assert_awaited_once()
    finally:
        assert service.stop()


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


def test_switch_rechecks_live_link_before_changing_media(tmp_path):
    """确认后握手才成功时不能无提示沿用刚连通的站点。"""
    service = _service(tmp_path)
    before = service.snapshot()
    service._set_state("已连接", "", connected=True)
    with pytest.raises(ValueError, match="上位机连接已变化"):
        service.set_session_mode("sample", expected_station=before)
    assert service.snapshot().connected and service._session_mode == "normal"
    service._media_reader.pause.assert_not_called()
    service.set_session_mode("sample", expected_station=service.snapshot())
    assert service.snapshot().connected and service._session_mode == "sample"
    service._media_reader.pause.assert_called_once()
