"""C、D、G1 的回归。真实收件、ground_station 主窗和投影器仅接收内存报文及替身回执。"""

import asyncio
import json
from concurrent.futures import Future
from dataclasses import replace
from types import SimpleNamespace
from uuid import uuid4

import pytest

from ground_station_core.command_results import CommandResults, poll_services
from ground_station_core.connection_workflow import StationSource
from ground_station_core.models import CommandRequest, CommandResult, FlightMode
from ground_station_core.process_manager import CleanupReport
from ground_station_core.upstream.service import UpstreamCommunicationService
from tests.support.qt import _close_window, _operational_snapshot, _window, _window_factory


# 将站点地址与编号分别改变，避免单独遗漏其中一项。
STATION_A = ("ws://a.invalid/ws", "UAV01001")
STATION_B = ("ws://b.invalid/ws", "UAV02002")
# 临时与常规站故意复用地址、编号和飞行环境。
LOOPBACK = ("ws://127.0.0.1:1/ws", "UAV01001")
# 与适配副本中的两个纯校准点区分，原巡检点应保留点号和照片号。
STAGED_POINT = {"index": 23, "x": 1, "y": 0, "z": 1, "forwardAngle": 0, "cameraAngle": 0, "photoNo": "23"}


def _switch(service, station):
    """沿用正式切站入口，握手完成由替身通知。"""
    service.connect(*station)
    service._set_state("已连接", "离线回放", connected=True)
    snapshot = service.snapshot()
    assert (snapshot.url, snapshot.client_no) == station


def _events(service, flight_type=0):
    """读取尚未发出的事件，保留顺序、目标和命令身份。"""
    events = []
    for url, envelope in service._pending_events:
        data = envelope["data"]
        assert data["type"] == flight_type
        assert envelope["topic"] == f"drone/{data['clientNo']}/status"
        events.append((data["uavStatus"], url, data["clientNo"], data.get("id")))
    return events


@pytest.fixture
def connected(tmp_path, monkeypatch):
    """用内存收件箱控制 A 站命令在 Qt 的交付时机。"""
    window, ros = _window(_operational_snapshot(armed=False), factory=_window_factory(tmp_path))
    inbox = []
    service = UpstreamCommunicationService(
        event_log=window.event_log, on_command=inbox.append,
        auto_connect=False, config_path=tmp_path / "server.json",
    )
    monkeypatch.setattr(service, "start", lambda: None)
    window._upstream = service
    window._timer.stop()
    window._environment_active = True
    window._connection_mode = "hardware"
    window._confirm_action = lambda *args, **kwargs: True

    def receive(number, before_delivery=None, **fields):
        """先跑真实解析，再同步投递到窗口，避免网络线程吞掉窗口异常。"""
        client = service.snapshot().client_no
        uid = fields.pop("id", str(uuid4()))
        data = dict(commandNo=number, clientNo=client, **fields)
        if uid is not None:
            data["id"] = uid

        async def incoming():
            """保留正式收件和事件投递顺序。"""
            yield json.dumps({"type": "BROADCAST", "topic": f"drone/{client}/command", "data": data})

        service._outbound = asyncio.Queue()
        asyncio.run(service._reader(incoming(), client))
        if number in {"01", "03", "06"}:
            # 必须确认收到了执行命令，丢包不能算作正确拒绝。
            ack = service._outbound.get_nowait()["data"]
            assert ack["commandNo"] == number
            if uid is None:
                assert "id" not in ack
            else:
                assert ack["id"] == uid
        if before_delivery:
            before_delivery()
        for command in inbox:
            window._handle_upstream_command(command)
        inbox.clear()
        return uid

    try:
        _switch(service, STATION_A)
        window._refresh()
        yield window, ros, service, receive
    finally:
        _close_window(window)


@pytest.fixture
def staged(connected):
    """在 A 站接收完整 02，确认可执行副本已包含原业务点号。"""
    window, ros, _, receive = connected
    receive("02", taskPoints=[STAGED_POINT])
    assert window._upstream_route.point_indexes == (23, 0, 0)
    assert not ros.calls
    return connected


@pytest.fixture
def temporary(connected):
    """同一地址先作为固定站，再由临时站收件，断线后恢复固定站。"""
    window, _, service, _ = connected
    window._connection_mode = "simulation"
    service.set_session_mode("sample")
    _switch(service, LOOPBACK)
    service.disconnect()
    service.connect_temporary(*LOOPBACK)
    service._set_state("已连接", "离线回放", connected=True)
    window._refresh()
    return connected


@pytest.mark.parametrize("number", ["02", "03"])
@pytest.mark.parametrize("reconnect", [False, True])
def test_departed_temporary_station_cannot_submit_queued_commands(temporary, number, reconnect):
    """临时命令投递前断线，即便同址固定站上线也不可执行，失败只归临时站。"""
    window, ros, service, receive = temporary
    if number == "03":
        receive("02", type=1, taskPoints=[STAGED_POINT])

    def leave():
        service.disconnect()
        if reconnect:
            _switch(service, LOOPBACK)

    fields = {"taskPoints": [STAGED_POINT]} if number == "02" else {}
    uid = receive(number, type=1, before_delivery=leave, **fields)
    assert not ros.calls and window._task.inspection.command is None
    assert not service._pending_events and not service._terminal_path.exists()
    assert [(msg["data"]["uavStatus"], msg["data"]["id"]) for _, msg in service._temporary_events] == [("0D", uid)]
    assert "上位机" in window.activity_banner.message_label.text()


def test_same_address_fixed_station_cannot_claim_temporary_route(temporary):
    """不同种类的同址站点不能认领或撤销旧 02，同种站点重连仍可继续。"""
    window, ros, service, receive = temporary
    receive("02", type=1, taskPoints=[STAGED_POINT])
    previous = window._task.inspection.command
    _switch(service, LOOPBACK)
    receive("02", type=1, taskPoints=[])
    uid = receive("03", type=1)
    assert not ros.calls and window._task.inspection.command is previous
    service.disconnect()
    service.connect_temporary(*LOOPBACK)
    service._set_state("已连接", "离线回放", connected=True)
    receive("03", type=1, id=uid)
    assert [name for name, _ in ros.calls] == ["takeoff"]
    assert window._upstream_sequence.plan.origin == previous.origin
    assert previous.origin.temporary


def test_queued_invalid_route_revokes_only_its_original_station(temporary):
    """旧站无效 02 已产生 0D，投递期间切回固定站也不能让旧航线在重连后复活。"""
    window, ros, service, receive = temporary
    previous = receive("02", type=1, taskPoints=[STAGED_POINT])
    rejected = receive("02", type=1, taskPoints=[], before_delivery=lambda: _switch(service, LOOPBACK))
    assert not ros.calls and window._task.inspection.command is None
    assert window._upstream_route is None
    assert not service._pending_events
    assert [msg["data"]["id"] for _, msg in service._temporary_events] == [rejected, previous]


@pytest.mark.parametrize("with_route", [True, False])
@pytest.mark.parametrize("previous_error", [True, False])
def test_queued_execution_uses_departed_source_for_failure(connected, with_route, previous_error):
    """迟到的 03 只按旧会话的 02 或本地草稿结算，不能读取新源留下的航线错误。"""
    window, ros, service, receive = connected
    primary = window._primary
    if previous_error:
        list(primary.task.adaptation_failed("原站航线无效"))
    window._workflow.cleanup_finished()
    isolated = type(ros)(window.event_log, ros.current_snapshot)
    isolated.id = "isolated-a"
    window._workflow.bind_source(StationSource(isolated, window._environment), window.preview.bind_source)
    window._environment_active = True
    window._connection_mode = "simulation"
    service.set_session_mode("sample")
    window._refresh()
    if with_route:
        route_id = receive("02", type=1, taskPoints=[STAGED_POINT])
        assert window._task.inspection.command.command_id == route_id

    def leave():
        window._workflow.cleanup_finished()
        window._finish_task_session("会话终止", "旧会话已结束")
        window._workflow.bind_source(primary, window.preview.bind_source)
        service.set_session_mode("normal")
        _switch(service, STATION_B)

    execution_id = receive("03", type=1, before_delivery=leave)
    assert not ros.calls and not isolated.calls
    assert _events(service, 1) == [("0D", *STATION_A, route_id if with_route else execution_id)]


@pytest.mark.parametrize("case", ["empty", "out-of-float-range"])
def test_invalid_replacement_prevents_stale_execution(staged, case):
    """C：同源新 UUID 的 02 在解析时失败，后续 03 不得回退到旧副本或表格。"""
    window, ros, service, receive = staged
    previous = window._task.inspection.command
    displayed = window.waypoints.waypoints
    points = [] if case == "empty" else [dict(previous.raw_payload["taskPoints"][0], x=10**400)]
    rejected = receive("02", taskPoints=points)
    # 被替换的上一轮是否另行终结，不影响本次无效 02 自身的唯一回执。
    reports = [event for event in _events(service) if event[-1] == rejected]
    assert reports == [("0D", *STATION_A, rejected)]
    receive("03")
    assert not ros.calls, window._upstream_sequence
    assert window._upstream_sequence is None
    assert window._upstream_route is None and window.waypoints.waypoints == displayed
    assert "重新下发 02" in window.activity_banner.message_label.text()
    assert [event[-1] for event in _events(service)].count(previous.command_id) == 1
    receive("02", taskPoints=previous.raw_payload["taskPoints"])
    receive("03")
    assert [name for name, _ in ros.calls] == ["takeoff"]


@pytest.mark.parametrize("case", ["duplicate", "metadata", "mode", "other-station", "in-flight"])
def test_invalid_replacement_preserves_unrelated_or_running_route(staged, case):
    """C：无关报文、重传和在途巡检不属于待替换的同源 02。"""
    window, ros, service, receive = staged
    previous = window._task.inspection.command
    fields = {}
    if case == "duplicate":
        fields["id"] = previous.command_id.upper()
    elif case == "metadata":
        fields["id"] = "invalid"
    elif case == "mode":
        fields["type"] = 1
    elif case == "other-station":
        _switch(service, (STATION_B[0], STATION_A[1]))
    else:
        receive("03")
    rejected = receive("02", taskPoints=[], **fields)
    if case == "other-station":
        _switch(service, STATION_A)
    if case != "in-flight":
        receive("03")
    assert [name for name, _ in ros.calls] == ["takeoff"]
    assert window._upstream_sequence.ticket == 1
    assert window._upstream_sequence.plan.staged_command_id == previous.command_id
    expected = [rejected] if case in {"other-station", "in-flight"} else []
    assert [event[-1] for event in _events(service)] == expected


@pytest.mark.parametrize("station", [
    (STATION_B[0], STATION_A[1]), (STATION_A[0], STATION_B[1]), STATION_B,
], ids=["url", "client", "both"])
def test_other_station_cannot_launch_staged_route(staged, station):
    """G1：新站的 03 不能使用上一站的 02。"""
    window, ros, service, receive = staged
    _switch(service, station)
    receive("03")
    assert not ros.calls, window._upstream_sequence
    assert window._upstream_sequence is None
    assert not _events(service)
    _switch(service, STATION_A)
    receive("03")
    assert [name for name, _ in ros.calls] == ["takeoff"]


def test_same_uuid_at_another_address_has_independent_delivery(staged):
    """G1：同编号的另一地址可独立使用相同 UUID，晚到失败不能改投新站。"""
    window, ros, service, receive = staged
    previous = window._task.inspection.command
    other = STATION_B[0], STATION_A[1]
    _switch(service, other)
    receive("02", id=previous.command_id, taskPoints=previous.raw_payload["taskPoints"])
    uid = receive("03")
    assert [name for name, _ in ros.calls] == ["takeoff"]
    _switch(service, STATION_A)
    ros.results.append(CommandResult(1, 1, "takeoff", False, "未受理"))
    window._refresh()
    assert _events(service) == [("0D", *STATION_A, previous.command_id), ("0D", *other, uid)]


def test_switch_after_receipt_before_delivery_cannot_launch(staged):
    """G1：已确认收到的旧站 03 在 Qt 排队时切站，只能向原站报告未执行。"""
    window, ros, service, receive = staged
    uid = receive("03", before_delivery=lambda: _switch(service, STATION_B))
    assert not ros.calls and window._upstream_sequence is None
    assert _events(service) == [("0D", *STATION_A, uid)]


@pytest.mark.parametrize("changed", ["id", "connection_generation", "lease_generation"])
def test_queued_execution_cannot_use_a_new_authorization(staged, changed):
    """同址、同客户端和同域也不能将旧命令交给重开的仿真或重新持权的控制器。"""
    window, ros, service, receive = staged
    identity = window._task.inspection.command.received_session
    assert identity and identity.authorized
    new = "new-simulation" if changed == "id" else getattr(ros, changed) + 1
    uid = receive("03", before_delivery=lambda: setattr(ros, changed, new))
    assert not ros.calls and window._upstream_sequence is None
    assert _events(service) == [("0D", *STATION_A, uid)]
    window._refresh()
    receive("03", id=uid)
    assert not ros.calls and _events(service) == [("0D", *STATION_A, uid)]


def test_new_grant_before_receipt_ends_the_staged_route_once(staged):
    """失权重获先于 03 收件时，沿用 02 的身份结算并阻止旧表复飞。"""
    window, ros, service, receive = staged
    uid = window._task.inspection.command.command_id
    ros.lease_generation += 1
    window._refresh()
    receive("03")
    assert _events(service) == [("0D", *STATION_A, uid)]
    assert not ros.calls and window._task.inspection.command is None


def test_grant_changes_between_dispatch_and_recheck(staged, monkeypatch):
    """即便取过快照后持权马上变化，也不能在下一次读取时把旧 03 重新绑定。"""
    window, ros, service, receive = staged
    original = ros.command_context

    def change_after_read():
        result = original()
        ros.lease_generation += 1
        monkeypatch.setattr(ros, "command_context", original)
        return result

    monkeypatch.setattr(ros, "command_context", change_after_read)
    uid = receive("03")
    assert not ros.calls and window._upstream_sequence is None
    assert _events(service) == [("0D", *STATION_A, uid)]


@pytest.mark.parametrize("number", ["02", "03"])
def test_cleanup_cannot_discard_acknowledged_commands(staged, number):
    window, ros, service, receive = staged
    try:
        point = {"index": 1, "x": 1, "y": 0, "z": 1, "forwardAngle": 0, "cameraAngle": 0, "photoNo": "A"}
        requests = {"taskPoints": [point]} if number == "02" else {}
        uid = receive(number, before_delivery=lambda: setattr(window, "_cleanup_thread", object()), **requests)
        assert not ros.calls and window._upstream_sequence is None
        assert _events(service) == [("0D", *STATION_A, uid)]
    finally:
        window._cleanup_thread = None


@pytest.mark.parametrize("number", ["01", "03", "06"])
def test_switch_during_upstream_countdown_cancels_unsent_command(staged, number):
    """G3：收件后进入倒计时的动作在切站时取消，已经提交的动作另按 G1 追踪。"""
    window, ros, service, receive = staged
    ros.current_snapshot = _operational_snapshot(armed=number == "06")

    def switch(*args, **kwargs):
        """模拟倒计时中由面板切换连接。"""
        _switch(service, STATION_B)
        return True

    window._confirm_action = switch
    uid = receive(number)
    assert not ros.calls and window._upstream_sequence is None
    assert _events(service) == ([("0D", *STATION_A, uid)] if number == "03" else [])


@pytest.mark.parametrize("kind", ["same-id", "new-id", "legacy"])
def test_takeoff_acknowledges_duplicates_without_reentry(staged, kind):
    """G2：每帧均确认，未决票禁止重入，落地后仅接受新指令。"""
    window, ros, _, receive = staged
    uid = None if kind == "legacy" else str(uuid4())
    repeated = str(uuid4()) if kind == "new-id" else uid
    prompts = []
    window._confirm_action = lambda title, *args, **kwargs: not prompts.append(title)
    receive("01", id=uid)
    receive("01", id=repeated)
    assert prompts == ["确认起飞"]
    assert [name for name, _ in ros.calls] == ["takeoff"]
    ros.current_snapshot = _operational_snapshot(armed=True)
    ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
    window._refresh()
    receive("06")
    receive("06")
    assert [name for name, _ in ros.calls] == ["takeoff", "land", "land"]
    ros.current_snapshot = _operational_snapshot(armed=False)
    ros.results.append(CommandResult(2, 3, "land", True, "降落完成"))
    window._refresh()
    receive("01", id=str(uuid4()) if kind == "new-id" else uid)
    expected = 1 if kind == "same-id" else 2
    assert prompts.count("确认起飞") == expected
    assert [name for name, _ in ros.calls].count("takeoff") == expected


def test_unusable_replacement_from_other_station_does_not_revoke_route(staged, monkeypatch):
    """G1：不同来源的 02 通过字段检查后仍可能在适配阶段失败。"""
    window, ros, service, receive = staged
    previous = window._task.inspection.command
    _switch(service, STATION_B)

    def reject(*args, **kwargs):
        """模拟缺少原始点号。"""
        raise ValueError("无法适配")

    monkeypatch.setattr("ground_station_core.qt_ui.main_window.adapt_route", reject)
    uid = receive("02", taskPoints=previous.raw_payload["taskPoints"])
    _switch(service, STATION_A)
    receive("03")
    assert [name for name, _ in ros.calls] == ["takeoff"]
    assert _events(service) == [("0D", *STATION_B, uid)]


@pytest.fixture
def launched(staged, request):
    """正对照：同源 03 必须走到替身起飞请求，后续复用同一票据。"""
    window, ros, service, receive = staged
    uid = receive("03") if getattr(request, "param", True) else receive("03", id=None)
    assert [name for name, _ in ros.calls] == ["takeoff"]
    ros.current_snapshot = _operational_snapshot(armed=True)
    ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
    return window, ros, service, uid


def test_rejected_waypoints_keep_airborne_state_and_manual_land_visible(launched):
    """D：业务失败与悬停同时可见，人工降落仍可用。是否自动降落另行决策。"""
    window, ros, service, uid = launched
    window._refresh()
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints"]
    ros.results.append(CommandResult(2, 2, "waypoints", False, "校准服务不可用"))
    for _ in range(5):
        window._refresh()
    assert _events(service) == [("0D", *STATION_A, uid)]
    assert [name for name, _ in ros.calls].count("waypoints") == 1
    assert "校准服务不可用" in window.activity_banner.message_label.text()
    assert "请人工核对" in window.activity_banner.message_label.text()
    assert f"持权 {ros.source_id}" in window.activity_banner.message_label.text()
    assert window.mode_badge.value_label.text() == FlightMode.HOVER.value
    assert window.operations.land_button.isVisible() and window.operations.land_button.isEnabled()
    before = len(ros.calls)
    window.operations.land_button.click()
    assert ros.calls[before:] == [("land", None)]


def test_uncertain_waypoint_submission_waits_for_authoritative_result(launched):
    """D：服务超时只提示待核对，原票保留，迟到拒绝才产生唯一 0D。"""
    window, ros, service, uid = launched
    window._refresh()
    results = CommandResults(ros.event_log)
    results.record(1, "takeoff", True, "起飞完成")
    ros.results_after = results.results_after
    request = CommandRequest(2, "waypoints")
    results.submitted(request, ros.source_id)
    future = Future()
    pending = {2: (future, request, 0.)}
    for _ in range(3):
        poll_services(pending, results.service_result)
        window._refresh()
    assert not _events(service)
    assert window._upstream_sequence.ticket == 2
    assert window._waypoint_running and window._pending_commands == {"waypoints"}
    assert not window.waypoints.send_button.isEnabled() and window.operations.land_button.isEnabled()
    banner = window.activity_banner.message_label.text()
    assert "结果未知" in banner and "核对机载进度" in banner
    assert FlightMode.HOVER.value in banner and f"持权 {ros.source_id}" in banner
    future.set_result(SimpleNamespace(accepted=False, message="已拒绝"))
    poll_services(pending, results.service_result)
    window._refresh()
    assert _events(service) == [("0D", *STATION_A, uid)]
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints"]
    assert not window._waypoint_running


@pytest.mark.parametrize(("mode", "owner", "hint"), [
    (FlightMode.FAILSAFE, "qt-test", "核对机载保护"),
    (FlightMode.IDLE, "qt-test", "核对人工接管"),
    (FlightMode.KEYBOARD, "qt-test", "核对人工接管"),
    (FlightMode.HOVER, "other", "确认接管方"),
])
def test_airborne_interruption_shows_current_authority_without_sending_land(launched, mode, owner, hint):
    """D：保护、外部切模、手动飞行和失权分别显示核对事项，迟到回执不夺回控制。"""
    window, ros, service, uid = launched
    window._refresh()
    ros.current_snapshot = replace(
        ros.current_snapshot, active_mode=mode, lease_owner=owner, control_authority=owner == ros.source_id,
        failsafe_reason="飞控模式被外部切换" if mode is FlightMode.IDLE else "",
    )
    window._refresh()
    ros.results.append(CommandResult(2, 2, "waypoints", True, "迟到成功"))
    window._refresh()
    assert _events(service) == [("0D", *STATION_A, uid)]
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints"]
    assert not window._waypoint_running and window._upstream_sequence is None
    banner = window.activity_banner.message_label.text()
    assert mode.value in banner and f"持权 {owner}" in banner and hint in banner


@pytest.mark.parametrize("switch_at", ["reconnect", "before_waypoints", "before_landing_result"])
@pytest.mark.parametrize("launched", [True, False], indirect=True, ids=["uuid", "legacy"])
def test_late_events_keep_the_executing_station(launched, switch_at):
    """G1：07 与迟到的 09/08 须归属接收 03 的站，含同址重连对照。"""
    window, ros, service, uid = launched
    if switch_at == "reconnect":
        _switch(service, STATION_A)
    elif switch_at == "before_waypoints":
        _switch(service, STATION_B)
    window._refresh()
    ros.results.append(CommandResult(2, 2, "waypoints", True, "巡检完成"))
    window._refresh()
    assert [name for name, _ in ros.calls] == ["takeoff", "waypoints", "land"]
    if switch_at == "before_landing_result":
        _switch(service, STATION_B)
    ros.current_snapshot = _operational_snapshot(armed=False)
    ros.results.append(CommandResult(3, 3, "land", True, "降落完成"))
    window._refresh()
    media = {
        "mission_sequence": 2, "lease_generation": ros.lease_generation,
        "metadata": {"source_id": ros.source_id}, "state": "ready", "variant": "experiment",
    }
    service._observe_ground_media((
        dict(media, kind="image", waypoint_index=1, photo_no="23", ftp_path="/round/23.jpg"),
        dict(media, kind="video", ftp_path="/round/mission.mp4"),
    ), "")
    assert _events(service) == [(status, *STATION_A, uid) for status in ("07", "09", "08")]


def test_shutdown_settles_reliable_landing_received_during_cleanup(launched, monkeypatch):
    """退出期间送达的最终票仍能交付，不能先按退出生成 0D。"""
    window, ros, service, uid = launched
    window._refresh()
    ros.results.append(CommandResult(2, 2, "waypoints", True, "巡检完成"))
    window._refresh()
    assert ros.calls[-1][0] == "land"
    media = {
        "mission_sequence": 2, "lease_generation": ros.lease_generation,
        "metadata": {"source_id": ros.source_id}, "state": "ready", "variant": "experiment",
    }
    service._observe_ground_media((
        dict(media, kind="image", waypoint_index=1, photo_no="23", ftp_path="/round/23.jpg"),
        dict(media, kind="video", ftp_path="/round/mission.mp4"),
    ), "")

    def finish_landing():
        ros.current_snapshot = _operational_snapshot(armed=False)
        ros.results.append(CommandResult(3, 3, "land", True, "降落完成"))
        return CleanupReport()

    monkeypatch.setattr(window._environment, "cleanup", finish_landing)
    assert window.finalize_process_exit().success
    assert window.finalize_process_exit().success
    assert _events(service) == [(status, *STATION_A, uid) for status in ("09", "07", "08")]
