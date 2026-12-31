"""G3、G7 的 ground_station 确认和回票保护回归，使用内存队列，不启动 ROS 通信线程。"""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core.command_transport import CommandEndpoints, ServiceEndpoint
from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.models import FlightMode, MotionGuardMode
from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.upstream.mapping import parse_command
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import _close_window, _operational_snapshot, _window, _window_factory


@pytest.fixture
def editor(tmp_path):
    """使用同一份可控快照，观察真实的请求编码、增量队列与终态索引。"""
    window, ros = _window(_operational_snapshot(armed=True), factory=_window_factory(tmp_path))
    try:
        window._timer.stop()
        window._environment_active = True
        window._connection_mode = "hardware"
        client = GroundStationRosController(source_id=ros.source_id)
        client.snapshot = ros.snapshot
        client._session._generation = ros.connection_generation
        ros.request_waypoints = client.request_waypoints
        ros.results_after = client.results_after
        ros.wait_for_result = client.wait_for_result
        points = (Waypoint(1., 2., 1.15, 0.),)
        window.waypoints.replace_waypoints(points, "sample")
        window._refresh()
        assert window._availability.waypoint_send
        yield window, ros, client, points
    finally:
        _close_window(window)


@pytest.mark.parametrize("changed", [False, True], ids=["idle", "already-airborne"])
def test_g3_manual_takeoff_rechecks_after_confirmation(editor, changed):
    """确认期间已进入起飞模式时，不能再发一次起飞请求。"""
    window, ros, _, _ = editor
    ros.current_snapshot = _operational_snapshot(armed=False)
    window._refresh()
    assert window.operations.takeoff_button.isEnabled()
    observed = []

    def confirm(*args, **kwargs):
        """在模态确认返回前模拟遥测更新。"""
        if changed:
            ros.current_snapshot = replace(ros.current_snapshot, armed=True, active_mode=FlightMode.TAKEOFF)
            window._refresh()
        observed.append(window._availability.takeoff)
        return True

    window._confirm_action = confirm
    window.operations.takeoff_button.click()
    assert observed == [not changed]
    assert [name for name, _ in ros.calls] == ([] if changed else ["takeoff"])


@pytest.mark.parametrize("change", [
    "authority", "mode", "domain", "reconnect", "frame", "map", "profile", "tracking", "capability", "guard",
    "height", "01",
])
def test_g3_takeoff_binds_the_confirmed_intent(editor, change):
    """起飞确认期间插入 01 或改变配置、坐标和会话，最多只能执行原确认一次。"""
    window, ros, _, _ = editor
    ros.current_snapshot = replace(_operational_snapshot(armed=False), path_follow_available=True)
    window._refresh()
    path = change in ("tracking", "capability")
    if path:
        window.waypoints.mode_combo.setCurrentIndex(1)
    prompts = []

    def confirm(title, message, **_kwargs):
        """不刷新控件，确保提交前重新读取输入。"""
        assert ("路径跟随" if path else "轨迹跟踪") in message
        assert "运动保护仅监测（不干预）" in message
        prompts.append(title)
        if change == "01" and len(prompts) == 1:
            command = parse_command({"clientNo": "UAV01001", "commandNo": "01"}, "UAV01001")
            window._handle_upstream_command(command)
        elif change == "mode":
            window._connection_mode = "simulation"
        elif change == "domain":
            ros.domain_id = 99
        elif change == "reconnect":
            ros.connection_generation = 2
        elif change == "profile":
            window.waypoints.reference_combo.setCurrentIndex(0)
        elif change == "tracking":
            window.waypoints.mode_combo.setCurrentIndex(0)
        elif change == "guard":
            combo = window.waypoints.motion_guard_combo
            combo.setCurrentIndex(combo.findData(MotionGuardMode.ENFORCE))
        elif change == "capability":
            ros.current_snapshot = replace(ros.current_snapshot, path_follow_available=False)
        elif change == "height":
            window.operations.takeoff_altitude_input.setValue(1.9)
        elif change != "01":
            changed = {"authority": dict(control_authority=False), "frame": dict(navigation_frame="map"),
                       "map": dict(navigation_map="other")}
            ros.current_snapshot = replace(ros.current_snapshot, **changed[change])
        return True

    window._confirm_action = confirm
    window.operations.takeoff_button.click()
    assert prompts == ["确认起飞"]
    assert [name for name, _ in ros.calls] == (["takeoff"] if change == "01" else [])


@pytest.mark.parametrize("field", ["connection_generation", "lease_generation"])
def test_manual_landing_confirmation_expires_on_reconnect_but_can_be_reissued(editor, field):
    """同域重连时丢弃旧确认，新一轮人工 LAND 仍能立即执行。"""
    window, ros, _, _ = editor

    def reconnect(*args, **kwargs):
        """确认期间仅更换一项身份。"""
        setattr(ros, field, 2)
        return True

    window._confirm_action = reconnect
    assert window._land() is None and not ros.calls
    assert window._land() == 1 and ros.calls == [("land", None)]


@pytest.mark.parametrize("source", ["manual", "03"])
@pytest.mark.parametrize("switch", [False, True], ids=["same-frame", "odom-to-map"])
def test_g3_only_submit_confirmed_coordinates(editor, source, switch):
    """人工确认和 03 倒计时走不同路径，均不得把同一组数值从 odom 换成 map 提交。"""
    window, ros, client, points = editor
    prompts = []
    if source == "03":
        # 执行不含校准点的本地草稿，避免不支持 map 校准先于坐标核对拒绝请求。
        ros.current_snapshot = _operational_snapshot(armed=False)
        ros.request_takeoff = client.request_takeoff
        window._confirm_action = lambda *args, **kwargs: True
        command = parse_command({"clientNo": "UAV01001", "commandNo": "03", "type": 0}, "UAV01001")
        window._handle_upstream_command(command)
        takeoff = client._command_queue.get_nowait()
        assert takeoff.name == "takeoff"
        ros.current_snapshot = _operational_snapshot(armed=True)
        client._command_results.record(takeoff.ticket, "takeoff", True, "起飞完成")

    def confirm(title, text, **options):
        """只同意首次展示给用户的坐标系。"""
        prompts.append(text)
        if switch:
            ros.current_snapshot = replace(ros.current_snapshot, navigation_frame="map", navigation_map="other")
        # 操作员只同意首轮 odom 意图，拒绝任何二次确认。
        return len(prompts) == 1

    window._confirm_action = confirm
    if source == "03":
        window._refresh()
    else:
        ticket = window._send_waypoints(points)
        assert (ticket is None) == switch
    assert prompts and "odom" in prompts[0]
    if switch:
        if not client._command_queue.empty():
            pytest.fail(f"坐标变更后未经重新确认便入队 {client._command_queue.get_nowait().argument}")
    else:
        sent = client._command_queue.get_nowait()
        assert sent.name == "waypoints" and sent.argument["coordinate_frame"] == "odom"
        assert client._command_queue.empty()


@pytest.mark.parametrize("operation", ["takeoff", "waypoints"])
@pytest.mark.parametrize("change", ["before_enqueue", "after_enqueue", "unchanged"])
def test_g3_navigation_stays_bound_through_ros_submission(editor, operation, change):
    """在 GUI 已确认后切图，检查真实请求队列和替身服务收到的调用次数。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import ControlStatus, Waypoint as RosWaypoint
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand

    window, ros, client, points = editor
    ros.current_snapshot = _operational_snapshot(armed=operation == "waypoints")
    ros.lease_generation = 41
    ros.request_takeoff = client.request_takeoff
    window._confirm_action = lambda *args, **kwargs: True
    window._refresh()
    if change == "before_enqueue":
        client.snapshot = lambda: replace(ros.current_snapshot, navigation_frame="map", navigation_map="other")
    ticket = window._takeoff() if operation == "takeoff" else window._send_waypoints(points)
    if change == "before_enqueue":
        assert ticket is None and client._command_queue.empty()
        return
    assert ticket is not None
    client._state.update(ControlStatus(
        interface_version=INTERFACE_VERSION, lease_owner=client.source_id, lease_active=True,
        lease_generation=41, lease_client_instance=client._lease.client_instance,
        lease_grant_sequence=client._lease.next_sequence(),
        navigation_frame="odom", navigation_map="other" if change == "after_enqueue" else "",
    ))
    client.enable_control()
    received = []
    service = SimpleNamespace(service_is_ready=lambda: True, call_async=received.append)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    transport = client._command_transport(CommandEndpoints(
        node=SimpleNamespace(get_clock=lambda: clock), waypoint_type=RosWaypoint,
        flight=ServiceEndpoint(service, FlightCommand.Request),
        waypoints=ServiceEndpoint(service, ExecuteWaypoints.Request),
    ))
    transport.send_one()
    if change == "unchanged":
        assert len(received) == 1 and received[0].sequence == ticket
    else:
        assert not received
        result = client.wait_for_result(ticket, 0)
        assert result.final and not result.success and "地图" in result.message


def test_active_waypoint_identity_cannot_be_replaced_by_an_identical_ticket(editor):
    """同一票号、相同点数的旧任务不能标成刚刚提交的新任务。"""
    window, ros, client, points = editor
    ros.lease_generation = 41
    ros.current_snapshot = replace(ros.current_snapshot, lease_generation=41)
    window._confirm_action = lambda *args, **kwargs: True
    window._refresh()
    ticket = window._send_waypoints(points)
    assert ticket is not None and client._command_queue.get_nowait().lease_generation == 41
    status = replace(ros.current_snapshot, active_mode=FlightMode.WAYPOINT, waypoint_count=len(points),
                     active_command_sequence=ticket, active_command_source_id=ros.source_id,
                     active_command_lease_generation=41)
    assert window.waypoints.matches_task(status)
    assert not window.waypoints.matches_task(replace(status, active_command_lease_generation=40))
    assert not window.waypoints.matches_task(replace(status, active_command_source_id="other"))


@pytest.mark.parametrize("operation", ["takeoff", "waypoints", "land", "motion", "hover"])
@pytest.mark.parametrize("grant_changed", [False, True], ids=["reconnected", "reacquired"])
def test_confirmed_generation_expires_before_ros_enqueue(editor, operation, grant_changed):
    """GUI 复核与客户端入口之间换代，禁止把旧意图转交新连接或新持权期。"""
    window, ros, client, points = editor
    ros.current_snapshot = _operational_snapshot(armed=operation != "takeoff")
    ros.connection_generation = client.connection_generation
    ros.lease_generation = 41
    name = "adjust_velocity" if operation == "motion" else f"request_{operation}"
    request = getattr(client, name)
    observed = []

    def restart_before_call(*args, **kwargs):
        """模拟 GUI 复核与 ROS 方法入口之间发生换代。"""
        observed.append((kwargs["confirmed_generation"], kwargs["confirmed_lease_generation"]))
        if grant_changed:
            ros.lease_generation = 42
        else:
            client._session._generation += 1
            ros.connection_generation = client.connection_generation
        return request(*args, **kwargs)

    setattr(ros, name, restart_before_call)
    window._confirm_action = lambda *args, **kwargs: True
    window._refresh()
    if operation == "waypoints":
        ticket = window._send_waypoints(points)
    elif operation == "motion":
        ticket = window._send_motion(.1, 0., 0., 0.)
    elif operation == "hover":
        ticket = window._hover()
    else:
        ticket = window._takeoff() if operation == "takeoff" else window._land()
    assert ticket is None and observed == [(1, 41)]
    assert client._command_queue.empty()
    assert not window._pending_commands
    assert "持权代次" in window.activity_banner.message_label.text()


@pytest.mark.parametrize("operation", ["takeoff", "waypoints", "land"])
def test_simulation_uses_confirmed_authority_and_navigation(editor, operation):
    """仿真免弹窗仍须绑定本次连接、授权与导航。"""
    window, ros, _, points = editor
    window._connection_mode = "simulation"
    ros.current_snapshot = _operational_snapshot(armed=operation != "takeoff")
    options = {}
    setattr(ros, f"request_{operation}", lambda *args, **kwargs: options.update(kwargs) or 9)
    window._refresh()
    if operation == "waypoints":
        ticket = window._send_waypoints(points)
    else:
        ticket = window._takeoff() if operation == "takeoff" else window._land()
    assert ticket == 9
    expected = {"confirmed_generation": 1, "confirmed_lease_generation": 41}
    if operation != "land":
        expected["confirmed_navigation"] = ("odom", "")
        expected["motion_guard"] = MotionGuardMode.MONITOR
    assert options == expected


@pytest.mark.parametrize(("later", "command"), [(511, "motion"), (512, "motion"), (513, "motion"), (512, "hover")])
def test_g7_current_ticket_closes_even_if_progress_evicts_terminal(editor, later, command):
    """跨越 512 条增量的边界后，索引仍能证明当前票据已结束。"""
    window, ros, client, points = editor
    window._confirm_action = lambda *args, **kwargs: True
    ticket = window._send_waypoints(points)
    assert ticket is not None and window._waypoint_running
    client._command_results.record(ticket, "waypoints", True, "done", True, 1, 1)
    for i in range(later):
        client._command_results.record(100 + i, command, True, "update", final=command == "hover")
    assert client.wait_for_result(ticket, 0).final
    queried = []

    def lookup(number, timeout, require_final=True):
        """只有增量缺口才能触发按票核对。"""
        queried.append(number)
        return client.wait_for_result(number, timeout, require_final)

    ros.wait_for_result = lookup
    window._refresh()
    window._refresh()
    assert window._last_result_sequence == 1 + later
    assert not window._waypoint_running
    assert window._availability.waypoint_send
    assert queried == ([ticket] if later >= 512 else [])
    assert sum(name == "result" and item.ticket == ticket for name, item in window._upstream.calls) == 1


def test_g7_gap_never_uses_a_superseded_ticket_for_an_unknown_request(editor):
    """旧票已终结、新票仍未知，首次缺口仅核对一次当前票，迟到回执仍可结束。"""
    window, ros, client, _ = editor
    ros.request_land = client.request_land
    window._confirm_action = lambda *args, **kwargs: True
    old, current = window._land(), window._land()
    assert old != current and window._pending_commands == {"land"}
    client._command_results.record(old, "land", False, "旧票已拒绝")
    for i in range(512):
        client._command_results.record(100 + i, "motion", True, "progress", False)
    queried = []

    def lookup(number, timeout, require_final=True):
        """未知票没有终态，禁止拿先前一轮的记录代替。"""
        queried.append(number)
        return client.wait_for_result(number, timeout, require_final)

    ros.wait_for_result = lookup
    window._refresh()
    window._refresh()
    assert queried == [current]
    assert window._pending_commands == {"land"} and window.operations.land_button.isEnabled()
    client._command_results.record(current, "land", True, "本次完成")
    window._refresh()
    assert not window._pending_commands
    tickets = [item.ticket for name, item in window._upstream.calls if name == "result" and item.command == "land"]
    assert tickets == [current]
