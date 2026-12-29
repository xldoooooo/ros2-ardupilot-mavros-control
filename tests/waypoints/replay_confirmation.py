"""G3、G7：只运行旧窗及地面客户端的内存队列，不启动 ROS 通信线程。"""

from dataclasses import replace

import pytest

from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import _close_window, _operational_snapshot, _window, _window_factory


@pytest.fixture
def editor(tmp_path):
    """使用同一份可控快照，观察真实的请求编码、增量队列与终态索引。"""
    window, ros = _window(_operational_snapshot(armed=True), factory=_window_factory(tmp_path, legacy=True))
    try:
        window._timer.stop()
        window._environment_active = True
        window._connection_mode = "hardware"
        client = GroundStationRosController(source_id=ros.source_id)
        client.snapshot = ros.snapshot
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


@pytest.mark.parametrize("switch", [False, True], ids=["same-frame", "odom-to-map"])
def test_g3_only_submit_confirmed_coordinates(editor, switch):
    """确认期间切图不能将已确认的 odom 数值直接当成 map 航点。"""
    window, ros, client, points = editor
    prompts = []

    def confirm(title, text, **options):
        prompts.append(text)
        if switch:
            ros.current_snapshot = replace(ros.current_snapshot, navigation_frame="map", navigation_map="other")
        # 操作员只同意首轮 odom 意图，拒绝任何二次确认。
        return len(prompts) == 1

    window._confirm_action = confirm
    ticket = window._send_waypoints(points)
    assert prompts and "odom" in prompts[0]
    if switch:
        if not client._command_queue.empty():
            pytest.fail(f"坐标变更后未经重新确认便入队 {client._command_queue.get_nowait().argument}")
        assert ticket is None
    else:
        assert ticket is not None
        assert client._command_queue.get_nowait().argument["coordinate_frame"] == "odom"
        assert client._command_queue.empty()


@pytest.mark.parametrize("later", [511, 512, 513])
def test_g7_current_ticket_closes_even_if_progress_evicts_terminal(editor, later):
    """跨越 512 条增量的边界后，索引仍能证明当前票据已结束。"""
    window, _, client, points = editor
    window._confirm_action = lambda *args, **kwargs: True
    ticket = window._send_waypoints(points)
    assert ticket is not None and window._waypoint_running
    client._emit_result(ticket, "waypoints", True, "done", True, 1, 1)
    for i in range(later):
        client._emit_result(100 + i, "motion", True, "update", False)
    assert client.wait_for_result(ticket, 0).final
    window._refresh()
    window._refresh()
    assert window._last_result_sequence == 1 + later
    assert not window._waypoint_running
    assert window._availability.waypoint_send
