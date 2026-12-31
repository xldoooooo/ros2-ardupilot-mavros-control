"""验证三校准适配、业务映射及配置失败/手动编辑后的 03 隔离。"""

from dataclasses import replace

import pytest

from ground_station_core.models import CommandResult
from ground_station_core.upstream.mapping import parse_command
from ground_station_core.upstream.route_adapter import adapt_route
from ground_station_core.waypoint_io import Waypoint
from tests.support.qt import _close_window, _connect_simulation, _operational_snapshot


def _task():
    """非连续业务点号用于区分列表首点和协议 index。"""
    return parse_command({
        "clientNo": "UAV01001", "commandNo": "02", "type": 1, "routId": "pending-id",
        "taskPoints": [
            {"index": 41, "x": 0, "y": 0, "z": 1, "forwardAngle": 90,
             "cameraAngle": 0, "photoNo": "photo-A"},
            {"index": 99, "x": 6, "y": 0, "z": 1, "forwardAngle": 0,
             "cameraAngle": 0, "photoNo": "photo-B"},
        ],
    }, "UAV01001")


def _execute():
    """03 本身不携带业务航点。"""
    return parse_command({"clientNo": "UAV01001", "commandNo": "03", "type": 1}, "UAV01001")


def test_default_route_preserves_business_identity_and_original_points():
    """首点附加校准，插入固定纯校准点，原业务坐标和照片不变。"""
    task = _task()
    route = adapt_route(task.waypoints, task.point_indexes, task.photo_nos, "unknown")
    assert route.waypoints[0] == task.waypoints[0]._replace(is_calibration=True, calibration_tag_id=7)
    assert route.waypoints[1] == Waypoint(5.84, 0., 0.8, 0., False, True, 8, True)
    assert route.waypoints[2] == Waypoint(20.03, 0., 0.8, 0., False, True, 1, True)
    assert route.waypoints[3] == task.waypoints[1]
    assert route.point_indexes == (41, 0, 0, 99)
    assert route.photo_nos == ("photo-A", "", "", "photo-B")
    assert not task.waypoints[0].is_calibration
    assert adapt_route(task.waypoints, task.point_indexes, task.photo_nos) == route


def test_dedicated_profile_inserts_plain_and_inspection_points_in_file_order(tmp_path):
    """多个航线共用配置，前后插入只引用原始业务点号。"""
    (tmp_path / "default.yaml").write_text("name: default\n", encoding="utf-8")
    (tmp_path / "workshop.yaml").write_text("""
name: workshop
route_ids: [A, B]
point_overrides:
  - point_index: 41
    is_inspection: false
insert_points:
  - after_point: first
    position: [1, 0, 1]
  - after_point: first
    position: [2, 0, 1]
    is_inspection: true
    point_index: 50
    photo_no: new-photo
  - before_point: 99
    position: [3, 0, 1]
""", encoding="utf-8")
    task = _task()
    route = adapt_route(task.waypoints, task.point_indexes, task.photo_nos, "B", directory=tmp_path)
    assert route.name == "workshop"
    assert [point.x for point in route.waypoints] == [0, 1, 2, 3, 6]
    assert [point.is_inspection for point in route.waypoints] == [False, False, True, False, True]
    assert route.point_indexes == (41, 0, 50, 0, 99)
    assert route.photo_nos == ("photo-A", "", "new-photo", "", "photo-B")
    previous = route.profile_version
    (tmp_path / "workshop.yaml").write_text("name: next\nroute_ids: [B]\n", encoding="utf-8")
    updated = adapt_route(task.waypoints, task.point_indexes, task.photo_nos, "B", directory=tmp_path)
    assert previous and previous == route.profile_version != updated.profile_version
    assert route.name == "workshop" and updated.point_indexes == task.point_indexes


def test_new_adaptation_failure_prevents_old_route_execution(monkeypatch, make_window):
    """新 02 适配失败后保留旧表供查看，但 03 不得执行旧任务。"""
    window, ros = make_window(_operational_snapshot(armed=False))
    try:
        _connect_simulation(window)
        window._handle_upstream_command(_task())
        assert window._upstream_route is not None

        def fail(*args, **kwargs):
            """模拟现场 YAML 引用了不存在的原始点号。"""
            raise ValueError("航线适配失败：不存在的原始点号 123")

        monkeypatch.setattr(f"{type(window).__module__}.adapt_route", fail)
        window._handle_upstream_command(_task())
        before = list(ros.calls)
        window._handle_upstream_command(_execute())
        assert ros.calls == before
        assert window._upstream_route is None
        assert "不存在的原始点号" in window.activity_banner.message_label.text()
    finally:
        _close_window(window)


def test_upstream_03_uses_frozen_route_and_edit_requires_new_02(make_window):
    """03 显示并执行同一完整副本；编辑后禁止用重新编号回报业务结果。"""
    window, ros = make_window(_operational_snapshot(armed=False))
    try:
        _connect_simulation(window)
        window._handle_upstream_command(_task())
        assert len(window.waypoints.waypoints) == 2
        window._handle_upstream_command(_execute())
        sequence = window._upstream_sequence
        assert sequence is not None
        assert len(sequence.plan.waypoints) == 4
        assert sequence.plan.point_indexes == (41, 0, 0, 99)
        assert sequence.plan.photo_nos == ("photo-A", "", "", "photo-B")
        assert window.waypoints.waypoints == sequence.plan.waypoints
        window._abort_upstream_sequence("测试编辑")
        window._task.discard("takeoff")
        ros.current_snapshot = replace(ros.current_snapshot, armed=False)
        window._refresh()
        window.waypoints._edit_waypoint_attribute(0, "calibration_tag_id", 2)
        before = list(ros.calls)
        window._handle_upstream_command(_execute())
        assert ros.calls == before
        assert "映射已失效" in window.activity_banner.message_label.text()
        window._handle_upstream_command(_task())
        assert not window._upstream_route_error
    finally:
        _close_window(window)


@pytest.mark.parametrize("change", ["editor", "empty", "next-route"])
def test_inspection_advances_from_the_execution_copy(make_window, change):
    """G4：界面已锁定，程序更新草稿也不能改变正在起飞的 03 许可或点号。"""
    window, ros = make_window(_operational_snapshot(armed=False))
    try:
        _connect_simulation(window)
        window._handle_upstream_command(_task())
        window._handle_upstream_command(_execute())
        plan = window._upstream_sequence.plan
        assert not window.waypoints.import_button.isEnabled()
        assert not window.waypoints.clear_button.isEnabled()
        if change == "editor":
            window.waypoints.clear_button.click()
            window.waypoints._edit_waypoint(0, 1, 4.5)
            assert window.waypoints.waypoints == plan.waypoints
        else:
            draft = () if change == "empty" else (Waypoint(4.5, 0., 1., 0.),)
            window.waypoints.replace_waypoints(draft, "新草稿")
        ros.current_snapshot = _operational_snapshot(armed=True)
        ros.results.append(CommandResult(1, 1, "takeoff", True, "起飞完成"))
        for _ in range(5):
            window._refresh()
        assert [name for name, _ in ros.calls] == ["takeoff", "waypoints"]
        assert ros.calls[-1][1][0] == plan.waypoints
        assert ros.calls[-1][1][4] == plan.photo_nos
        assert ("mission", (2, "inspection", plan.point_indexes)) in window._upstream.calls
    finally:
        _close_window(window)
