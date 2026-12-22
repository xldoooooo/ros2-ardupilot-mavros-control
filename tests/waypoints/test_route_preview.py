"""内嵌航线预览的离线交互、坐标与异步标记表回归。"""

from dataclasses import replace
from unittest.mock import Mock

import pytest
from PySide6.QtCore import QEvent, QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from ground_station_core.config import HARDWARE_DOMAIN_ID
from ground_station_core.models import VehicleSnapshot
from ground_station_core.qt_ui import preview_tags
from ground_station_core.qt_ui.route_preview import RoutePreview
from ground_station_core.qt_ui.theme import apply_theme
from ground_station_core.waypoint_io import Waypoint


@pytest.fixture
def preview():
    """使用 Qt 画布，查看标记表的用例另注入替身。"""
    app = QApplication.instance() or QApplication([])
    apply_theme(app)
    widget = RoutePreview()
    widget.resize(510, 530)
    widget.show()
    app.processEvents()
    yield widget
    widget.shutdown()
    widget.close()
    widget.deleteLater()
    app.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_camera_gestures_and_selection_do_not_change_route_or_progress(preview):
    route = (Waypoint(0, 0, 1, 0), Waypoint(0, 0, 3, 0), Waypoint(3, 4, 3, 0))
    clicks = []
    preview.row_selected.connect(clicks.append)
    preview.set_waypoints(route)
    preview.set_selected(0)
    preview.set_progress(1, 1)
    canvas = preview.canvas
    canvas.grab()
    original = canvas.centers
    three_d, overhead, profile = preview.view_group.buttons()
    pos = original[1].toPoint()
    QTest.mousePress(canvas, Qt.MouseButton.LeftButton, pos=pos)
    QTest.mouseMove(canvas, pos + QPoint(42, 37))
    QTest.mouseRelease(canvas, Qt.MouseButton.LeftButton, pos=pos + QPoint(42, 37))
    canvas.grab()
    assert canvas.centers != original
    three_d.click()
    canvas.grab()
    assert canvas.centers == original
    assert not clicks
    overhead.click()
    canvas.grab()
    assert canvas.centers[0] == canvas.centers[1]
    for expected in (1, 0):
        QTest.mouseClick(canvas, Qt.MouseButton.LeftButton, pos=canvas.centers[0].toPoint())
        assert clicks[-1] == expected
    profile.click()
    canvas.grab()
    assert canvas.distances == (0.0, 2.0, 7.0)
    xs = [p.x() for p in canvas.centers]
    assert (xs[1] - xs[0]) / (xs[2] - xs[0]) == pytest.approx(2 / 7)
    QTest.mouseClick(canvas, Qt.MouseButton.LeftButton, pos=canvas.centers[2].toPoint())
    assert clicks == [1, 0, 2]
    assert canvas.selected == 2 and canvas.current == 1 and canvas.completed == 1
    assert canvas.points == route
    preview.set_manual(True)
    assert "Z 3.00" in preview.manual_coords.text()


def test_empty_single_and_dense_routes(preview):
    for n in (0, 1, 256):
        preview.set_waypoints([(i % 16, i // 16, 1, 0) for i in range(n)])
        preview.set_selected(n - 1)
        for button in preview.view_group.buttons():
            button.click()
            preview.canvas.grab()
            assert len(preview.canvas.centers) == n
            assert preview.canvas.selected == n - 1


def test_trace_breaks_on_connection_position_and_frame_changes(preview):
    sample = VehicleSnapshot(
        onboard_available=True, connected=True, local_position_valid=True,
        task_position=(1, 0, 1), task_yaw=1.5,
    )
    next_sample = replace(sample, task_position=(2, 0, 1))
    for broken in (
        replace(sample, onboard_available=False), replace(sample, endpoint_conflict=True),
        replace(sample, navigation_ready=False), replace(sample, connected=False),
        replace(sample, local_position_valid=False), replace(sample, task_yaw=float("nan")),
    ):
        preview.update_snapshot(sample, "simulation")
        preview.update_snapshot(next_sample, "simulation")
        assert list(preview.canvas.trace) == [sample.task_position, next_sample.task_position]
        preview.update_snapshot(broken, "simulation")
        assert not preview.canvas.trace and preview.canvas.pose is None
    preview.update_snapshot(sample, "simulation")
    preview.update_snapshot(replace(sample, navigation_frame="map"), "simulation")
    assert len(preview.canvas.trace) == 1
    preview.update_snapshot(next_sample, "none")
    assert not preview.canvas.trace


@pytest.fixture
def client(monkeypatch):
    """伪造权威实例及最终修正状态，实际请求只收集回调。"""
    fake = Mock()
    fake.status.return_value = {
        "domain_id": HARDWARE_DOMAIN_ID,
        "correction": {
            "fresh": True, "service_available": True, "service_instance_id": "id",
            "window_revision": 4, "config_fingerprint": "config", "service_session": "A",
            "configured_tag_ids": [7, 8], "job_id": "job", "window_saved": True,
            "window_session": "A", "extnav_applied": True, "revision": 9,
        },
        "extnav": {
            "fresh": True, "service_available": True, "odin_available": True,
            "session": "A", "valid": True, "revision": 9, "job_id": "job",
            "final_sample_session": "A", "final_sample_revision": 9,
            "final_sample_available": True, "final_sample_valid": True,
            "reference_mode": "tag_world_xy_local_z",
            "final_sample_reference_mode": "tag_world_xy_local_z",
        },
    }
    monkeypatch.setattr(preview_tags, "_client_for_hardware", lambda: fake)
    return fake


_SAMPLE = VehicleSnapshot(
    onboard_available=True, connected=True, local_position_valid=True, calibration_job_id="job",
    calibration_detail="自动校准完成，飞控已融合；后续绝对航点保持不变",
)
_REPLY = {
    "service_instance_id": "id", "window_revision": 4, "accepted": True,
    "csv": "tag_id,x,y,z,yaw_deg,size_m\n7,3,4,500,90,0.2\n8,1,2,2,0,0.3\n",
}


def test_reverse_lookup_unlinked_and_multiple_points_with_same_tag(preview, client):
    route = (
        Waypoint(0, 0, 1, 0, True, True, 7),
        Waypoint(2, 3, 1, 0, False, False, 7),
        Waypoint(4, 4, 2, 0, False, True, 7),
        Waypoint(4, 1, 2, 0, False, True, 9),
    )
    preview.set_waypoints(route)
    preview.set_selected(3)
    preview.tag_layer.setChecked(True)
    preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
    request = client.request_tags.call_args.kwargs
    assert request["save"] is False and request["service_instance_id"] == "id"
    request["callback"](_REPLY, "")
    preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
    assert "缺少此 ID" in preview.summary.text()
    preview.canvas.grab()
    clicks = []
    preview.row_selected.connect(clicks.append)
    label = preview.canvas._tag_hits[7][-1].center()
    QTest.mouseClick(preview.canvas, Qt.MouseButton.LeftButton, pos=label.toPoint())
    assert clicks == [0] and "5.00 m" in preview.summary.text()
    assert preview.linked_rows.count() == 2
    preview.linked_rows.activated.emit(1)
    assert clicks == [0, 2] and "1.00 m" in preview.summary.text()
    preview.details_button.click()
    preview.table.setCurrentCell(1, 0)
    assert clicks == [0, 2] and "未关联" in preview.summary.text()
    assert preview.canvas.points == route
    assert preview.tags.table[7].z == 500
    preview.view_group.buttons()[-1].click()
    preview.canvas.grab()
    assert not preview.canvas._tag_hits


def test_stale_callbacks_wrong_domains_and_unverified_alignment(preview, client):
    preview.set_waypoints([Waypoint(0, 0, 1, 0, False, True, 7)])
    preview.set_selected(0)
    preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
    preview.tag_layer.click()
    preview.update_snapshot(_SAMPLE, "simulation", HARDWARE_DOMAIN_ID)
    preview.update_snapshot(_SAMPLE, "hardware", None)
    client.start.assert_not_called()

    def refresh(sample=_SAMPLE):
        preview.update_snapshot(sample, "hardware", HARDWARE_DOMAIN_ID)

    refresh()
    old = client.request_tags.call_args.kwargs["callback"]
    client.status.return_value["correction"]["window_revision"] = 5
    refresh()
    old(_REPLY, "")
    refresh()
    assert not preview.tags.table
    client.request_tags.call_args.kwargs["callback"]({**_REPLY, "window_revision": 5}, "")
    refresh()
    assert preview.canvas.tags
    refresh(replace(_SAMPLE, calibration_job_id="other"))
    assert not preview.canvas.tags and "未对齐" in preview.summary.text()
    refresh(replace(_SAMPLE, calibration_detail="自动校准已应用，等待本次修正后的飞控融合输出与悬停稳定"))
    assert not preview.canvas.tags and "融合未确认" in preview.summary.text()
    client.status.return_value["extnav"]["final_sample_revision"] = 0
    refresh()
    assert not preview.canvas.tags and "水平间距" not in preview.summary.text()
    client.status.return_value["correction"]["fresh"] = False
    refresh()
    assert not preview.tags.table
    refresh(replace(_SAMPLE, navigation_frame="map"))
    assert "map" in preview.summary.text()


def test_read_failure_retry_and_unexpected_instance_preserve_waypoints(preview, client):
    route = (Waypoint(-2.125, 0, 1, 0, False, True, 7),)
    preview.set_waypoints(route)
    preview.set_selected(0)
    preview.details_button.click()
    for payload, expected in (
        ({**_REPLY, "service_instance_id": "other"}, "实例或版本不一致"),
        ({**_REPLY, "csv": ""}, "标记表不可用"),
        (_REPLY, "水平间距"),
    ):
        preview.reload_button.click()
        preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
        client.request_tags.call_args.kwargs["callback"](payload, "")
        preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
        assert expected in preview.summary.text()
        assert preview.canvas.points == route
    assert not preview.canvas.tags  # 展开只读表不替用户勾选图层
    assert all(not call.kwargs["save"] for call in client.request_tags.call_args_list)
