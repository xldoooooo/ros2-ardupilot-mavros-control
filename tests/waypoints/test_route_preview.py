"""内嵌航线预览的离线交互、坐标与异步标记表回归。"""

import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from PySide6.QtCore import QEvent, QPoint, QPointF, QRect, QSettings, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from ground_station_core.config import (
    HARDWARE_DOMAIN_ID,
    PROJECT_ROOT,
    SIMULATION_DOMAIN_ID,
)
from ground_station_core.models import VehicleSnapshot
from ground_station_core.qt_ui import preview_tags, route_canvas
from ground_station_core.qt_ui.preview_scene import SceneFrame
from ground_station_core.qt_ui.route_preview import RoutePreview
from ground_station_core.waypoint_io import Waypoint, load_waypoint_file
from tests.support.qt import _application, _local_preview_sources


@pytest.fixture
def preview(tmp_path, monkeypatch):
    """使用 Qt 画布，查看标记表的用例另注入替身。"""
    app = _application()
    monkeypatch.setattr(
        "ground_station_core.qt_ui.route_preview.QSettings",
        lambda _, name: QSettings(str(tmp_path / f"{name}.ini"), QSettings.Format.IniFormat),
    )
    monkeypatch.setattr("ground_station_core.qt_ui.preview_scene.PreviewScene.refresh",
                        lambda *a, **kw: SceneFrame())
    widget = RoutePreview()
    widget.resize(510, 530)
    widget.show()
    app.processEvents()
    yield widget
    widget.shutdown()
    widget.close()
    widget.deleteLater()
    app.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def test_layer_preferences_fall_back_per_key_without_changing_the_old_file(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])

    def settings(_, name):
        return QSettings(str(tmp_path / f"{name}.ini"), QSettings.Format.IniFormat)

    monkeypatch.setattr("ground_station_core.qt_ui.route_preview.QSettings", settings)
    monkeypatch.setattr("ground_station_core.qt_ui.preview_scene.PreviewScene.refresh",
                        lambda *a, **kw: SceneFrame())
    old, current = settings("", "preview-v5"), settings("", "preview")
    old.setValue("layers/grid", False)
    old.setValue("layers/plan", True)
    current.setValue("layers/plan", False)
    widget = RoutePreview()
    try:
        assert not widget.layer_actions["grid"].isChecked()
        assert not widget.layer_actions["plan"].isChecked()
        widget.layer_actions["grid"].trigger()
        assert current.value("layers/grid", type=bool)
        assert not old.value("layers/grid", type=bool)
    finally:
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
    three_d, overhead = preview.view_group.buttons()
    pos = original[1].toPoint()
    QTest.mousePress(canvas, Qt.MouseButton.LeftButton, pos=pos)
    QTest.mouseMove(canvas, pos + QPoint(42, 37))
    QTest.mouseRelease(canvas, Qt.MouseButton.LeftButton, pos=pos + QPoint(42, 37))
    canvas.grab()
    assert canvas.centers != original
    rotated = canvas.centers
    overhead.click()
    three_d.click()
    canvas.grab()
    assert canvas.centers == rotated
    preview.reset_action.trigger()
    canvas.grab()
    assert canvas.centers == original
    assert not clicks
    overhead.click()
    canvas.grab()
    assert canvas.centers[0] == canvas.centers[1]
    for expected in (1, 0):
        QTest.mouseClick(canvas, Qt.MouseButton.LeftButton, pos=canvas.centers[0].toPoint())
        assert clicks[-1] == expected
    preview.profile_action.trigger()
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


def test_orbit_drag_direction_pan_zoom_and_reset(preview):
    """从右向左拖动时，投影中的 +X 顺时针旋转，拖动和缩放不切换选中点。"""
    clicks = []
    preview.row_selected.connect(clicks.append)
    preview.set_waypoints([(0, 0, 1, 0), (3, 0, 1, 0), (1, 4, 2, 0)])
    preview.set_selected(0)
    canvas = preview.canvas
    canvas.grab()
    original = canvas.centers
    pos = canvas.rect().center()

    def drag(button, delta):
        QTest.mousePress(canvas, button, pos=pos)
        QTest.mouseMove(canvas, pos + delta)
        QTest.mouseRelease(canvas, button, pos=pos + delta)
        canvas.grab()

    drag(Qt.MouseButton.LeftButton, QPoint(-52, 0))
    before, after = original[1] - original[0], canvas.centers[1] - canvas.centers[0]
    assert before.x() * after.y() > before.y() * after.x()
    rotated = canvas.centers
    offset = QPoint(24, -40)
    drag(Qt.MouseButton.MiddleButton, offset)
    for start, end in zip(rotated, canvas.centers):
        assert (end - start - offset).manhattanLength() < 1e-6
    span = (canvas.centers[1] - canvas.centers[0]).manhattanLength()
    drag(Qt.MouseButton.RightButton, QPoint(0, -32))
    assert (canvas.centers[1] - canvas.centers[0]).manhattanLength() > span
    zoomed = canvas._scale
    wheel = QWheelEvent(
        QPointF(pos), QPointF(canvas.mapToGlobal(pos)), QPoint(), QPoint(0, -120),
        Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.ScrollUpdate, False,
    )
    QApplication.sendEvent(canvas, wheel)
    canvas.grab()
    assert canvas._scale < zoomed
    preview.reset_action.trigger()
    canvas.grab()
    assert canvas.centers == original and not clicks
    assert canvas.selected == 0
    drag(Qt.MouseButton.LeftButton, QPoint(0, 52))
    assert (canvas.centers[1] - canvas.centers[0]).y() > before.y()
    preview.set_waypoints([(101, 102, 1, 0), (104, 104, 2, 0)])
    canvas.grab()
    assert all(not canvas.rect().contains(p.toPoint()) for p in canvas.centers)
    preview.fit_button.click()
    canvas.grab()
    assert all(canvas.rect().contains(p.toPoint()) for p in canvas.centers)


@pytest.mark.parametrize("offset", [0.0, 0.02])
def test_overlapping_target_stays_numbered_even_when_selecting_previous_point(preview, offset):
    """重合或几乎重合时，当前目标仍优先显示，点选不改变完成状态。"""
    preview.set_waypoints([(1, 1, 1, 0), (1 + offset, 1, 3, 0), (6, 1, 3, 0), (6, 6, 3, 0)])
    preview.set_selected(0)
    preview.set_progress(1, 1)
    preview.view_group.buttons()[1].click()
    canvas = preview.canvas
    with patch.object(route_canvas, "_label", wraps=route_canvas._label) as draw:
        canvas.grab()
        assert any(call.args[2] == "2" for call in draw.call_args_list)
    # 飞机在目标旁移动时，航向环也不能穿过目标编号。
    center = canvas.centers[1].toPoint()
    number = QRect(center.x() - 5, center.y() - 5, 11, 11)
    expected = canvas.grab(number).toImage()
    for distance in (0, 17):
        canvas.set_pose((1 + offset + distance / canvas._scale, 1, 2, 0))
        assert canvas.grab(number).toImage() == expected
    for row in (1, 0):
        QTest.mouseClick(canvas, Qt.MouseButton.LeftButton, pos=canvas.centers[0].toPoint())
        assert canvas.selected == row and canvas.current == 1 and canvas.completed == 1


def test_short_view_preserves_camera_and_selection_across_tag_details(preview):
    """小屏用原位切换保留表格和复位入口，展开前后的视角不变。"""
    preview.resize(360, 270)
    preview.set_waypoints([Waypoint(i, i, i + 1, 0, False, True, i + 1) for i in range(7)])
    preview.set_selected(6)
    QApplication.processEvents()
    canvas = preview.canvas
    pos = canvas.rect().center()
    QTest.mousePress(canvas, Qt.MouseButton.MiddleButton, pos=pos)
    QTest.mouseMove(canvas, pos + QPoint(20, -25))
    QTest.mouseRelease(canvas, Qt.MouseButton.MiddleButton, pos=pos + QPoint(20, -25))
    canvas.grab()
    original = canvas.centers
    preview.details_action.trigger()
    QApplication.processEvents()
    assert not canvas.isVisible()
    table = preview.table
    assert table.isVisible() and table.currentRow() == 6
    assert table.viewport().rect().contains(table.visualItemRect(table.currentItem()))
    assert preview.height() <= 270
    assert preview.more_button.isVisible() and preview.close_details.isVisible()
    preview.close_details.click()
    QApplication.processEvents()
    canvas.grab()
    assert canvas.isVisible() and canvas.centers == original and canvas.selected == 6


def test_low_height_with_default_log_keeps_preview_controls(preview):
    """1366 × 768 在 150% 缩放下的预览区域要能显示手动坐标和操作按钮。"""
    preview.resize(324, 143)
    preview.set_waypoints([Waypoint(1, 1, 1, 0), Waypoint(1, 1, 3, 0)])
    preview.set_selected(1)
    preview.set_manual(True)
    QApplication.processEvents()
    assert preview.manual_coords.isVisible() and preview.height() <= 143
    for button in preview.view_group.buttons():
        button.click()
        preview.fit_button.click()
        preview.canvas.grab()
        for widget in (preview.canvas, preview.manual_coords, preview.fit_button, preview.more_button):
            assert preview.rect().contains(widget.geometry())
        assert all(preview.canvas.rect().contains(p.toPoint()) for p in preview.canvas.centers)


def test_preview_uses_source_intervals_when_window_misses_a_sample(preview, monkeypatch):
    """主窗第二次读到旧值时，绘制仍应按源时间前进，不能忽停忽快。"""
    now = 10.0
    monkeypatch.setattr(route_canvas, "monotonic", lambda: now)
    sample = VehicleSnapshot(
        onboard_available=True, connected=True, local_position_valid=True, armed=True,
        task_position=(0, 0, 1), task_yaw=0,
    )
    samples = [
        (10 + i / 10 + delay, 5_000_000_000 + i * 100_000_000,
         replace(sample, task_position=(i / 10, 0, 1)))
        for i, delay in enumerate((0, 0, .01, -.01))
    ]
    preview.bind_source(lambda after: tuple(s for s in samples if after < s[0] <= now), **_local_preview_sources())
    preview.update_snapshot(sample, "simulation", SIMULATION_DOMAIN_ID)
    now = 10.1
    preview.update_snapshot(samples[1][2], "simulation", SIMULATION_DOMAIN_ID)
    canvas = preview.canvas
    for now in (10.16, 10.2, 10.22, 10.26, 10.3, 10.36):
        if now == 10.2:
            preview.update_snapshot(samples[1][2], "simulation", SIMULATION_DOMAIN_ID)
        canvas._advance_motion()
        assert canvas._display_pose[0] == pytest.approx(now - 10 - route_canvas._PLAYBACK_DELAY)
    assert list(canvas.trace) == [s[2].task_position for s in samples]
    now = 10.5
    canvas._advance_motion()
    assert canvas._display_pose[0] == .3 and not canvas._motion.isActive()
    samples.append((now, 1, sample))
    preview.update_snapshot(sample, "simulation", SIMULATION_DOMAIN_ID)
    assert canvas._display_pose[0] == 0 and not canvas._motion.isActive()


def test_trace_breaks_on_connection_position_and_frame_changes(preview):
    preview.bind_source(None, **_local_preview_sources())
    sample = VehicleSnapshot(
        onboard_available=True, connected=True, local_position_valid=True, armed=True,
        task_position=(1, 0, 1), task_yaw=1.5,
    )
    next_sample = replace(sample, task_position=(2, 0, 1))
    for broken in (
        replace(sample, onboard_available=False), replace(sample, endpoint_conflict=True),
        replace(sample, navigation_ready=False), replace(sample, connected=False),
        replace(sample, local_position_valid=False), replace(sample, task_yaw=float("nan")),
    ):
        preview.update_snapshot(sample, "simulation", SIMULATION_DOMAIN_ID)
        preview.update_snapshot(next_sample, "simulation", SIMULATION_DOMAIN_ID)
        assert preview.canvas._motion.isActive()
        assert list(preview.canvas.trace) == [sample.task_position, next_sample.task_position]
        preview.update_snapshot(broken, "simulation", SIMULATION_DOMAIN_ID)
        assert not preview.canvas.trace and preview.canvas.pose is None
        assert not preview.canvas._motion.isActive() and preview.canvas._display_pose is None
    preview.update_snapshot(sample, "simulation", SIMULATION_DOMAIN_ID)
    preview.update_snapshot(replace(sample, navigation_frame="map"), "simulation", SIMULATION_DOMAIN_ID)
    assert len(preview.canvas.trace) == 1
    preview.update_snapshot(next_sample, "none")
    assert not preview.canvas.trace
    preview.update_snapshot(next_sample, "simulation", HARDWARE_DOMAIN_ID)
    assert preview.canvas.pose is None and not preview.canvas.trace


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


@pytest.mark.parametrize(("width", "height"), [(320, 158), (610, 540)])
def test_rebind_clears_pose_overlay_and_pending_tags_even_in_same_domain(preview, client, width, height):
    preview.resize(width, height)
    sample = replace(_SAMPLE, armed=True, task_position=(1., 2., 1.), task_yaw=.1)
    preview.update_snapshot(sample, "hardware", HARDWARE_DOMAIN_ID)
    old_reader = preview._scene
    subscriber = old_reader._subscriber = Mock()
    reply = client.request_tags.call_args.kwargs["callback"]
    reply(_REPLY, "")
    preview.update_snapshot(sample, "hardware", HARDWARE_DOMAIN_ID)
    assert preview.canvas.tags
    preview.follow_action.trigger()
    frame = SceneFrame(cloud=((1., 2., 3.),), reason="旧点云")
    local = _local_preview_sources(frame)
    poses = Mock(return_value=((20., 2, sample),))
    preview.bind_source(poses, **local)
    subscriber.stopping.set.assert_called_once()
    assert not preview.canvas.tags and not preview.canvas.following and not preview.canvas.trace
    reply(_REPLY, "")  # 旧会话撤销后仍可能收到同一实例和版本的响应。
    preview.update_snapshot(sample, "simulation", SIMULATION_DOMAIN_ID)
    poses.assert_called_once_with(0.)
    assert preview.canvas.scene == frame and preview.scene_status.text() == frame.reason
    assert not preview.tags.table and preview._last_received == 20.
    preview.set_progress(1, 1)
    preview.details_action.setChecked(True)

    other = replace(sample, task_position=(4., 5., 1.))
    second = Mock(return_value=((1., 2, other),))
    preview.bind_source(second, **_local_preview_sources())
    local["scene"].close.assert_called_once()
    assert not preview.canvas.trace and preview.canvas.pose is None
    assert preview.canvas.scene is None and not preview.scene_status.text()
    assert not preview.details_action.isChecked() and preview.details.isHidden()
    assert not preview.canvas._samples and not preview.canvas._motion.isActive()
    assert (preview.canvas.completed, preview.canvas.current) == (0, -1)
    preview.update_snapshot(other, "simulation", SIMULATION_DOMAIN_ID)
    second.assert_called_once_with(0.)
    assert list(preview.canvas.trace) == [other.task_position]
    preview.update_snapshot(sample, "hardware", HARDWARE_DOMAIN_ID)
    assert not preview.canvas.trace and preview.canvas.scene is None
    second.assert_called_once_with(0.)
    preview.bind_source(None)
    assert isinstance(preview._scene, type(old_reader)) and preview._scene is not old_reader
    assert type(preview.tags) is preview_tags.PreviewTags and not preview.tags.table
    client.request_tags.assert_called_once()


def test_rebind_while_polling_cannot_replay_a_previous_sample(preview):
    old = replace(_SAMPLE, armed=True, task_position=(4., 0., 1.), task_yaw=0.)
    current = replace(old, task_position=(0., 0., 1.))

    def switch(_after):
        preview.bind_source(None, **_local_preview_sources())
        preview.update_snapshot(current, "simulation", SIMULATION_DOMAIN_ID)
        return ((20., 2, old),)

    preview.bind_source(switch, **_local_preview_sources())
    preview.update_snapshot(old, "simulation", SIMULATION_DOMAIN_ID)
    assert list(preview.canvas.trace) == [current.task_position] and preview._last_received == 0.


def test_isolated_layers_do_not_inherit_or_overwrite_hardware(preview, tmp_path):
    preview.layer_actions["grid"].trigger()
    hardware = preview._settings
    previous = QSettings(str(tmp_path / "preview-v5.ini"), QSettings.Format.IniFormat)
    previous.setValue("layers/plan", False)
    preview.bind_source(None, **_local_preview_sources())
    assert preview.canvas.layers["grid"] and preview.canvas.layers["plan"]
    preview.layer_actions["cloud"].trigger()
    preview.tag_layer.trigger()
    assert hardware.allKeys() == ["layers/grid"]
    preview.bind_source(None)
    assert not preview.canvas.layers["grid"] and not preview.canvas.layers["plan"]
    assert not preview.canvas.layers["cloud"] and preview.tag_layer.isChecked()
    with pytest.raises(ValueError, match="同时绑定"):
        preview.bind_source(None, scene=Mock())
    preview.bind_source(None, **_local_preview_sources())
    assert preview.canvas.layers["cloud"] and not preview.tag_layer.isChecked()


def test_reverse_lookup_unlinked_and_multiple_points_with_same_tag(preview, client):
    route = (
        Waypoint(0, 0, 1, 0, True, True, 7),
        Waypoint(2, 3, 1, 0, False, False, 7),
        Waypoint(4, 4, 2, 0, False, True, 7),
        Waypoint(4, 1, 2, 0, False, True, 9),
    )
    preview.set_waypoints(route)
    preview.set_selected(3)
    assert preview.tag_layer.isChecked()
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
    preview.details_action.trigger()
    preview.table.setCurrentCell(1, 0)
    assert clicks == [0, 2] and "未关联" in preview.summary.text()
    assert preview.canvas.points == route
    assert preview.tags.table[7].z == 500
    preview.profile_action.trigger()
    preview.canvas.grab()
    assert not preview.canvas._tag_hits


@pytest.fixture
def local_table(preview, tmp_path):
    """用真实隔离预览读取本轮有效表，测试不启动工作进程和 ROS。"""
    from visual_simulation.station import _LocalScene, _Tags

    session = SimpleNamespace(ready=True, path=tmp_path, domain_id=SIMULATION_DOMAIN_ID,
                              options={"native_planner": False}, calibration_mode="multi", truth=None)
    preview.bind_source(None, scene=_LocalScene(session), tags=_Tags(session))
    path = session.path / "config/correction/tag_pose.csv"
    path.parent.mkdir(parents=True)
    return path


def test_isolated_table_is_read_only_and_cannot_fall_back_to_hardware(preview, client, local_table):
    """标记来自本轮算法缓存；即使 UI 暂时切回实机模式也不能读取宿主服务。"""
    local_table.write_text(
        "tag_id,x,y,z,yaw_deg,size_m\n"
        "0,0.8,1.25,0,0,0.32\n1,2.8,1.15,0,90,0.32\n2,4.7,2.35,0,135,0.32\n"
        "3,3.65,4.0,0,180,0.32\n4,1,3.6,0,-90,0.32\n"
    )
    route = load_waypoint_file(PROJECT_ROOT / "examples" / "waypoints-sitl-tags.csv")
    assert len(route) == 6 and not any(p.is_calibration or p.is_inspection for p in route)
    preview.set_waypoints(route)
    preview.tag_layer.setChecked(True)
    preview.update_snapshot(_SAMPLE, "none")
    assert not preview.summary.isVisible()
    QApplication.processEvents()
    height = preview.canvas.height()

    def simulate():
        preview.update_snapshot(_SAMPLE, "simulation", SIMULATION_DOMAIN_ID)

    simulate()
    canvas = preview.canvas
    assert preview.summary.isVisible() and preview.table.alternatingRowColors()
    assert "仿真算法缓存" in preview.summary.text() and not canvas.tags_aligned
    assert preview.tags.source == str(local_table)
    assert [math.degrees(canvas.tags[i].yaw_rad) for i in range(5)] == pytest.approx([0, 90, 135, 180, -90])
    QApplication.processEvents()
    assert preview.title.geometry().right() < preview.summary.x()
    assert preview.summary.geometry().bottom() < canvas.y() and canvas.height() == height
    for width in (324, 285):
        preview.resize(width, 530)
        QApplication.processEvents()
        assert "未对齐" in preview.summary.text() and "仿真算法缓存" in preview.summary.toolTip()
        assert preview.summary.fontMetrics().horizontalAdvance(preview.summary.text()) <= preview.summary.width()
    preview.resize(510, 530)
    QApplication.processEvents()
    for mode in ("3D", "俯视"):
        canvas.set_view(mode)
        canvas.fit_route()
        canvas.grab()
        assert set(canvas._tag_hits) == set(range(5))
        assert all(canvas.rect().contains(hits[0].toRect()) for hits in canvas._tag_hits.values())
    preview.update_snapshot(replace(_SAMPLE, navigation_frame="map"), "simulation", SIMULATION_DOMAIN_ID)
    assert not canvas.tags
    simulate()
    preview.update_snapshot(_SAMPLE, "simulation", None)
    assert not canvas.tags
    simulate()
    preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
    assert not canvas.tags and canvas.pose is None
    client.start.assert_not_called()
    simulate()
    assert set(canvas.tags) == set(range(5))
    preview.tag_layer.setChecked(False)
    assert not canvas.tags


def test_missing_isolated_table_can_be_reloaded(preview, local_table):
    preview.tag_layer.setChecked(True)
    preview.update_snapshot(_SAMPLE, "simulation", SIMULATION_DOMAIN_ID)
    assert not preview.canvas.tags and "不可用" in preview.summary.text()
    local_table.write_text(_REPLY["csv"])
    preview.reload_button.click()
    preview.update_snapshot(_SAMPLE, "simulation", SIMULATION_DOMAIN_ID)
    assert set(preview.canvas.tags) == {7, 8} and not preview.canvas.tags_aligned
    local_table.unlink()
    preview.update_snapshot(_SAMPLE, "simulation", SIMULATION_DOMAIN_ID)
    assert not preview.canvas.tags and not preview.tags.source


def test_unbound_simulation_and_missing_hardware_domain_cannot_read_any_source(preview, client):
    preview.pose_source = Mock()
    preview._scene.refresh = Mock()
    for mode, domain in (("simulation", SIMULATION_DOMAIN_ID), ("hardware", SIMULATION_DOMAIN_ID),
                         ("hardware", None), ("hardware", False)):
        preview.update_snapshot(replace(_SAMPLE, armed=True), mode, domain, odin=True)
        assert not preview.canvas.tags and preview.canvas.pose is None and preview.canvas.scene is None
        preview.tags.refresh(_SAMPLE, mode, domain)
        assert not preview.tags.table
    preview.pose_source.assert_not_called()
    preview._scene.refresh.assert_not_called()
    client.start.assert_not_called()


def test_dictionary_preview_checks_all_usable_ids_without_hiding_legacy_rows(client):
    """仅允许旧服务的完整集合或新服务的完整可识别子集，不能忽略合法码缺失。"""
    tags = preview_tags.PreviewTags()
    status = client.status.return_value["correction"]
    mixed = _REPLY["csv"] + "587,1,2,3,0,0.2\n"
    unsupported = "tag_id,x,y,z,yaw_deg,size_m\n587,1,2,3,0,0.2\n"
    for csv, ids, expected in (
        (mixed, [7, 8, 587], {7, 8, 587}), (mixed, [7, 8], {7, 8, 587}),
        (mixed, [7], set()), (mixed, [], set()), (unsupported, [], {587}),
    ):
        tags.invalidate()
        status["configured_tag_ids"] = ids
        tags.refresh(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
        client.request_tags.call_args.kwargs["callback"]({**_REPLY, "csv": csv}, "")
        tags.refresh(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
        assert set(tags.table) == expected
        if not expected:
            assert "不一致" in tags.reason
        if not ids:
            assert not tags.aligned
    tags.close()


def test_ground_tags_before_calibration_and_after_alignment(preview, client):
    """未起飞时按生效表 XY 画示意框，同一张表完成融合后切换实心样式。"""
    idle = replace(_SAMPLE, armed=False, calibration_job_id="", calibration_detail="")
    preview.tag_layer.setChecked(True)
    preview.update_snapshot(idle, "hardware", HARDWARE_DOMAIN_ID)
    request = client.request_tags.call_args.kwargs
    assert not request["save"]
    request["callback"](_REPLY, "")
    preview.update_snapshot(idle, "hardware", HARDWARE_DOMAIN_ID)
    canvas = preview.canvas
    assert not canvas.points and not canvas.tags_aligned
    assert "坐标系未对齐" in preview.summary.text()
    for mode in ("俯视", "3D"):
        canvas.set_view(mode)
        canvas.grab()
        assert set(canvas._tag_hits) == {7, 8}
        assert canvas._tag_hits[7][0].center() == canvas.camera.project(3, 4, 0)
    preview.set_waypoints([Waypoint(0, 0, 1, 0, False, True, 7)])
    preview.set_selected(0)
    before = canvas.grab().toImage()
    assert "水平间距" not in preview.summary.text()
    preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
    assert canvas.tags_aligned and "5.00 m" in preview.summary.text()
    assert canvas.grab().toImage() != before
    preview.update_snapshot(replace(_SAMPLE, calibration_active=True), "hardware", HARDWARE_DOMAIN_ID)
    assert not canvas.tags_aligned and canvas.grab().toImage() == before
    client.request_tags.assert_called_once()
    preview.update_snapshot(replace(idle, connected=False), "hardware", HARDWARE_DOMAIN_ID)
    assert not canvas.tags and not preview.tags.table


def test_stale_callbacks_wrong_domains_and_unverified_alignment(preview, client):
    preview.set_waypoints([Waypoint(0, 0, 1, 0, False, True, 7)])
    preview.set_selected(0)
    preview.tag_layer.setChecked(False)
    preview.update_snapshot(_SAMPLE, "hardware", HARDWARE_DOMAIN_ID)
    preview.tag_layer.trigger()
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
    assert preview.canvas.tags and not preview.canvas.tags_aligned and "未对齐" in preview.summary.text()
    refresh(replace(_SAMPLE, calibration_detail="自动校准已应用，等待本次修正后的飞控融合输出与悬停稳定"))
    assert preview.canvas.tags and not preview.canvas.tags_aligned and "融合未确认" in preview.summary.text()
    client.status.return_value["extnav"]["final_sample_revision"] = 0
    refresh()
    assert preview.canvas.tags and not preview.canvas.tags_aligned and "水平间距" not in preview.summary.text()
    client.status.return_value["correction"]["fresh"] = False
    refresh()
    assert not preview.tags.table
    refresh(replace(_SAMPLE, navigation_frame="map"))
    assert "map" in preview.summary.text()


def test_read_failure_retry_and_unexpected_instance_preserve_waypoints(preview, client):
    route = (Waypoint(-2.125, 0, 1, 0, False, True, 7),)
    preview.set_waypoints(route)
    preview.set_selected(0)
    preview.tag_layer.setChecked(False)
    preview.details_action.trigger()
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


def test_aircraft_attitude_uses_whole_map_rotation_and_rejects_invalid_transform(preview):
    """地图绕 X 轴倾斜、绕 Z 轴转向时，机体同向旋转后在图中应保持水平。"""
    roll = math.radians(20)
    a, b = math.sin(roll / 2) / math.sqrt(2), math.cos(roll / 2) / math.sqrt(2)
    sample = replace(_SAMPLE, navigation_frame="map", task_position=(1, 2, 3), task_yaw=0.0,
                     task_to_local=(10, 20, 30, a, a, b, b), roll=roll, pitch=0.0, yaw=math.pi / 2)
    preview.update_snapshot(sample, "hardware", HARDWARE_DOMAIN_ID)
    canvas = preview.canvas
    assert canvas.pose[:3] == sample.task_position
    assert (canvas.roll, canvas.pitch, canvas.pose[3]) == pytest.approx((0, 0, 0), abs=1e-6)
    preview.update_snapshot(replace(sample, task_to_local=(0.0,) * 7), "hardware", HARDWARE_DOMAIN_ID)
    assert canvas.pose is None and not canvas.trace


def test_layers_persist_without_carrying_follow_session_or_tag_client(preview, client):
    """图层偏好允许跨窗口，飞行跟随、客户端和轨迹仅属于本轮。"""
    assert set(preview.layer_actions) == {"grid", "plan", "history", "avoidance", "obstacles", "tags", "cloud"}
    assert {key for key, item in preview.layer_actions.items() if not item.isChecked()} == {"cloud"}
    assert not preview.locate_action.isEnabled() and not preview.follow_action.isEnabled()
    sample = replace(_SAMPLE, roll=0.21, pitch=-0.12, yaw=1.15)
    preview.update_snapshot(sample, "hardware", HARDWARE_DOMAIN_ID)
    client.start.assert_called_once()
    assert (preview.canvas.roll, preview.canvas.pitch, preview.canvas.pose[-1]) == (0.21, -0.12, 1.15)
    preview.follow_action.trigger()
    assert preview.canvas.following and preview.title.text() == "跟随飞机"
    for key in ("tags", "grid", "cloud"):
        preview.layer_actions[key].trigger()
    second = RoutePreview()
    try:
        assert second.canvas.layers == preview.canvas.layers
        assert not second.canvas.layers["grid"] and second.canvas.layers["cloud"]
        assert not second.tag_layer.isChecked()
        assert not second.canvas.following and not second.canvas.trace and second.tags.table == {}
    finally:
        second.shutdown()
        second.deleteLater()
    preview.profile_action.trigger()
    assert not preview.canvas.following and not preview.follow_action.isChecked()
    assert not preview.locate_action.isEnabled()
    preview.view_group.buttons()[0].click()
    assert preview.locate_action.isEnabled()
    preview.update_snapshot(sample, "none")
    assert not preview.locate_action.isEnabled() and preview.canvas.pose is None
