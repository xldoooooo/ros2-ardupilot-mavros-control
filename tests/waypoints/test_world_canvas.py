"""只用合成坐标验证世界相机、只读场景图层、飞机姿态与画布交互。"""

import math
from dataclasses import replace

import pytest
from PySide6.QtCore import QEvent, QPoint, QPointF, QRect, QSize, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from ground_station_core.qt_ui import route_canvas
from ground_station_core.qt_ui.preview_scene import SceneFrame, SceneObstacle
from ground_station_core.qt_ui.route_canvas import RouteCanvas
from ground_station_core.qt_ui.theme import apply_theme
from ground_station_core.qt_ui.world_layers import _body_axes
from ground_station_core.waypoint_io import Waypoint


@pytest.fixture
def canvas():
    app = QApplication.instance() or QApplication([])
    apply_theme(app)
    widget = RouteCanvas()
    widget.resize(540, 340)
    widget.show()
    app.processEvents()
    yield widget
    widget.close()
    widget.deleteLater()
    app.sendPostedEvents(None, QEvent.Type.DeferredDelete)


def _camera_state(canvas):
    cam = canvas.camera
    return cam.focus, cam.yaw, cam.tilt, cam.scale, cam.grid_step


def _wheel(canvas, pos, delta):
    event = QWheelEvent(
        pos, canvas.mapToGlobal(pos), QPoint(), QPoint(0, delta), Qt.MouseButton.NoButton,
        Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.ScrollUpdate, False,
    )
    QApplication.sendEvent(canvas, event)
    canvas.grab()


def _drag(canvas, button, dx, dy, modifier=Qt.KeyboardModifier.NoModifier):
    pos = canvas.rect().center()
    end = pos + QPoint(dx, dy)
    QTest.mousePress(canvas, button, modifier, pos)
    assert canvas.interacting
    QTest.mouseMove(canvas, end)
    QTest.mouseRelease(canvas, button, modifier, end)
    canvas.grab()
    assert not canvas.interacting


@pytest.mark.parametrize("mode", ["3D", "俯视"])
def test_world_frame_stays_fixed_during_data_and_layout_changes(canvas, mode):
    """原点、主格和米制比例不依赖于任务范围，展开日志只改变可见区域。"""
    canvas.set_view(mode)
    empty = canvas.grab().toImage()
    cam = canvas.camera
    assert 10 <= canvas.width() / cam.scale <= 15 and cam.grid_step == 1
    assert cam.project(0, 0) == cam.center
    canvas.set_layer("grid", False)
    assert canvas.grab().toImage() != empty
    canvas.set_layer("grid", True)
    _drag(canvas, Qt.MouseButton.MiddleButton, 31, -24)
    initial = _camera_state(canvas)
    delta = cam.project(0, 0) - cam.center
    points = (Waypoint(-10, 3, 1, 0), Waypoint(0, -4, 3, 0))
    for route in (points[:1], points, (points[1], Waypoint(170, 12, 10, 0)), ()):
        canvas.set_route(route)
        canvas.selected = len(route) - 1
        canvas.grab()
        assert _camera_state(canvas) == initial
    canvas.set_scene(SceneFrame((SceneObstacle((500, -100, 1), .5, 2),), ((77, 1, 1), (88, 2, 1))))
    canvas.set_pose((100, -100, 11, .3))
    canvas.set_pose((20, -99, 19, .5))
    canvas.set_layer("plan", False)
    canvas.resize(760, 165)
    canvas.grab()
    assert _camera_state(canvas) == initial
    assert ((cam.project(0, 0) - cam.center) - delta).manhattanLength() < 1e-8


@pytest.mark.parametrize("mode", ["3D", "俯视"])
def test_cursor_zoom_keeps_ray_and_ground_pick_sets_focus(canvas, mode):
    canvas.set_view(mode)
    cam = canvas.camera
    pos = QPointF(192, 240)
    ground = cam.ground_at(pos)
    assert ground[2] == 0
    step, scale = cam.grid_step, cam.scale
    _wheel(canvas, pos, 120)
    assert cam.scale > scale and cam.grid_step == step
    _wheel(canvas, pos, 960)
    assert cam.grid_step < step
    assert (cam.project(*ground) - pos).manhattanLength() < 1e-8
    QTest.mouseDClick(canvas, Qt.MouseButton.LeftButton, pos=pos.toPoint())
    canvas.grab()
    assert cam.focus == pytest.approx(ground)
    assert (cam.project(*ground) - cam.center).manhattanLength() < 1e-8


def test_vertical_orbit_crosses_horizon_and_zenith(canvas):
    """侧视地面退化时仍能绘制、居中，并继续转至倒置视角。"""
    cam = canvas.camera
    canvas.set_scene(SceneFrame((SceneObstacle((0, 0, 1), .5, 2),)))
    _drag(canvas, Qt.MouseButton.LeftButton, 0, -150)
    assert cam.tilt < 0
    assert cam.ground_at(cam.project(1, 2)) == pytest.approx((1, 2, 0))
    cam.tilt = 0
    cam.orbit(QPointF())
    canvas.invalidate()
    canvas.grab()
    pos = QPoint(205, 125)
    QTest.mouseDClick(canvas, Qt.MouseButton.LeftButton, pos=pos)
    assert (cam.project(0, 0) - (cam.center * 2 - QPointF(pos))).manhattanLength() < 1e-8
    for _ in range(3):
        _drag(canvas, Qt.MouseButton.LeftButton, 0, 150)
    assert cam.tilt > math.pi / 2 and cam.z_axis.y() > 0


def test_fit_and_orbit_use_only_route_or_explicit_pivot(canvas):
    """全航线与旋转都不能把点云、仿真标记和飞机纳入包围盒。"""
    route = (Waypoint(41, -10, 1, 0), Waypoint(43, -10, 5, 1), Waypoint(46, -4, 2, .3))
    canvas.set_route(route)
    _drag(canvas, Qt.MouseButton.LeftButton, -70, 30)
    cam = canvas.camera
    before = _camera_state(canvas)
    canvas.fit_new_route()
    assert _camera_state(canvas) == before
    canvas.fit_route()
    canvas.grab()
    baseline = canvas.centers
    assert all(canvas.rect().contains(p.toPoint()) for p in baseline)
    assert (cam.yaw, cam.tilt) == before[1:3]
    canvas.set_pose((-100, -100, 0, 0))
    canvas.set_scene(SceneFrame((SceneObstacle((123, 210, 3), 12, 100),), cloud=((500, 500, 0),)))
    canvas.set_layer("cloud", True)
    canvas.fit_route()
    canvas.grab()
    for a, b in zip(baseline, canvas.centers):
        assert (a - b).manhattanLength() < 1e-8
    QTest.mouseDClick(canvas, Qt.MouseButton.LeftButton, pos=canvas.centers[1].toPoint())
    _drag(canvas, Qt.MouseButton.LeftButton, 55, -40)
    assert cam.focus == route[1][:3] and canvas.centers[1] == cam.center
    state = _camera_state(canvas)
    canvas.set_view("俯视")
    canvas.fit_new_route()
    canvas.grab()
    assert all(canvas.rect().contains(p.toPoint()) for p in canvas.centers)
    other = _camera_state(canvas)
    canvas.set_view("3D")
    assert _camera_state(canvas) == state
    canvas.reset_view()
    canvas.set_view("俯视")
    assert _camera_state(canvas) == other


@pytest.mark.parametrize("button,modifier", [
    (Qt.MouseButton.MiddleButton, Qt.KeyboardModifier.NoModifier),
    (Qt.MouseButton.LeftButton, Qt.KeyboardModifier.ShiftModifier),
])
def test_vehicle_outside_locate_follow_and_manual_pan(canvas, button, modifier):
    """定位与跟随仅平移相机。主动平移或定位无效自动退出跟随。"""
    updates = []
    canvas.follow_changed.connect(updates.append)
    before = _camera_state(canvas)
    canvas.set_pose((120, -30, 7, 1))
    canvas.grab()
    assert _camera_state(canvas) == before
    edge = next(hit for hit, action in canvas._edge_hits if action == "定位飞机")
    QTest.mouseClick(canvas, Qt.MouseButton.LeftButton, pos=edge.center().toPoint())
    assert canvas.camera.focus == canvas.pose[:3] and not canvas.following
    canvas.set_follow(True)
    canvas.set_pose((125, -28, 6, 2), roll=.1, pitch=-.3)
    assert canvas.camera.focus == canvas.pose[:3] and _camera_state(canvas)[1:] == before[1:]
    _drag(canvas, button, 35, 25, modifier)
    assert updates == [True, False]
    position = canvas.camera.focus
    canvas.set_pose((126, -6, 1, 2))
    assert canvas.camera.focus == position
    canvas.set_follow(True)
    canvas.set_pose(None)
    assert not canvas.following and not canvas.trace


def test_scene_layers_clear_independently_without_guessing_execution(canvas):
    canvas.set_route((Waypoint(-4, 2, 1, 0), Waypoint(2, -2, 1, .25)))
    canvas.set_pose((-.5, -2, 1, .3))
    canvas.set_pose((-.5, -1, 1, .3))
    baseline = canvas.grab().toImage()
    scene = SceneFrame(
        obstacles=(SceneObstacle((3, 2, 1), .4, 2),),
        path=((-2, -1, .8), (-1, 0, 1), (.1, .6, 1)),
        cloud=((-3, 0, 1), (-3.1, 0, 1)),
    )
    assert not canvas.layers["cloud"]
    canvas.set_scene(SceneFrame(cloud=scene.cloud))
    assert canvas.grab().toImage() == baseline
    canvas.set_scene(scene)
    canvas.set_layer("cloud", True)
    all_layers = canvas.grab().toImage()
    for key in ("history", "plan", "obstacles", "avoidance", "cloud"):
        canvas.set_layer(key, False)
        assert canvas.grab().toImage() != all_layers
        canvas.set_layer(key, True)
    canvas.set_scene(replace(scene, path=()))
    assert canvas.grab().toImage() != all_layers
    canvas.set_scene(SceneFrame())
    assert canvas.grab().toImage() == baseline


def test_aircraft_body_tracks_roll_pitch_and_yaw(canvas):
    """三个方向的实际姿态均参与旋翼、机身和机头投影。"""
    cam = canvas.camera
    forward, left, up = _body_axes(cam, 0, 0, 0)
    quarter = math.pi / 2
    assert (_body_axes(cam, 0, 0, quarter)[0] - left).manhattanLength() < 1e-8
    assert (_body_axes(cam, 0, quarter, 0)[0] + up).manhattanLength() < 1e-8
    assert (_body_axes(cam, quarter, 0, 0)[1] - up).manhattanLength() < 1e-8
    assert (cam.x_axis / cam.scale - forward).manhattanLength() < 1e-8
    canvas.set_pose((1, .2, 1, .6))
    level = canvas.grab().toImage()
    canvas.set_pose((1, .2, 1, .6), roll=.45, pitch=-.32)
    assert canvas.grab().toImage() != level and len(canvas.trace) == 1


def test_aircraft_size_is_independent_of_waypoint_proximity(canvas):
    """机体右侧出现近距离航点时，未被遮挡的左侧旋翼投影保持不变。"""
    canvas.set_view("俯视")
    canvas.set_pose((0, 0, 1, 0))
    center = canvas.camera.project(0, 0, 1).toPoint()
    left = QRect(center.x() - 30, center.y() - 30, 29, 60)
    expected = canvas.grab(left).toImage()
    canvas.set_route((Waypoint(22 / canvas._scale, 0, 1, 0),))
    assert canvas.grab(left).toImage() == expected


def test_flight_animation_only_moves_display_and_follow_camera(canvas, monkeypatch):
    """跨越航向正负 180° 时沿短弧移动，屏幕中间帧不能进入遥测历史。"""
    now = 1.0
    monkeypatch.setattr(route_canvas, "monotonic", lambda: now)
    canvas.set_pose((0, 0, 1, math.radians(179)), smooth=True)
    canvas.set_follow(True)
    now += .1
    target = (1, -.5, 1.2, math.radians(-179))
    canvas.set_pose(target, roll=.2, pitch=-.1, smooth=True)
    assert canvas._motion.isActive()
    now += route_canvas._PLAYBACK_DELAY - .05
    canvas._advance_motion()
    assert canvas._display_pose == pytest.approx((.5, -.25, 1.1, math.pi, .1, -.05))
    assert canvas.camera.focus == pytest.approx(canvas._display_pose[:3])
    assert canvas.pose == target and (canvas.roll, canvas.pitch) == (.2, -.1)
    assert list(canvas.trace) == [(0, 0, 1), target[:3]]
    canvas.grab()
    now += .06
    canvas._advance_motion()
    assert not canvas._motion.isActive()
    assert canvas._display_pose == (*target, .2, -.1)
    assert canvas.camera.focus == pytest.approx(target[:3])

    # 刷新长时间停顿或位置大幅跳变不生成穿过场景的虚构中间帧。
    now += 2
    canvas.set_pose((1.25, 0, 1, 0), smooth=True)
    assert not canvas._motion.isActive() and canvas._display_pose[0] == 1.25
    now += .1
    canvas.set_pose((50, 0, 1, 0), smooth=True)
    assert not canvas._motion.isActive() and canvas._display_pose[0] == 50
    canvas.set_pose((50.1, 0, 1, 0), smooth=True)
    canvas.hide()
    assert not canvas._motion.isActive() and canvas._display_pose[0] == 50.1


def test_follow_reuses_map_but_updates_points_and_history(canvas):
    """跟随平移必须同步点选和机体位置，不能每帧重建底图。"""
    canvas.set_route((Waypoint(1, 0, 1, 0),))
    canvas.set_pose((0, 0, 1, 0))
    canvas.set_follow(True)
    canvas.trace.extend((i / 1000, 0, 1) for i in range(300))
    canvas.grab()
    old_map = canvas._map
    center = canvas.centers[0]
    canvas.set_pose((.35, 0, 1, 0))
    canvas.grab()
    assert canvas._map is old_map
    assert canvas.centers[0] != center
    assert canvas.centers[0] == canvas.camera.project(1, 0, 1)
    assert canvas._rows_at(canvas.centers[0]) == [0]
    assert canvas._trail is not None
    canvas.set_pose((10, 0, 1, 0))
    canvas.grab()
    assert canvas._map is not old_map
    canvas.set_follow(False)
    canvas.grab()
    assert canvas._map is None


def test_corner_indicators_avoid_route_and_aircraft_and_hover_shows_pose(canvas, monkeypatch):
    """两点斜跨视口时，轴标和比例尺不覆盖端点。悬停无需改变选择。"""
    labels = {}
    draw = route_canvas._label

    def record(painter, center, text, color):
        labels[text] = center
        draw(painter, center, text, color)

    monkeypatch.setattr(route_canvas, "_label", record)
    # QTest.mouseMove 通过屏幕投递，离屏平台在 150% 下只有 533 个逻辑像素宽。
    canvas.resize(QSize(645, 429).boundedTo(canvas.screen().availableSize()))
    canvas.set_route((Waypoint(0, 0, 1.3, 0), Waypoint(3.1, 0, 1.3, math.pi / 2)))
    canvas.selected = 0
    _drag(canvas, Qt.MouseButton.LeftButton, -76, 0)
    canvas.fit_route()
    aircraft = QPointF(36, 37)
    canvas.set_pose((*canvas.camera.ground_at(aircraft), 0))
    labels.clear()
    canvas.grab()
    for text in ("X", "Y", "Z", f"{canvas.camera.grid_step:g} m"):
        pos = labels[text]
        assert all((pos - p).manhattanLength() > 25 for p in (*canvas.centers, aircraft))
    QTest.mouseMove(canvas, pos=canvas.centers[1].toPoint())
    canvas.grab()
    assert any("航点 2" in s and "90.0°" in s for s in labels)
    assert any("X 3.10" in s and "Y 0.00" in s and "Z 1.30" in s for s in labels)
    assert canvas.selected == 0
