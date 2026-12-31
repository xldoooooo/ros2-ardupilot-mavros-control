"""Exercise the isolated room's scan, contact and display contract without starting ROS."""

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from visual_simulation.capacity import _payload
from visual_simulation.geometry import CylinderDemo, boxes_at, recorded_room, room_walls
from visual_simulation.metrics import evaluate
from visual_simulation.preflight import prepare
from visual_simulation.recording import Recorder, Recording
from visual_simulation.scanner import clearance, first_hits, planned_clearance, scan
from visual_simulation.scene import load_scene
from visual_simulation.workbench.planning import PlanningReplay


def _spec():
    cfg = {"video": {"backend": "none"}, "native_planner": True, "strategy": "hover_on_obstacle"}
    return prepare("sitl", "cylinder", None, cfg, 42, manual=True)


def test_field_aircraft_selection_cannot_change_the_isolated_planner_launch(tmp_path, monkeypatch):
    """Inspect the command at the spawn boundary. Nothing from the overlay is executed."""
    from visual_simulation.sitl import stack

    monkeypatch.setenv("AIRCRAFT_ID", "uav001")
    monkeypatch.setenv("VISUAL_SIM_STACK", str(tmp_path))
    planner = tmp_path / "native planner"
    (tmp_path / "planner-root").write_text(str(planner))
    config = tmp_path / "config/aircraft/simulation/avoidance/planner.yaml"
    monkeypatch.setattr(stack, "sha256", Mock(return_value="test-digest"))
    spec = _spec()
    graph = stack.Stack(SimpleNamespace(path=tmp_path, manifest=spec, update=spec.update), tmp_path)
    graph.spawn = Mock()
    graph.start_planner()

    graph.spawn.assert_called_once()
    name, args = graph.spawn.call_args.args
    assert name == "planner" and args[-2:] == [planner, config]
    script = args[2]
    assert "ros2 launch avoidance_bridge avoidance.launch.py" in script
    assert 'config:="$2"' in script and "coordinate_mode:=identity" in script
    assert "cloud:=/simulation/scan" in script and "odom:=/mavros/local_position/odom" in script
    assert spec["planner"]["mode"] == "identity" and spec["planner"]["cloud"] == "/simulation/scan"


def test_missing_planner_blocks_only_the_explicit_native_session(tmp_path, monkeypatch):
    """Use an empty overlay to exercise the actual planner probe without contacting a host."""
    from visual_simulation.sitl import isolation, versions
    from visual_simulation.station_settings import prepare_session

    monkeypatch.setenv("VISUAL_SIM_STACK", str(tmp_path))
    monkeypatch.setattr(isolation, "runtime_paths", lambda backend: (None, {"VISUAL_SIM_STACK": str(tmp_path)}, []))
    monkeypatch.setattr(isolation, "probe_namespace", Mock())
    monkeypatch.setattr(versions, "visual_issues", Mock(return_value=[]))
    monkeypatch.setattr("visual_simulation.session.check_storage", Mock())
    straight = prepare_session(tmp_path, {})
    assert straight.strategies.keys() == {"straight"} and straight.options["video"]["backend"] == "none"
    with pytest.raises(ValueError, match="未找到原生规划器.*VISUAL_SIM_AVOIDANCE=1"):
        prepare_session(tmp_path, {"scene": "cylinder"})
    checked = versions.visual_issues.call_args.args[1]
    assert checked["native_planner"] and checked["strategy"] == "hover_on_obstacle"


def test_isolated_room_validation_and_scan_allowance():
    spec = _spec()
    assert spec["camera"] is None and spec["scene"]["name"] == "cylinder"
    _, sizes, rates = _payload(spec, True)
    assert sizes["scans"] > rates["scans"] >= 111 * 71 * 12 * 10
    config = spec["scene"]["world"]["cylinder_demo"]
    for field, value in (("automatic", 1), ("lower", [-2, -2, .3]), ("center_xy", [5.9, 0])):
        with pytest.raises(ValueError, match="圆柱"):
            load_scene({"world": {"cylinder_demo": dict(config, **{field: value}), "lidar": {}}})


def test_delayed_hover_gap_and_manual_override_are_applied_only_at_a_new_scan():
    demo = CylinderDemo(load_scene("cylinder")["world"]["cylinder_demo"])
    tick = 100_000_000
    with pytest.raises(ValueError):
        demo.request(True, 0)
    parked = [2., -2., .1]
    airborne = [2., -2., 1.5]
    demo.sample(0, parked)
    for i in (*range(1, 21), *range(30, 51)):
        assert demo.sample(i * tick, airborne)["cylinder"] is None
    added = demo.sample(51 * tick, airborne)
    assert added["revision"] == 1 and added["cylinder"]["center"] == pytest.approx([3.5, -2., 1.725])
    assert demo.request(False, 52 * tick) == 2
    with pytest.raises(ValueError):
        demo.request(True, 52 * tick)
    assert demo.sample(52 * tick, airborne) == added
    for i in range(53, 80):
        state = demo.sample(i * tick, airborne)
        assert state["cylinder"] is None and not state["automatic"]
    for xy in ([8., -2.], [np.nan, 0], [True, 0]):
        with pytest.raises(ValueError):
            demo.request(True, 80 * tick, xy)
    assert demo.request(True, 80 * tick, [4., -2.]) == 3
    assert demo.sample(81 * tick, airborne)["cylinder"]["center"][:2] == [4., -2.]


def test_first_return_occlusion_caps_and_fixed_world_sector_with_separate_registration():
    world = load_scene("cylinder")["world"]
    demo = CylinderDemo(world["cylinder_demo"])
    demo.sample(0, [0, 0, 0])
    demo.request(True, 1)
    pole = demo.sample(2, [0, 0, 1])["cylinder"]
    walls = list(room_walls(demo.bounds))
    rays = np.asarray([[1., 0, 0], [0, 0, 1], [0, 0, -1]])
    assert first_hits([0, 0, 1], rays, walls) == pytest.approx([6., 2.5, 1.25])
    assert first_hits([0, 0, 1], rays, [pole, *walls]) == pytest.approx([1.32, 2.5, 1.25])
    assert first_hits([1.5, 0, 1], rays, [pole]) == pytest.approx([.18, 2.5, 1.25])
    assert first_hits([1.5, 0, 4], rays, [pole]) == pytest.approx([np.inf, np.inf, .5])
    assert first_hits([0, .18, 1], rays[:1], [pole])[0] == pytest.approx(1.5)
    # A 90 degree FCU turn moves the mount to +Y. Fixed map rays still see the +X wall.
    pose = [0., 0., 1., 0., 0., np.pi / 2]
    estimate = [1., 2., 1., 0., 0., 0.]
    mount = dict(world["lidar"], offset=[.5, 0, 0])
    rng = np.random.default_rng(0)
    ret = scan(pose, pose, rays[:1], [*walls, pole], mount, rng, room=demo.bounds)
    np.testing.assert_allclose(ret, [[6., .5, 1.]])
    ret = scan(pose, estimate, rays[:1], walls, mount, rng, room=demo.bounds)
    np.testing.assert_allclose(ret, [[1.5, -4., 1.]])
    # An outside sensor sees unknown space even when its rays point back into the room.
    outside = scan([7., *pose[1:]], pose, np.vstack([rays, -rays]), walls, mount, rng, room=demo.bounds)
    assert outside.shape == (0, 3)


def test_swept_contact_uses_the_round_surface_and_only_applied_intervals(tmp_path):
    spec = _spec()
    config = spec["scene"]["world"]["cylinder_demo"]
    demo = CylinderDemo(config)
    parked = dict(t=0., **demo.sample(0, [0, 0, 0]))
    demo.request(True, 1)
    added = dict(t=1., **demo.sample(2, [0, 0, 1]))
    demo.request(False, 3)
    removed = dict(t=2., **demo.sample(4, [0, 0, 1]))
    rows = [parked, added, removed]
    shapes = recorded_room(config, rows)
    assert "active_s" not in added["cylinder"]
    assert len(boxes_at(shapes, 1.)) == 7 and len(boxes_at(shapes, 2.)) == 6
    corner = [1.65, .15, 1., 0., 0., 0.]
    gap = np.hypot(.15, .15) - .18
    assert clearance([{"t": 1., "pose": corner}], shapes)["center_m"] == pytest.approx(gap)
    segment = {k: [v, 0., 0., 0.] for k, v in zip("xyz", corner[:3], strict=True)}
    plan = {"t": 1., "sequence": 1, "ready": True, "segments": [dict(segment, duration=.5)]}
    assert planned_clearance([plan], shapes)["center_m"] == pytest.approx(gap)
    rec = Recorder(tmp_path / "case", **spec)
    try:
        for row in rows:
            rec.append("scans", **row)
        for t in (0., 3.):
            rec.append("truth", t, pose=[t, 0., 1., 0., 0., 0.], stamp_ns=rec.started_ns + round(t * 1e9))
    finally:
        rec.close("cancelled")
    actual = evaluate(Recording(rec.path, metrics_only=True))["clearance"]
    assert actual["collision"] and actual["box"] == "cylinder" and actual["t"] == pytest.approx(1.5, abs=1e-4)


@pytest.fixture
def source(tmp_path):
    from visual_simulation.sitl.lidar import Lidar

    rec = SimpleNamespace(path=tmp_path, manifest=_spec(), event=Mock(), streams={},
                          seconds=lambda ns: ns * 1e-9)
    rec.append = lambda stream, t, **row: rec.streams.setdefault(stream, []).append(dict(t=t, **row))
    rec.at = Recording.at.__get__(rec)
    rec.manifest["planner"] = {"frame": "map", "mode": "identity"}
    return Lidar(Mock(), rec)


def test_published_cloud_execution_and_rewind_share_the_same_samples(source, tmp_path, monkeypatch):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    from visual_simulation.sitl import lidar

    now = 1_000_000_000
    monkeypatch.setattr(lidar, "time", SimpleNamespace(time_ns=lambda: now))
    node, rec = source.node, source.rec
    assert node.create_publisher.call_args.args[1] == "/simulation/scan"
    parked = [0., 0., 0., 0., 0., 0.]
    node.feed.scan = now, parked, parked
    source.publish()
    assert source.fresh and source.set_obstacle(True) == 1
    source.publish()
    assert len(rec.streams["scans"]) == 1
    now += 100_000_000
    node.feed.scan = now, parked, parked
    source.publish()
    msg = source.sender.publish.call_args.args[0]
    assert msg.header.frame_id == "map" and msg.width == 111 * 71
    points = np.frombuffer(msg.data, dtype="<f4").reshape(-1, 3)
    assert points[len(points) // 2, 0] == pytest.approx(1.32)
    path = Path()
    path.header = msg.header
    path.poses = [PoseStamped(), PoseStamped()]
    path.poses[1].pose.position.x = 3.
    source.execution(path)
    rec.append("status", 1.1, avoidance_state=2)
    view = PlanningReplay()
    view.live(tmp_path, source.preview, 1.12, executing=True)
    np.testing.assert_array_equal(view.xyz, points)
    np.testing.assert_array_equal(view.execution, [[0., 0., 0.], [3., 0., 0.]])
    view.live(tmp_path, source.preview, 1.12, executing=False, cloud=False)
    assert view.cylinder and view.execution is view.xyz is None
    path.header.stamp.nanosec += 10_000_000
    source.execution(path)
    assert len(list((tmp_path / "scans/paths").glob("*.npy"))) == 1
    path.header.stamp.nanosec += 10_000_000
    path.poses = []
    source.execution(path)
    assert source.preview["execution"]["count"] == 0
    source.set_obstacle(False)
    now += 100_000_000
    node.feed.scan = now, parked, parked
    source.publish()
    view.seek(rec, 1.21)
    assert view.lines is view.cylinder is None
    np.testing.assert_allclose(view.xyz[len(view.xyz) // 2], [6., 0., 0.])
    view.seek(rec, 1.105)
    assert view.cylinder and view.lines[-1, 0] == 3.
    view.seek(rec, 1.13)
    assert view.cylinder and view.lines is None
    view.seek(rec, 1.01)
    assert view.lines is view.cylinder is None and view.xyz[len(points) // 2, 0] == pytest.approx(6.)
    now += 600_000_000
    node.feed.scan = now - 550_000_000, parked, parked
    source.publish()
    assert not source.fresh and len(rec.streams["scans"]) == 3
    with pytest.raises(ValueError, match="有效扫描"):
        source.set_obstacle(True)
    view.live(tmp_path, source.preview, 1.8, executing=True)
    assert view.xyz is view.lines is view.cylinder is None


def test_controller_heartbeat_and_coordinate_changes_do_not_revive_old_paths(source):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    from guided_interfaces.msg import AvoidanceResult

    paths = source.rec.streams
    result = AvoidanceResult(controller_session="a", task_revision=5, request_id=6, waypoint_index=3,
                             bridge_session="bridge", planner_session="native", coordinate_revision=2)
    result.header.frame_id = "map"
    result.header.stamp.sec = 1
    source.result(result)
    plan = paths["plans"][-1]
    assert (plan["controller_session"], plan["task_revision"], plan["waypoint_index"], plan["request"]) == (
        "a", 5, 3, 6)
    assert (plan["bridge_session"], plan["session"], plan["coordinate_revision"], plan["frame"]) == (
        "bridge", "native", 2, "map")
    path = Path(poses=[PoseStamped(), PoseStamped()])
    path.header.frame_id = "map"
    path.header.stamp.sec = 2
    source.execution(path)
    result.header.stamp.sec = 3
    result.controller_session = ""  # Empty on the bridge's regular capability heartbeat.
    source.result(result)
    assert paths["executed_paths"][-1]["count"] == 2
    result.controller_session = "b"
    source.result(result)
    source.execution(path)  # Delayed data from the previous controller.
    assert paths["executed_paths"][-1]["path"] is None
    path.header.stamp.sec = 4
    source.execution(path)
    assert paths["executed_paths"][-1]["count"] == 2
    result.header.stamp.sec = 5
    result.coordinate_revision += 1
    source.result(result)
    assert paths["executed_paths"][-1]["path"] is None
    path.header.stamp.sec = 6
    path.poses[-1].header.frame_id = "fcu_local"
    source.execution(path)
    assert paths["executed_paths"][-1]["path"] is None


def test_read_only_map_and_3d_shapes_follow_the_applied_pole(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    from PySide6.QtWidgets import QApplication

    from visual_simulation.render3d import _demo_room, position
    from visual_simulation.workbench.map_view import MapView

    app = QApplication.instance() or QApplication([])
    scene = load_scene("cylinder")
    demo = CylinderDemo(scene["world"]["cylinder_demo"])
    demo.sample(0, [.4, .1, 0.])
    demo.request(True, 1)
    row = dict(t=1., **demo.sample(2, [.4, .1, 1.]))
    view = MapView()
    try:
        view.read_only = True
        view.set_scene(scene)
        view.show_layer["waypoints"].setChecked(False)
        view.planning.live(tmp_path, row, 1., cloud=False)
        view.display(1., {}, [])
        painter = Mock()
        view._geometry(painter)
        center = row["cylinder"]["center"]
        radius = demo.config["radius_m"] * view.scale
        painter.drawEllipse.assert_called_once_with(view.screen(center), radius, radius)
        edges = list(_demo_room(demo.config, view.planning.anchor, view.planning.cylinder))
        assert len(edges) == 13 and edges[-1]["shape"] == "#Cylinder" and edges[-1]["at"] == position(center)
        view.planning.live(tmp_path, dict(row, cylinder=None), 1., cloud=False)
        painter.reset_mock()
        view._geometry(painter)
        painter.drawEllipse.assert_not_called()
    finally:
        view.close()
        app.processEvents()
