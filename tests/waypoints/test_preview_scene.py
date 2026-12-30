"""ground_station 场景只读订阅和撤销回归。离线测试使用真实消息对象，隔离子进程检验 DDS 退出。"""

from __future__ import annotations

import math
import os
import struct
import subprocess
import sys
from dataclasses import replace
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray

from ground_station_core.config import HARDWARE_DOMAIN_ID, SIMULATION_DOMAIN_ID
from ground_station_core.models import VehicleSnapshot
from ground_station_core.qt_ui import odin_readout, preview_scene
from ground_station_core.qt_ui.preview_scene import (
    PreviewScene,
    SceneFrame,
    SceneObstacle,
)
from ground_station_core.ros_controller import task_waypoint_to_local
from guided_interfaces.msg import AvoidanceResult, ControlStatus

_ACTIVE = VehicleSnapshot(
    onboard_available=True, connected=True, local_position_valid=True,
    avoidance_state=ControlStatus.AVOIDANCE_EXECUTING,
)


@pytest.fixture
def scene(monkeypatch):
    """记录订阅器创建次数，手动驱动接收单调时钟。"""
    now = [100.0]
    started = []
    monkeypatch.setattr(preview_scene, "monotonic", lambda: now[0])
    monkeypatch.setattr(preview_scene._Subscriber, "start", lambda self: started.append(self))
    reader = PreviewScene()
    yield reader, started, now
    reader.close()


def _path(frame="map", point=(1.0, 2.0, 3.0)):
    message = Path()
    message.header.frame_id = frame
    for p in (point, (2.0, 3.0, 4.0)):
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p
        message.poses.append(pose)
    return message


def _marker(action=Marker.ADD, index=0):
    item = Marker(ns="simulation_cylinder", id=index, action=action, type=Marker.CYLINDER)
    item.header.frame_id = "map"
    item.pose.position.x, item.pose.position.y, item.pose.position.z = 1.5, 0.0, 1.625
    item.scale.x, item.scale.y, item.scale.z = 0.36, 0.36, 3.75
    return item


def _cloud(frame="map", big=False):
    """非顺序字段、行内填充和非有限样本，用于验证读取偏移。"""
    message = PointCloud2(width=1, height=2, point_step=16, row_step=20, is_bigendian=big)
    message.header.frame_id = frame
    message.fields = [
        PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
        for i, axis in enumerate("yzx")
    ]
    pack = struct.Struct((">" if big else "<") + "fff8x").pack
    message.data = pack(2.0, 3.0, 1.0) + pack(0.0, math.nan, 0.0)
    return message


def test_one_listener_per_active_domain_and_no_late_events_after_switch(scene):
    reader, started, _ = scene
    for mode, domain in (("none", None), ("simulation", None), ("hardware", SIMULATION_DOMAIN_ID),
                         ("simulation", HARDWARE_DOMAIN_ID), ("none", HARDWARE_DOMAIN_ID)):
        assert reader.refresh(_ACTIVE, mode, domain) == SceneFrame()
    assert not started
    for _ in range(20):
        reader.refresh(_ACTIVE, "simulation", SIMULATION_DOMAIN_ID)
    assert len(started) == 1
    old = started[0]
    old._on_path(_path())
    assert reader.refresh(_ACTIVE, "simulation", SIMULATION_DOMAIN_ID).path
    assert reader.refresh(_ACTIVE, "hardware", HARDWARE_DOMAIN_ID) == SceneFrame()
    assert old.stopping.is_set()
    old._on_path(_path())
    assert not reader.refresh(_ACTIVE, "hardware", HARDWARE_DOMAIN_ID).path
    reader.refresh(_ACTIVE, "none", None)
    assert len(started) == 2 and started[-1].stopping.is_set()


def test_simulation_obstacle_identity_dimensions_delete_and_expiry(scene):
    reader, started, clock = scene

    def frame():
        return reader.refresh(_ACTIVE, "simulation", SIMULATION_DOMAIN_ID)

    frame()
    receiver = started[0]
    receiver._on_markers(MarkerArray(markers=[_marker(), _marker(index=1), _marker(Marker.DELETE)]))
    assert frame().obstacles == (SceneObstacle((1.5, 0.0, 1.625), 0.18, 3.75),)
    receiver._on_markers(MarkerArray(markers=[_marker(Marker.DELETEALL)]))
    assert not frame().obstacles
    invalid = _marker()
    invalid.scale.z = -1.0
    wrong = _marker(index=1)
    wrong.header.frame_id = "camera"
    receiver._on_markers(MarkerArray(markers=[invalid, wrong]))
    assert not frame().obstacles
    receiver._on_markers(MarkerArray(markers=[_marker()]))
    clock[0] += 0.81
    assert not frame().obstacles


@pytest.mark.parametrize("state", [
    ControlStatus.AVOIDANCE_DISABLED, ControlStatus.AVOIDANCE_WAITING,
    ControlStatus.AVOIDANCE_BRAKING, ControlStatus.AVOIDANCE_LAND,
])
def test_only_fresh_executing_path_is_visible_and_revocation_is_final(scene, state):
    reader, started, clock = scene

    def frame(snapshot=_ACTIVE):
        return reader.refresh(snapshot, "simulation", SIMULATION_DOMAIN_ID)

    inactive = replace(_ACTIVE, avoidance_state=state)
    frame(inactive)
    receiver = started[0]
    receiver._on_path(_path())
    assert not frame().path
    for revoked in (Path(), _path("fcu_local"), _path(point=(1.0, math.nan, 0.0))):
        receiver._on_path(_path())
        assert frame().path == ((1.0, 2.0, 3.0), (2.0, 3.0, 4.0))
        receiver._on_path(revoked)
        assert not frame().path
    receiver._on_path(_path())
    assert not frame(inactive).path and not frame().path
    receiver._on_path(_path())
    clock[0] += 0.81
    assert not frame().path
    clock[0] += 0.81
    receiver._on_path(_path())
    assert not frame().path
    receiver._on_path(_path())
    assert not frame(replace(_ACTIVE, status_age_seconds=0.81)).path
    assert receiver.stopping.is_set() and not frame().path


@pytest.mark.parametrize("field,value", [
    ("bridge_session", "other"), ("planner_session", "other"), ("coordinate_revision", 2),
    ("controller_session", "other"),
])
def test_planning_identity_change_clears_every_layer_but_heartbeat_does_not(scene, field, value):
    reader, started, _ = scene

    def frame():
        return reader.refresh(_ACTIVE, "simulation", SIMULATION_DOMAIN_ID, cloud=True)

    frame()
    receiver = started[0]
    result = AvoidanceResult(bridge_session="b", planner_session="p", coordinate_revision=1,
                             controller_session="controller")
    receiver._on_result(result)
    receiver._on_path(_path())
    receiver._on_markers(MarkerArray(markers=[_marker()]))
    receiver._on_cloud(_cloud())
    result.controller_session = ""
    receiver._on_result(result)
    current = frame()
    assert current.obstacles and current.path and current.cloud
    setattr(result, field, value)
    receiver._on_result(result)
    reader.refresh(replace(_ACTIVE, status_age_seconds=0.2), "simulation", SIMULATION_DOMAIN_ID, cloud=True)
    receiver._on_path(_path())
    current = frame()
    assert not current.obstacles and not current.path and not current.cloud
    receiver._on_path(_path())
    assert frame().path


def test_map_requires_fcu_local_and_uses_current_inverse_rotation_and_translation(scene):
    reader, started, _ = scene
    snapshot = replace(_ACTIVE, navigation_frame="map", navigation_map="A",
                       task_to_local=(10.0, 8.0, 2.0, 0.0, 0.0, 3.0, 3.0))

    def frame(sample=snapshot):
        return reader.refresh(sample, "hardware", HARDWARE_DOMAIN_ID, cloud=True)

    frame()
    receiver = started[0]
    receiver._on_path(_path())
    receiver._on_cloud(_cloud())
    assert not frame().path and not frame().cloud
    receiver._on_path(_path("fcu_local"))
    receiver._on_cloud(_cloud("fcu_local", True))
    assert frame().path[0] == pytest.approx((-6.0, 9.0, 1.0))
    assert frame().cloud[0] == pytest.approx(frame().path[0])
    moved = replace(snapshot, task_to_local=(3.0, 4.0, 5.0, 0.2, 0.7, -0.1, 0.5))
    task_point = frame(moved).path[0]
    assert task_waypoint_to_local((*task_point, 0.0), moved)[:3] == pytest.approx((1.0, 2.0, 3.0))
    assert len(started) == 1
    assert not frame(replace(snapshot, navigation_map="B")).path
    assert receiver.stopping.is_set()
    for broken in ((0.0,) * 7, (0.0,) * 6, (math.inf,) + (1.0,) * 6):
        assert "变换无效" in frame(replace(snapshot, task_to_local=broken)).reason
    assert not frame(replace(snapshot, endpoint_conflict=True)).path


def test_optional_cloud_clear_reenable_and_freshness(scene):
    reader, started, clock = scene

    def frame(enabled):
        return reader.refresh(_ACTIVE, "hardware", HARDWARE_DOMAIN_ID, cloud=enabled)

    frame(False)
    receiver = started[0]
    receiver._on_cloud(_cloud())
    assert not frame(True).cloud
    receiver._on_cloud(_cloud())
    assert frame(True).cloud == ((1.0, 2.0, 3.0),)
    assert not frame(False).cloud and not frame(True).cloud
    receiver._on_cloud(_cloud())
    clock[0] += 1.51
    assert not frame(True).cloud
    bad = _cloud()
    bad.data = bad.data[:8]
    receiver._on_cloud(bad)
    assert not frame(True).cloud
    assert len(started) == 1


def test_raw_odin_lifetime_and_frames_are_independent_of_display_projection(scene, monkeypatch):
    """原始定位使用自己的 odom 与收包时刻，地图转换、FCU 无效与切域各自处理。"""
    reader, started, clock = scene
    monkeypatch.setattr(odin_readout, "monotonic", lambda: clock[0])
    sample = replace(_ACTIVE, navigation_frame="map", task_to_local=(10., 20., 30., 0., 0., 0., 1.))

    def refresh(state=sample, enabled=True):
        return reader.refresh(state, "hardware", HARDWARE_DOMAIN_ID, odin=enabled)

    publishers = [1]
    callbacks = {}
    removed = []

    def subscribe(kind, topic, callback, qos):
        assert kind is Odometry and topic == "/odin1/odometry_highfreq"
        assert qos.depth == 1 and qos.reliability == ReliabilityPolicy.BEST_EFFORT
        callbacks[topic] = callback
        return SimpleNamespace(get_publisher_count=lambda: publishers[0])

    node = SimpleNamespace(create_subscription=subscribe, destroy_subscription=removed.append)
    refresh(enabled=False)
    feed = started[0].odin
    feed.sync(node, None)
    assert not callbacks and reader.odin is None
    refresh()
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    feed.sync(node, qos)
    receive = callbacks[odin_readout.ODIN_TOPIC]
    message = Odometry(child_frame_id="fcu")
    message.header.frame_id = "odom"
    position = message.pose.pose.position
    position.x, position.y, position.z = 1.2, -2.3, 0.4
    rotation = message.pose.pose.orientation
    rotation.z, rotation.w = 2., 2.
    receive(message)
    refresh()
    assert reader.odin.pose == pytest.approx((1.2, -2.3, 0.4, 90., 0., 0.))
    clock[0] += 1.0
    refresh()
    assert reader.odin.pose is None and "超时" in reader.odin.reason
    for field, value in ((message, "imu"), (message.header, "map")):
        key = "child_frame_id" if field is message else "frame_id"
        original = getattr(field, key)
        setattr(field, key, value)
        receive(message)
        refresh()
        assert reader.odin.pose is None and "坐标系" in reader.odin.reason
        setattr(field, key, original)
    rotation.z, rotation.w = 0., 0.
    receive(message)
    refresh()
    assert reader.odin.pose is None and "无效" in reader.odin.reason
    rotation.w = 1.
    publishers[0] = 2
    receive(message)
    refresh()
    assert reader.odin.pose is None and "多个" in reader.odin.reason
    publishers[0] = 1
    receive(message)
    refresh(enabled=False)
    feed.sync(node, qos)
    assert reader.odin is None and len(removed) == 1
    refresh()
    assert reader.odin.pose is None
    invalid = replace(sample, local_position_valid=False)
    refresh(invalid)
    assert started[0].stopping.is_set()
    started[-1].odin.sync(node, qos)
    callbacks[odin_readout.ODIN_TOPIC](message)
    started[-1]._on_path(_path("fcu_local"))
    assert refresh(invalid) == SceneFrame()
    assert reader.odin.pose[:3] == (1.2, -2.3, 0.4)
    refresh(replace(sample, endpoint_conflict=True))
    assert reader.odin is None and started[-1].stopping.is_set()


def test_dense_cloud_samples_existing_points_without_altering_source():
    """从桥上限的一万点按原索引取样，保留 XYZ 顺序，不插值补点。"""
    message = _cloud()
    message.width, message.height, message.row_step = 10000, 1, 160000
    message.data = b"".join(struct.pack("<fff4x", 2.0, 3.0, float(i)) for i in range(10000))
    points = preview_scene._cloud_points(message)
    assert len(points) == preview_scene._CLOUD_LIMIT
    assert all(p == (i * 10000 // len(points), 2.0, 3.0) for i, p in enumerate(points))
    assert len(message.data) == 160000


@pytest.mark.parametrize("mode,domain", [("simulation", SIMULATION_DOMAIN_ID), ("hardware", HARDWARE_DOMAIN_ID)])
def test_direct_subscription_qos_and_optional_cloud_lifetime(scene, mode, domain):
    """只提供订阅 API，任何发布、控制客户端或额外状态订阅都会导致断言失败。"""
    reader, started, _ = scene
    reader.refresh(_ACTIVE, mode, domain)
    receiver = started[0]
    live = {}
    created = []
    options = iter((True, True, False, False))

    def subscribe(_kind, name, _callback, qos):
        assert name not in live
        live[name] = qos
        created.append(name)
        return name

    def spin_once(**_kwargs):
        enabled = next(options, None)
        if enabled is None:
            receiver.stopping.set()
        else:
            reader.refresh(_ACTIVE, mode, domain, cloud=enabled)

    removed = []
    node = SimpleNamespace(create_subscription=subscribe, destroy_subscription=lambda name: removed.append(live.pop(name)))
    receiver._listen(node, SimpleNamespace(spin_once=spin_once))
    expected = {"/onboard_control/avoidance_path", "/onboard_control/avoidance_result"}
    if mode == "simulation":
        expected.add("/simulation/obstacles")
    assert live.keys() == expected
    assert all(q.depth == 1 and q.reliability == ReliabilityPolicy.RELIABLE
               and q.durability == DurabilityPolicy.VOLATILE for q in live.values())
    assert created.count("/onboard_control/obstacle_preview") == len(removed) == 1
    assert removed[0].reliability == ReliabilityPolicy.BEST_EFFORT


@pytest.mark.integration
def test_fast_exit_after_native_subscriber_starts():
    """原生库卸载前须释放订阅。子进程有意在 close 后立即退出，不用 sleep 掩盖竞态。"""
    script = """
import time
import rclpy
from ground_station_core.config import INTERFACE_PREFIX, SIMULATION_DOMAIN_ID
from ground_station_core.models import VehicleSnapshot
from ground_station_core.qt_ui.preview_scene import PreviewScene

rclpy.init(domain_id=SIMULATION_DOMAIN_ID)
probe = rclpy.create_node("native_preview_exit_probe")
scene = PreviewScene()
try:
    sample = VehicleSnapshot(connected=True, onboard_available=True, local_position_valid=True)
    deadline = time.monotonic() + 5
    while not probe.count_subscribers(f"{INTERFACE_PREFIX}/avoidance_path"):
        frame = scene.refresh(sample, "simulation", SIMULATION_DOMAIN_ID)
        assert not frame.reason and time.monotonic() < deadline, frame.reason
        time.sleep(0.01)
finally:
    scene.close()
    probe.destroy_node()
    rclpy.shutdown()
"""
    subprocess.run(
        [sys.executable, "-c", script], check=True, timeout=15,
        env={**os.environ, "GROUND_STATION_INTERFACE_PREFIX": "/station_preview_exit_probe",
             "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"},
    )
