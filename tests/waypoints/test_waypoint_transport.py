"""航点请求、终态进度与 RViz 预览的 ROS 客户端回归。"""

from __future__ import annotations

import math
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest
from ground_station_core.command_transport import CommandEndpoints, ServiceEndpoint
from ground_station_core.config import INTERFACE_VERSION, LINE_FOLLOW_PROTOCOL
from ground_station_core.ros_connection import _path_interfaces_compatible
from ground_station_core.ros_session import RosSession
from ground_station_core.waypoint_io import Waypoint
from ground_station_core.models import CommandRequest, MotionGuardMode, MotionGuardState, VehicleSnapshot
from ground_station_core.ros_controller import (
    GroundStationRosController,
    PREVIEW_FRAME_ID,
    VEHICLE_POSE_TOPIC,
    WAYPOINT_MARKERS_TOPIC,
    WAYPOINT_PATH_TOPIC,
    _line_interfaces_compatible,
    _tag_search_interfaces_compatible,
)


def test_submission_and_preview_keep_legacy_exports():
    """旧客户端和预览入口与纯业务校验共用实现。"""
    from ground_station_core import ros_controller, route_tag_upload, waypoint_preview, waypoint_submission
    from ground_station_core.waypoint_coordinates import task_waypoint_to_local

    assert ros_controller.task_waypoint_to_local is waypoint_preview.task_waypoint_to_local is task_waypoint_to_local
    assert ros_controller.validate_waypoint_task is waypoint_submission.validate_waypoint_task
    assert ros_controller.validate_tag_search is waypoint_submission.validate_tag_search
    assert route_tag_upload.validate_route_tags is waypoint_submission.validate_route_tags


def test_waypoint_result_keeps_authoritative_terminal_progress() -> None:
    """本地结果队列必须保留机载终态的航点计数。"""
    controller = GroundStationRosController(source_id="pytest-waypoint-result")

    controller._command_results.submitted(CommandRequest(7, "waypoints", lease_generation=41), controller.source_id)
    controller._command_results.ingest(
        SimpleNamespace(
            source_id=controller.source_id,
            sequence=7, lease_generation=41,
            command="waypoints",
            message="航点任务完成",
            final=True,
            waypoint_index=3,
            waypoint_count=3,
        ),
        successful=True,
    )

    result = controller.results_after(0)[0]
    assert result.source_id == controller.source_id
    assert result.ticket == 7
    assert result.waypoint_index == 3
    assert result.waypoint_count == 3


def test_waypoint_request_preserves_all_locked_choices() -> None:
    """策略、命令生成、跟踪控制和运动保护必须作为独立字段原子排队。"""
    controller = GroundStationRosController(source_id="pytest-waypoint-methods")

    controller.request_waypoints(
        ((4.0, 0.0, 1.5, 0.0),),
        strategy=2,
        reference_generator=3,
        tracking_controller=1,
    )

    queued = controller._command_queue.get_nowait()
    assert queued.argument == {
        "waypoints": ((4.0, 0.0, 1.5, 0.0),),
        "strategy": 2,
        "reference_generator": 3,
        "tracking_controller": 1,
        "motion_guard": 0,
        "photo_nos": (),
        "coordinate_frame": "odom",
        "local_coordinates": False,
        "tag_search": False,
    }


def test_waypoint_transport_writes_all_method_fields_to_ros_request() -> None:
    """队列中的四项选择必须进入同一个 ExecuteWaypoints 服务请求。"""

    class FakeWaypoint:
        """提供 ExecuteWaypoints 所需的最小几何字段。"""

        def __init__(self) -> None:
            self.position = SimpleNamespace(x=0.0, y=0.0, z=0.0)
            self.yaw = 0.0

    class FakeRequest:
        """保存地面站写入的完整航点服务载荷。"""

        def __init__(self) -> None:
            self.stamp = None
            self.source_id = ""
            self.sequence = 0
            self.ttl_ms = 0
            self.flight_strategy = 0
            self.reference_generator = 0
            self.tracking_controller = 0
            self.waypoints: list[FakeWaypoint] = []

    class FakeClient:
        """记录异步服务请求，不伪造执行终态。"""

        def __init__(self) -> None:
            self.requests: list[FakeRequest] = []

        @staticmethod
        def service_is_ready() -> bool:
            return True

        def call_async(self, request: FakeRequest) -> object:
            self.requests.append(request)
            return SimpleNamespace(done=lambda: False)

    class FakeNow:
        """提供 builtin time 消息的最小替身。"""

        @staticmethod
        def to_msg() -> object:
            return object()

    controller = GroundStationRosController(source_id="gcs-waypoint-transport")
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
        lease_grant_sequence=controller._lease.next_sequence(),
        control_authority=True, lease_generation=41,
        lease_owner="gcs-waypoint-transport",
    )
    controller._state._last_status_time = time.monotonic()
    controller.enable_control()
    ticket = controller.request_waypoints(
        (
            (4.0, -1.0, 1.5, 0.25),
            Waypoint(5.0, 0.0, 1.5, 0.0, is_inspection=True),
            Waypoint(6.0, 0.0, 1.5, 0.0, False, True, 7, True),
            Waypoint(7.0, 0.0, 1.5, 0.0, True, True, 7, False),
        ),
        strategy=2,
        reference_generator=3,
        tracking_controller=1,
        photo_nos=("客户/A-7", "inspection", "calibration", "combined"),
    )
    client = FakeClient()
    transport = controller._command_transport(CommandEndpoints(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: FakeNow())),
        waypoints=ServiceEndpoint(client, FakeRequest), waypoint_type=FakeWaypoint,
    ))
    transport.send_one()

    assert ticket in transport.pending_deadlines()
    assert len(client.requests) == 1
    request = client.requests[0]
    assert request.flight_strategy == 2
    assert request.reference_generator == 3
    assert request.tracking_controller == 1
    assert request.motion_guard == MotionGuardMode.MONITOR
    waypoint = request.waypoints[0]
    assert (waypoint.position.x, waypoint.position.y, waypoint.position.z) == (
        4.0,
        -1.0,
        1.5,
    )
    assert waypoint.yaw == 0.25
    assert waypoint.has_photo_no
    assert waypoint.photo_no == "客户/A-7"
    assert [(point.is_inspection, point.is_calibration, point.calibration_tag_id, point.continue_window)
            for point in request.waypoints] == [
        (False, False, 0, False), (True, False, 0, False),
        (False, True, 7, True), (True, True, 7, False),
    ]


@pytest.mark.parametrize("navigation_frame", ["odom", "map"])
def test_waypoint_preview_builds_retained_markers_path_and_live_pose(navigation_frame, monkeypatch) -> None:
    """预览生成球/编号/直线路径，且不进入飞行命令或租约序号通道。"""
    from builtin_interfaces.msg import Time
    from rclpy.qos import DurabilityPolicy
    from visualization_msgs.msg import Marker

    class FakePublisher:
        """保存消息与 QoS，模拟 rclpy publisher。"""

        def __init__(self, topic: str, qos: object) -> None:
            self.topic = topic
            self.qos = qos
            self.messages: list[object] = []

        def publish(self, message: object) -> None:
            self.messages.append(message)

    class FakeNow:
        """提供标准 builtin_interfaces/Time。"""

        @staticmethod
        def to_msg() -> Time:
            return Time(sec=123, nanosec=456)

    class FakeNode:
        """按话题创建可审计的假 publisher。"""

        def __init__(self) -> None:
            self.publishers: dict[str, FakePublisher] = {}

        @staticmethod
        def get_clock() -> object:
            return SimpleNamespace(now=lambda: FakeNow())

        def create_publisher(
            self, _message_type: object, topic: str, qos: object
        ) -> FakePublisher:
            publisher = FakePublisher(topic, qos)
            self.publishers[topic] = publisher
            return publisher

    controller = GroundStationRosController(source_id="gcs-preview-message")
    monkeypatch.setattr(RosSession, "domain_id", 231)
    controller._session.mark_ready()
    controller._state._snapshot = VehicleSnapshot(
        navigation_frame=navigation_frame,
        task_to_local=(10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    )
    expected_frame = "fcu_local" if navigation_frame == "map" else PREVIEW_FRAME_ID
    node = FakeNode()
    publishers = None
    waypoints = (
        (1.0, -2.0, 3.0, 0.0),
        (4.0, 5.0, 6.0, math.pi / 2.0),
    )

    assert controller.publish_waypoint_preview(waypoints)
    assert controller._next_ticket == 1
    assert controller._command_queue.empty()
    publishers = controller._preview.send_one(node, controller.snapshot, publishers)

    marker_publisher = node.publishers[WAYPOINT_MARKERS_TOPIC]
    path_publisher = node.publishers[WAYPOINT_PATH_TOPIC]
    pose_publisher = node.publishers[VEHICLE_POSE_TOPIC]
    assert marker_publisher.qos.durability is DurabilityPolicy.TRANSIENT_LOCAL
    assert path_publisher.qos.durability is DurabilityPolicy.TRANSIENT_LOCAL
    marker_array = marker_publisher.messages[-1]
    assert len(marker_array.markers) == 5
    assert marker_array.markers[0].action == Marker.DELETEALL
    assert [marker_array.markers[index].text for index in (2, 4)] == ["1", "2"]
    path = path_publisher.messages[-1]
    assert path.header.frame_id == expected_frame
    assert path.header.stamp == Time()
    assert all(marker.header.frame_id == expected_frame for marker in marker_array.markers)
    assert all(marker.header.stamp == Time() for marker in marker_array.markers)
    assert all(pose.header.frame_id == expected_frame for pose in path.poses)
    assert len(path.poses) == 2
    assert path.poses[0].pose.position.x == (11.0 if navigation_frame == "map" else 1.0)
    assert math.isclose(path.poses[1].pose.orientation.z, math.sqrt(0.5))
    assert math.isclose(path.poses[1].pose.orientation.w, math.sqrt(0.5))

    status = SimpleNamespace(
        header=SimpleNamespace(stamp=Time(sec=8141, nanosec=123)),
        local_position_valid=True,
        navigation_frame=navigation_frame,
        navigation_ready=True,
        position=SimpleNamespace(x=7.0, y=8.0, z=9.0),
        roll=0.0,
        pitch=0.0,
        yaw=math.pi / 2.0,
    )
    publishers.publish_pose(status)
    pose = pose_publisher.messages[-1]
    assert pose.header.frame_id == expected_frame
    assert pose.header.stamp == status.header.stamp
    assert (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z) == (
        7.0,
        8.0,
        9.0,
    )
    assert math.isclose(pose.pose.orientation.z, math.sqrt(0.5))
    assert math.isclose(pose.pose.orientation.w, math.sqrt(0.5))

    # 地图 TF 用 Odin 设备秒；静态航点不能按地面 wall-clock 查询造成外推失败。
    if navigation_frame == "map":
        from geometry_msgs.msg import TransformStamped
        from rclpy.time import Time as RosTime
        from tf2_ros import Buffer, ExtrapolationException

        buffer = Buffer()
        transform = TransformStamped(child_frame_id="map")
        transform.header.frame_id = "odom"
        transform.transform.translation.x = 10.0
        transform.transform.rotation.w = 1.0
        for second in (8140, 8141):
            transform.header.stamp.sec = second
            buffer.set_transform(transform, "odin")
        transform = TransformStamped(child_frame_id="fcu_local")
        transform.header.frame_id = "odom"
        transform.transform.rotation.w = 1.0
        buffer.set_transform_static(transform, "onboard_control")
        with pytest.raises(ExtrapolationException):
            buffer.lookup_transform("map", expected_frame, RosTime(seconds=1793093372))
        display_transform = buffer.lookup_transform(
            "map", expected_frame, RosTime.from_msg(path.header.stamp)
        )
        assert display_transform.transform.translation.x + path.poses[0].pose.position.x == 1.0

        # 设备重启归零后旧 Buffer 拒收新地图；重开显示进程的全新缓存才能采用该变换。
        rebooted_map = TransformStamped(child_frame_id="map")
        rebooted_map.header.frame_id = "odom"
        rebooted_map.header.stamp.sec = 1
        rebooted_map.transform.translation.x = 20.0
        rebooted_map.transform.rotation.w = 1.0
        buffer.set_transform(rebooted_map, "odin")
        assert buffer.lookup_transform("map", expected_frame, RosTime()).transform.translation.x == -10.0
        fresh_buffer = Buffer()
        fresh_buffer.set_transform(rebooted_map, "odin")
        fresh_buffer.set_transform_static(transform, "onboard_control")
        assert fresh_buffer.lookup_transform("map", expected_frame, RosTime()).transform.translation.x == -20.0

    # TF 持续微调会更新坐标，但不把相同航点按 10 Hz 写入事件日志。
    event_count = len(controller._events.snapshot())
    assert controller.publish_waypoint_preview(waypoints)
    publishers = controller._preview.send_one(node, controller.snapshot, publishers)
    assert len(controller._events.snapshot()) == event_count

    if navigation_frame == "map":
        # 重启后尚未定位时，清屏必须在固定系完成；恢复定位仍按 FCU 坐标显示。
        controller._state._snapshot = replace(controller._state._snapshot, navigation_ready=False)
        assert controller.publish_waypoint_preview(waypoints)
        publishers = controller._preview.send_one(node, controller.snapshot, publishers)
        assert path_publisher.messages[-1].header.frame_id == PREVIEW_FRAME_ID
        assert not path_publisher.messages[-1].poses
        markers = marker_publisher.messages[-1].markers
        assert len(markers) == 1 and markers[0].action == Marker.DELETEALL
        assert markers[0].header.frame_id == PREVIEW_FRAME_ID
        controller._state._snapshot = replace(controller._state._snapshot, navigation_ready=True)
        assert controller.publish_waypoint_preview(waypoints)
        publishers = controller._preview.send_one(node, controller.snapshot, publishers)
        assert path_publisher.messages[-1].header.frame_id == expected_frame
        assert len(path_publisher.messages[-1].poses) == len(waypoints)

    # 空快照显式删除旧 Marker 并覆盖为空 Path，不会留下上一次较长列表。
    assert controller.publish_waypoint_preview(())
    publishers = controller._preview.send_one(node, controller.snapshot, publishers)
    assert len(marker_publisher.messages[-1].markers) == 1
    assert marker_publisher.messages[-1].markers[0].action == Marker.DELETEALL
    assert path_publisher.messages[-1].poses == []


@pytest.mark.parametrize("point", [
    (0.0, 0.0, 1.0, 0.0, True),
    Waypoint(0.0, 0.0, 1.0, 0.0, "false"),
    Waypoint(0.0, 0.0, 1.0, 0.0, False, True, True),
    Waypoint(0.0, 0.0, 1.0, 0.0, False, True, 2**31),
    Waypoint(float("nan"), 0.0, 1.0, 0.0),
])
def test_invalid_waypoint_fields_never_enter_command_queue(point) -> None:
    """所有提交入口都拒绝不完整、非布尔、非法 ID 或非有限坐标。"""
    controller = GroundStationRosController()
    with pytest.raises(ValueError):
        controller.request_waypoints((point,))
    assert controller._command_queue.empty()


@pytest.mark.parametrize("frame,strategy,local", [
    ("map", 0, False), ("odom", 1, False), ("odom", 0, True),
    ("map", 3, False), ("odom", 3, True),
])
def test_calibration_rejects_unsupported_task_modes_before_queue(frame, strategy, local) -> None:
    """只限制校准点的已知不支持组合；普通巡检仍沿用既有模式。"""
    controller = GroundStationRosController()
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True, interface_version=INTERFACE_VERSION,
        line_follow_protocol=LINE_FOLLOW_PROTOCOL, navigation_frame=frame,
    )
    controller._state._last_status_time = time.monotonic()
    calibration = Waypoint(0.0, 0.0, 1.0, 0.0, is_calibration=True)
    with pytest.raises(ValueError, match="校准点仅支持"):
        controller.request_waypoints((calibration,), strategy=strategy, local_coordinates=local)
    assert controller._command_queue.empty()
    controller.request_waypoints((calibration._replace(is_calibration=False),), strategy=strategy, local_coordinates=local)
    assert not controller._command_queue.empty()


@pytest.mark.parametrize("motion_guard", list(MotionGuardMode))
@pytest.mark.parametrize("strategy,generator,tracking", [
    *((3, generator, tracking) for generator in range(4) for tracking in range(2)),
    (0, 2, 1), (0, 5, 1), (3, 5, 1),
])
def test_takeoff_and_waypoints_preserve_negotiated_methods(strategy, generator, tracking, motion_guard) -> None:
    """真实 ROS 序列化直线和巡线的参考、跟踪与保护设置，兼容巡检与校准点。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import ControlStatus, Waypoint as RosWaypoint
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand
    from rclpy.serialization import deserialize_message, serialize_message

    controller = GroundStationRosController(source_id="line-test")
    controller.enable_control()
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner="line-test",
        lease_generation=41, lease_client_instance=controller._lease.client_instance,
        lease_grant_sequence=controller._lease.next_sequence(),
        navigation_frame="odom", line_follow_protocol=LINE_FOLLOW_PROTOCOL,
        line_follow_detail="相机不可用，直线跟踪", avoidance_ready=False,
    )
    controller._state.update(
        status, line_interfaces_valid=_line_interfaces_compatible(ControlStatus, FlightCommand, ExecuteWaypoints),
        path_interfaces_valid=_path_interfaces_compatible(ControlStatus, FlightCommand, ExecuteWaypoints),
    )
    assert controller.snapshot().line_follow_detail == status.line_follow_detail
    requests = []
    client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: requests.append(deserialize_message(serialize_message(request), type(request))),
    )
    transport = controller._command_transport(CommandEndpoints(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))),
        flight=ServiceEndpoint(client, FlightCommand.Request),
        waypoints=ServiceEndpoint(client, ExecuteWaypoints.Request), waypoint_type=RosWaypoint,
    ))
    controller.request_takeoff(0.9, strategy, generator, tracking, motion_guard=motion_guard)
    point = Waypoint(2.0, 0.0, 0.9, 1.5, True, True, 42, True)
    controller.request_waypoints((point,), strategy, generator, tracking, motion_guard=motion_guard)
    for _ in range(2):
        transport.send_one()
    assert not controller.results_after(0)
    takeoff, mission = requests
    assert takeoff.command == FlightCommand.Request.COMMAND_TAKEOFF
    for request in requests:
        assert (request.flight_strategy, request.line_follow_protocol) == (strategy, int(strategy == 3))
        assert (request.reference_generator, request.tracking_controller) == (generator, tracking)
        assert request.motion_guard == motion_guard
    assert mission.coordinate_frame == "odom" and not mission.local_coordinates
    goal, = mission.waypoints
    assert (goal.is_inspection, goal.is_calibration, goal.calibration_tag_id, goal.continue_window) == (
        True, True, 42, True,
    )


@pytest.mark.parametrize("strategy,guard", [
    (0, True), (0, 1.5), (0, "1"), (0, -1), (0, 3), (1, 1), (2, 2),
])
def test_invalid_motion_guard_never_queues(strategy, guard):
    """禁止将布尔值或截断的输入误作关闭，避障仅允许默认占位值。"""
    controller = GroundStationRosController()
    with pytest.raises(ValueError, match="运动保护"):
        controller.request_takeoff(0.9, strategy, 2, 1, motion_guard=guard)
    with pytest.raises(ValueError, match="运动保护"):
        controller.request_waypoints((Waypoint(1., 0., 0.9, 0.),), strategy, 2, 1, motion_guard=guard)
    assert controller._command_queue.empty()


def test_motion_guard_lock_is_rechecked_after_queueing():
    """禁止将锁定保护模式覆盖成缺省值，未知遥测值需保留供诊断。"""
    from guided_interfaces.msg import ControlStatus

    controller = GroundStationRosController(source_id="guard-test")
    controller.enable_control()
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner=controller.source_id,
        lease_generation=41, lease_client_instance=controller._lease.client_instance,
        lease_grant_sequence=controller._lease.next_sequence(), navigation_frame="odom",
        waypoint_configuration_locked=True, locked_motion_guard=2, motion_guard_state=3,
        motion_guard_detail="沿程异常",
    )
    controller._state.update(status)
    snapshot = controller.snapshot()
    assert snapshot.locked_motion_guard is MotionGuardMode.ENFORCE
    assert snapshot.motion_guard_state is MotionGuardState.BRAKING
    assert snapshot.motion_guard_detail == "沿程异常"
    points = (Waypoint(1., 0., 0.9, 0.),)
    with pytest.raises(ValueError, match="运动保护与起飞锁定值不一致"):
        controller.request_waypoints(points)
    ticket = controller.request_waypoints(points, motion_guard=MotionGuardMode.ENFORCE)
    status.locked_motion_guard, status.motion_guard_state = 99, 98
    controller._state.update(status)
    assert controller.snapshot().locked_motion_guard == 99
    assert controller.snapshot().motion_guard_state == 98
    controller._command_transport(CommandEndpoints(node=None)).send_one()
    result, = controller.results_after(0)
    assert not result.success and result.ticket == ticket and "运动保护与起飞锁定值不一致" in result.message


@pytest.mark.parametrize("strategy,generator,tracking,reason", [
    (1, 5, 1, "路径跟随仅支持"), (2, 5, 1, "路径跟随仅支持"),
    (0, 5, 0, "路径跟随必须使用"), (3, 5, 0, "路径跟随必须使用"),
    (0, 4, 1, "仅用于状态回读"),
])
def test_unsupported_path_settings_never_queue(strategy, generator, tracking, reason):
    """错误组合和规划器只读编号均不得静默改成轨迹跟踪。"""
    controller = GroundStationRosController()
    with pytest.raises(ValueError, match=reason):
        controller.request_takeoff(0.9, strategy, generator, tracking)
    with pytest.raises(ValueError, match=reason):
        controller.request_waypoints((Waypoint(1.0, 0.0, 0.9, 0.0),), strategy, generator, tracking)
    assert controller._command_queue.empty()


def test_path_follow_rejects_old_or_mixed_interfaces_and_revoked_capability():
    """旧接口字段相同但缺少枚举，入队后丢失能力也要拒发。"""
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand

    def legacy(kind):
        return SimpleNamespace(
            STRATEGY_STRAIGHT=0, TRACKING_TRAJECTORY_PD_DOB=1,
            get_fields_and_field_types=kind.get_fields_and_field_types,
        )

    old_flight = SimpleNamespace(Request=legacy(FlightCommand.Request))
    old_waypoints = SimpleNamespace(Request=legacy(ExecuteWaypoints.Request))
    assert not _path_interfaces_compatible(legacy(ControlStatus), FlightCommand, ExecuteWaypoints)
    assert not _path_interfaces_compatible(ControlStatus, old_flight, ExecuteWaypoints)
    assert not _path_interfaces_compatible(ControlStatus, FlightCommand, old_waypoints)
    controller = GroundStationRosController(source_id="path-test")
    controller.enable_control()
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner="path-test",
        lease_generation=41, lease_client_instance=controller._lease.client_instance,
        lease_grant_sequence=controller._lease.next_sequence(),
        navigation_frame="odom", locked_reference_generator=5, active_reference_generator=5,
    )
    point = Waypoint(1.0, 0.0, 0.9, 0.0)
    for version, valid in (("3.10", True), (INTERFACE_VERSION, False)):
        status.interface_version = version
        controller._state.update(status, path_interfaces_valid=valid)
        assert not controller.snapshot().path_follow_available
        with pytest.raises(ValueError, match="路径跟随协议不兼容"):
            controller.request_takeoff(0.9, 0, 5, 1)
        with pytest.raises(ValueError, match="路径跟随协议不兼容"):
            controller.request_waypoints((point,), 0, 5, 1)
        assert controller._command_queue.empty()
    # 仅路径枚举不兼容时，当前版本的原有轨迹配置仍可按明确选择提交。
    controller.request_waypoints((point,), 0, 2, 1)
    assert controller._command_queue.get_nowait().argument["reference_generator"] == 2
    controller._state.update(status, path_interfaces_valid=True)
    snapshot = controller.snapshot()
    assert snapshot.path_follow_available
    assert snapshot.locked_reference_generator == snapshot.active_reference_generator == 5
    controller.request_takeoff(0.9, 0, 5, 1)
    controller.request_waypoints((point,), 0, 5, 1)
    controller._state.update(status, path_interfaces_valid=False)
    transport = controller._command_transport(CommandEndpoints(node=None))
    for _ in range(2):
        transport.send_one()
    results = controller.results_after(0)
    assert len(results) == 2 and all(not result.success and "路径跟随协议不兼容" in result.message for result in results)


def test_line_follow_rejects_old_or_mixed_interfaces_and_revoked_capability() -> None:
    """版本或私有枚举相同仍须三个生成类和机载声明一致，入队后撤销能力同样拒发。"""
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand

    private = SimpleNamespace(
        STRATEGY_LINE_FOLLOW=3, LINE_FOLLOW_PROTOCOL=1,
        get_fields_and_field_types=lambda: {"flight_strategy": "uint8"},
    )
    legacy = SimpleNamespace(Request=private)
    assert not _line_interfaces_compatible(private, FlightCommand, ExecuteWaypoints)
    assert not _line_interfaces_compatible(ControlStatus, legacy, ExecuteWaypoints)
    assert not _line_interfaces_compatible(ControlStatus, FlightCommand, legacy)
    controller = GroundStationRosController(source_id="line-test")
    controller.enable_control()
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner="line-test",
        lease_generation=41, lease_client_instance=controller._lease.client_instance,
        lease_grant_sequence=controller._lease.next_sequence(),
        navigation_frame="odom", flight_strategy=3, line_follow_protocol=1,
    )
    point = Waypoint(1.0, 0.0, 0.9, 0.0)
    for version, capability, valid in (
        ("3.7", 1, True), (INTERFACE_VERSION, 0, True), (INTERFACE_VERSION, 2, True), (INTERFACE_VERSION, 1, False),
    ):
        status.interface_version, status.line_follow_protocol = version, capability
        controller._state.update(status, line_interfaces_valid=valid)
        with pytest.raises(ValueError, match="巡线协议不兼容"):
            controller.request_takeoff(0.9, strategy=3)
        with pytest.raises(ValueError, match="巡线协议不兼容"):
            controller.request_waypoints((point,), strategy=3)
        assert controller._command_queue.empty()
    controller._state.update(status, line_interfaces_valid=True)
    controller.request_takeoff(0.9, strategy=3)
    controller.request_waypoints((point,), strategy=3)
    status.line_follow_protocol = 0
    controller._state.update(status, line_interfaces_valid=True)
    for _ in range(2):
        controller._command_transport(CommandEndpoints(node=None)).send_one()
    results = controller.results_after(0)
    assert len(results) == 2 and all(not result.success and "巡线协议不兼容" in result.message for result in results)


@pytest.mark.parametrize("embedded", [False, True])
def test_dictionary_targets_never_queue_unsupported_hardware_tag(monkeypatch, embedded):
    """在任何覆盖缓存或发送航点之前拒绝坏目标，纯 ID 与内嵌几何相同。"""
    from ground_station_core.config import HARDWARE_DOMAIN_ID
    from ground_station_core.waypoint_io import RouteTag

    monkeypatch.setattr(RosSession, "domain_id", HARDWARE_DOMAIN_ID)
    controller = GroundStationRosController(source_id="test-dictionary")
    point = Waypoint(0., 0., 1., 0., False, True, 587)
    geometry = RouteTag(0., 0., 0., 0., .2)
    with pytest.raises(ValueError, match="36h11"):
        controller.request_waypoints((point,), route_tags={587: geometry} if embedded else None)
    assert controller._command_queue.empty()
    valid = point._replace(calibration_tag_id=586)
    controller.request_waypoints((valid,), route_tags={586: geometry} if embedded else None)
    assert controller._command_queue.get_nowait().argument["waypoints"] == (valid,)


def test_tag_search_requires_matching_types_and_current_capability() -> None:
    """本地旧类、普通仿真、错版和入队后撤权均不得静默改成普通校准。"""
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import ExecuteWaypoints

    assert ExecuteWaypoints.Request().tag_search_protocol == 0
    assert _tag_search_interfaces_compatible(ControlStatus, ExecuteWaypoints)
    incomplete = SimpleNamespace(TAG_SEARCH_PROTOCOL=1, get_fields_and_field_types=lambda: {"tag_search_protocol": "uint8"})
    assert not _tag_search_interfaces_compatible(incomplete, ExecuteWaypoints)
    assert not _tag_search_interfaces_compatible(ControlStatus, SimpleNamespace(Request=object))
    controller = GroundStationRosController(source_id="search")
    controller.enable_control()
    point = Waypoint(1.0, 0.0, 0.9, 0.0, True, True, 0)
    status = ControlStatus(interface_version=INTERFACE_VERSION, navigation_frame="odom",
                           lease_active=True, lease_owner="search", lease_generation=41,
                           lease_client_instance=controller._lease.client_instance,
                           lease_grant_sequence=controller._lease.next_sequence())
    for version, capability, valid in (
        ("3.7", 1, True), (INTERFACE_VERSION, 0, True), (INTERFACE_VERSION, 2, True), (INTERFACE_VERSION, 1, False),
    ):
        status.interface_version, status.tag_search_protocol = version, capability
        controller._state.update(status, tag_search_valid=valid)
        with pytest.raises(ValueError, match="自动寻码协议不兼容"):
            controller.request_waypoints((point,), tag_search=True)
        assert controller._command_queue.empty()
    # 取消校准仍是原巡检点。旧请求及普通任务即使未协商能力也保持开关关闭。
    controller.request_waypoints((point,))
    controller.request_waypoints((point._replace(is_calibration=False),), tag_search=True)
    assert all(not controller._command_queue.get_nowait().argument["tag_search"] for _ in range(2))
    controller._state.update(status, tag_search_valid=True)
    controller.request_waypoints((point,), tag_search=True)
    status.tag_search_protocol = 0
    controller._state.update(status, tag_search_valid=True)
    client = SimpleNamespace(service_is_ready=lambda: True)
    controller._command_transport(CommandEndpoints(
        node=None, waypoints=ServiceEndpoint(client, SimpleNamespace),
    )).send_one()
    result, = controller.results_after(0)
    assert not result.success and "自动寻码协议不兼容" in result.message


@pytest.mark.parametrize("strategy", [0, 2, 3])
def test_tag_search_roundtrip_preserves_original_waypoints(strategy) -> None:
    """使用真实 ROS 类型验证寻码和巡线可独立协商，执行索引、沿窗与照片映射保持不变。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import ControlStatus, Waypoint as RosWaypoint
    from guided_interfaces.srv import ExecuteWaypoints
    from rclpy.serialization import deserialize_message, serialize_message

    controller = GroundStationRosController(source_id="search")
    controller.enable_control()
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner="search",
        lease_generation=41, lease_client_instance=controller._lease.client_instance,
        lease_grant_sequence=controller._lease.next_sequence(),
        navigation_frame="odom", line_follow_protocol=1, tag_search_protocol=1,
        tag_search_id=0, tag_search_seen=True, tag_search_phase="backward",
        tag_search_offset_m=-0.3, tag_search_limit_m=0.5, tag_search_detail="沿入段后退",
    )
    controller._state.update(status, line_interfaces_valid=True, tag_search_valid=True)
    snapshot = controller.snapshot()
    assert (snapshot.tag_search_phase, snapshot.tag_search_id, snapshot.tag_search_seen,
            snapshot.tag_search_offset_m, snapshot.tag_search_limit_m, snapshot.tag_search_detail) == (
        "backward", 0, True, -0.3, 0.5, "沿入段后退",
    )
    points = (Waypoint(0., 0., 1., 0., True, False, 5), Waypoint(1., 0., 1., 0., True, True, 0, True))
    ticket = controller.request_waypoints(points, strategy, 2, 1, ("first", "second"), tag_search=True)
    requests = []
    client = SimpleNamespace(service_is_ready=lambda: True, call_async=requests.append)
    transport = controller._command_transport(CommandEndpoints(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))),
        flight=ServiceEndpoint(client, SimpleNamespace),
        waypoints=ServiceEndpoint(client, ExecuteWaypoints.Request), waypoint_type=RosWaypoint,
    ))
    transport.send_one()
    request = deserialize_message(serialize_message(requests[0]), ExecuteWaypoints.Request)
    assert request.sequence == ticket and request.tag_search_protocol == 1
    assert (request.flight_strategy, request.line_follow_protocol) == (strategy, int(strategy == 3))
    assert [(p.is_inspection, p.is_calibration, p.calibration_tag_id, p.continue_window, p.photo_no)
            for p in request.waypoints] == [(True, False, 5, False, "first"), (True, True, 0, True, "second")]


def test_control_status_preserves_authoritative_calibration_fields() -> None:
    """使用已安装 ROS 消息核对校准 job 和失败原因进入地面快照。"""
    from guided_interfaces.msg import ControlStatus

    controller = GroundStationRosController()
    message = ControlStatus()
    message.calibration_active = True
    message.calibration_job_id = "job-42"
    message.calibration_detail = "等待融合结果"
    controller._state.update(message)
    snapshot = controller.snapshot()
    assert (snapshot.calibration_active, snapshot.calibration_job_id, snapshot.calibration_detail) == (
        True, "job-42", "等待融合结果",
    )
    message.calibration_active = False
    message.calibration_detail = "自动校准失败：相机打开失败"
    controller._state.update(message)
    assert not controller.snapshot().calibration_active
    assert "相机打开失败" in controller.snapshot().calibration_detail


@pytest.mark.parametrize("failure", [
    "timeout", "rejected", "mismatch", "new_instance", "revision", "authority", "reacquire", "takeover", "conflict",
    "same_ticket_other_source", "same_ticket_other_grant", "guard_changed",
    "missing_fingerprint", "invalid_window", "unsupported_search", "land_during_encoding",
    "release_during_encoding", "cancel", "land", "disconnect",
])
def test_failed_tag_upload_does_not_submit_waypoints(failure, monkeypatch):
    """失败、冲突或接管不能续发原航点。只使用内存 future 和 ROS 数据类型。"""
    from concurrent.futures import Future

    from correction_interfaces.msg import CorrectionStatus
    from correction_interfaces.srv import ConfigureTags
    from ground_station_core.config import HARDWARE_DOMAIN_ID, TAG_SEARCH_PROTOCOL
    from ground_station_core.models import FlightMode
    from ground_station_core.waypoint_io import RouteTag
    from ground_station_core import command_transport, ros_controller, route_tag_upload
    from guided_interfaces.msg import Waypoint as RosWaypoint
    from guided_interfaces.srv import ExecuteWaypoints, FlightCommand

    tag_now = 100.
    clock = SimpleNamespace(monotonic=lambda: tag_now)
    monkeypatch.setattr(route_tag_upload, "time", clock)
    if failure == "timeout":
        monkeypatch.setattr(ros_controller, "time", clock)
        monkeypatch.setattr(command_transport, "time", clock)
    callbacks = []
    requests, flights = [], []
    future = Future()
    node = SimpleNamespace(
        create_client=lambda *_: SimpleNamespace(service_is_ready=lambda: True,
                                                  call_async=lambda req: requests.append(req) or future),
        create_subscription=lambda _, topic, callback, qos: callbacks.append(callback) or callback,
        count_publishers=lambda _: 1,
        count_services=lambda _: 1,
        destroy_client=lambda _: None,
        destroy_subscription=callbacks.remove,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: FlightCommand.Request().stamp)),
    )
    controller = GroundStationRosController(source_id="test-route-tags")
    monkeypatch.setattr(RosSession, "domain_id", HARDWARE_DOMAIN_ID)
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True, interface_version=INTERFACE_VERSION, connected=True, armed=True,
        lease_grant_sequence=controller._lease.next_sequence(),
        control_authority=True, lease_generation=41, lease_owner=controller.source_id, lease_active=True,
        thrust_mode_verified=True, local_position_valid=True, active_mode=FlightMode.HOVER,
        active_command_source_id=controller.source_id, active_command_sequence=17, active_command_lease_generation=41,
        tag_search_protocol=TAG_SEARCH_PROTOCOL,
    )
    controller._state._last_status_time = time.monotonic()
    controller.enable_control()
    client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda req: flights.append(req) or Future())

    def make_waypoint():
        """缓存已核对，在航点消息组装与实际发送之间接管或释放。"""
        if failure == "land_during_encoding":
            controller.request_land()
        elif failure == "release_during_encoding":
            controller.release_control()
        return RosWaypoint()

    transport = controller._command_transport(CommandEndpoints(
        node=node, flight=ServiceEndpoint(client, FlightCommand.Request),
        waypoints=ServiceEndpoint(client, ExecuteWaypoints.Request), waypoint_type=make_waypoint,
    ))
    points = (Waypoint(0., 0., 1., 0., False, True, 4),)
    ticket = controller.request_waypoints(
        points, route_tags={4: RouteTag(0., 0., 0., 0., .15)}, tag_search=failure == "unsupported_search",
    )
    transport.send_one()
    assert transport.uploading_tags
    observe, = callbacks
    status = CorrectionStatus(
        interface_version="2.0", service_available=True, service_instance_id="initial",
        window_revision=8, window_size=3, configured_tag_ids=[4], config_fingerprint="old",
    )
    if failure == "missing_fingerprint":
        status.config_fingerprint = ""
    elif failure == "invalid_window":
        status.window_size = 0
    observe(status)
    transport.send_one()
    if failure in ("missing_fingerprint", "invalid_window", "unsupported_search"):
        # 校准端已知不兼容时，必须在覆盖机载文件之前失败。
        assert not requests and not flights and not transport.uploading_tags and not callbacks
        result = controller.results_after(0)[0]
        assert result.ticket == ticket and result.final and not result.success
        return
    assert len(requests) == 1 and not flights
    assert requests[0].expected_service_instance_id == "initial" and requests[0].expected_window_revision == 8
    if failure == "disconnect":
        transport.disconnect()
        transport.disconnect()
        assert not transport.uploading_tags and not transport.pending_deadlines()
        result, = controller.results_after(0)
        assert result.ticket == ticket and result.final and not result.success
        assert result.message == "连接结束，Tag 未核对，航点未发送"
        return
    status.window_revision = 9
    status.config_fingerprint = "new"
    if failure == "timeout":
        tag_now += 6.
    elif failure == "new_instance":
        status.service_instance_id = "changed"
    elif failure == "authority":
        controller._state._snapshot = replace(controller._state._snapshot, control_authority=False)
    elif failure == "reacquire":
        controller._state._snapshot = replace(controller._state._snapshot, lease_generation=42,
                                              lease_grant_sequence=controller._lease.next_sequence())
    elif failure == "same_ticket_other_source":
        controller._state._snapshot = replace(controller._state._snapshot, active_command_source_id="other")
    elif failure == "same_ticket_other_grant":
        controller._state._snapshot = replace(controller._state._snapshot, active_command_lease_generation=40)
    elif failure == "guard_changed":
        controller._state._snapshot = replace(controller._state._snapshot, locked_motion_guard=MotionGuardMode.ENFORCE)
    elif failure == "takeover":
        controller.request_hover()
    elif failure == "cancel":
        controller.reset_controls()
    elif failure == "land":
        controller.request_land()
    elif failure == "conflict":
        node.count_services = lambda _: 2
    elif failure == "revision":
        status.window_revision = 10
    observe(status)
    if failure != "timeout":
        future.set_result(ConfigureTags.Response(
            accepted=failure != "rejected", service_instance_id="initial", window_revision=9,
            csv=requests[0].csv.replace("0.15", "0.18") if failure == "mismatch" else requests[0].csv,
        ))
    transport.send_one()
    transport.send_one()
    if failure in ("same_ticket_other_source", "same_ticket_other_grant"):
        assert not flights, "Tag 回读期间同号活动任务已经换人，旧航点仍发送"
    assert not transport.uploading_tags and not callbacks and ticket not in transport.pending_deadlines()
    result = controller.results_after(0)[0]
    assert result.final and not result.success and "航点未发送" in result.message
    if failure == "timeout":
        # G8：六秒 Tag 核验属于取件后的独立事务，不能记为本地排队或重新取件。
        transport.disconnect()
        profile, = [event.message for event in controller.event_log.snapshot() if "本地排队(ms)" in event.message]
        assert "waypoints n=1 " in profile and "max=0.000" in profile
    if failure in ("land_during_encoding", "release_during_encoding"):
        assert "Tag 已保存" in result.message
    if failure == "takeover":
        assert len(flights) == 1 and flights[0].command == FlightCommand.Request.COMMAND_HOVER
    elif failure == "cancel":
        assert len(flights) == 1 and flights[0].command == FlightCommand.Request.COMMAND_CANCEL
    elif failure in ("land", "land_during_encoding"):
        assert len(flights) == 1 and flights[0].command == FlightCommand.Request.COMMAND_LAND
    else:
        assert not flights
