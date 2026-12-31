"""隔离验证机载端状态显示及 GPS 原点、降落的真实终态。"""

from __future__ import annotations

import math
import os
import subprocess
import time
from pathlib import Path

import pytest

pytestmark = pytest.mark.integration

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_onboard_reports_telemetry_and_confirms_origin_and_land() -> None:
    """保留三轴姿态/电池/模式，原点与降落等待遥测证据。"""
    import rclpy
    from geographic_msgs.msg import GeoPointStamped
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from mavros_msgs.msg import ExtendedState, State
    from mavros_msgs.srv import CommandLong, MessageInterval, SetMode
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import BatteryState

    from guided_interfaces.msg import CommandResult, ControlHeartbeat, ControlStatus
    from guided_interfaces.srv import AcquireControl, FlightCommand, SetGpsOrigin

    executable = (
        PROJECT_ROOT
        / "install"
        / "onboard_control"
        / "lib"
        / "onboard_control"
        / "onboard_control_node"
    )
    assert executable.is_file(), "请先执行 bash tests/build_native.sh --packages onboard_control"

    domain_id = str(170 + os.getpid() % 20)
    process_environment = os.environ.copy()
    process_environment["ROS_DOMAIN_ID"] = domain_id
    context = Context()
    previous_domain = os.environ.get("ROS_DOMAIN_ID")
    os.environ["ROS_DOMAIN_ID"] = domain_id
    rclpy.init(context=context)
    node = rclpy.create_node("truthfulness_probe", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)

    sensor_qos = QoSProfile(depth=10)
    sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT
    latched_qos = QoSProfile(depth=1)
    latched_qos.reliability = ReliabilityPolicy.RELIABLE
    latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

    states = node.create_publisher(State, "/truth_mavros/state", 10)
    landing = node.create_publisher(ExtendedState, "/truth_mavros/extended_state", 10)
    poses = node.create_publisher(
        PoseStamped, "/truth_mavros/local_position/pose", sensor_qos
    )
    velocities = node.create_publisher(
        TwistStamped,
        "/truth_mavros/local_position/velocity_local",
        sensor_qos,
    )
    batteries = node.create_publisher(
        BatteryState, "/truth_mavros/battery", sensor_qos
    )
    origin_echoes = node.create_publisher(
        GeoPointStamped,
        "/truth_mavros/global_position/gp_origin",
        latched_qos,
    )
    heartbeats = node.create_publisher(
        ControlHeartbeat, "/truth_onboard/heartbeat", 10
    )

    interval_requests: list[tuple[int, float]] = []
    land_requests: list[str] = []
    origin_requests: list[GeoPointStamped] = []
    origin_readbacks: list[tuple[int, float]] = []
    statuses: list[ControlStatus] = []
    results: list[CommandResult] = []

    def request_origin_readback(request, response):
        """接受主动回读请求，但 ACK 本身不构成原点确认。"""
        origin_readbacks.append((request.command, request.param1))
        response.success = True
        return response

    node.create_service(CommandLong, "/truth_mavros/cmd/command", request_origin_readback)

    def configure_interval(request, response):
        interval_requests.append((request.message_id, request.message_rate))
        # 可选推力回读被拒绝时，必需遥测仍应正常就绪。
        response.success = request.message_id != 83
        return response

    def set_mode(request, response):
        land_requests.append(request.custom_mode)
        response.mode_sent = True
        return response

    node.create_service(
        MessageInterval,
        "/truth_mavros/set_message_interval",
        configure_interval,
    )
    node.create_service(SetMode, "/truth_mavros/set_mode", set_mode)
    node.create_subscription(
        GeoPointStamped,
        "/truth_mavros/global_position/set_gp_origin",
        origin_requests.append,
        10,
    )
    node.create_subscription(
        ControlStatus,
        "/truth_onboard/status",
        statuses.append,
        sensor_qos,
    )
    node.create_subscription(
        CommandResult,
        "/truth_onboard/command_result",
        results.append,
        50,
    )

    process = subprocess.Popen(
        [
            str(executable),
            "--ros-args",
            "-p",
            "mavros_prefix:=/truth_mavros",
            "-p",
            "interface_prefix:=/truth_onboard",
            "-p",
            "status_frequency_hz:=20.0",
            "-p",
            "fcu_parameter_check_initial_delay_seconds:=60.0",
        ],
        cwd=PROJECT_ROOT,
        env=process_environment,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )

    def spin_until(predicate, timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
            if predicate():
                return True
        return False

    def publish_state(armed: bool) -> None:
        message = State()
        message.connected = True
        message.armed = armed
        message.mode = "GUIDED" if armed else "LAND"
        states.publish(message)

    def call(client, request, timeout: float = 3.0):
        future = client.call_async(request)
        assert spin_until(future.done, timeout), "服务调用未在期限内返回"
        return future.result()

    def sender_stamp(offset_seconds: int):
        """构造与机载绝对墙钟相差数日、但在地面端连续递增的发送时间。"""
        stamp = node.get_clock().now().to_msg()
        stamp.sec += offset_seconds
        return stamp

    try:
        assert spin_until(lambda: bool(statuses)), "机载状态话题未启动"
        publish_state(True)
        assert spin_until(lambda: any(status.fcu_connected for status in statuses))
        # 绝对起飞目标Z还需 GLOBAL_POSITION_INT(33) 提供 Home 相对高度。
        expected_messages = {1, 31, 32, 33, 83, 105, 245}
        assert spin_until(lambda: expected_messages <= {
            message_id for message_id, _rate in interval_requests
        })
        assert {message_id for message_id, _rate in interval_requests} == expected_messages
        assert dict(interval_requests)[33] == pytest.approx(5.0)
        assert dict(interval_requests)[83] == pytest.approx(50.0)
        assert dict(interval_requests)[245] == pytest.approx(2.0)

        assert spin_until(
            lambda: statuses and statuses[-1].message_rates_configured
        )

        roll = math.radians(8.0)
        pitch = math.radians(-6.0)
        yaw = math.radians(35.0)
        sin_roll = math.sin(roll / 2.0)
        cos_roll = math.cos(roll / 2.0)
        sin_pitch = math.sin(pitch / 2.0)
        cos_pitch = math.cos(pitch / 2.0)
        sin_yaw = math.sin(yaw / 2.0)
        cos_yaw = math.cos(yaw / 2.0)
        pose = PoseStamped()
        pose.pose.orientation.x = (
            sin_roll * cos_pitch * cos_yaw
            - cos_roll * sin_pitch * sin_yaw
        )
        pose.pose.orientation.y = (
            cos_roll * sin_pitch * cos_yaw
            + sin_roll * cos_pitch * sin_yaw
        )
        pose.pose.orientation.z = (
            cos_roll * cos_pitch * sin_yaw
            - sin_roll * sin_pitch * cos_yaw
        )
        pose.pose.orientation.w = (
            cos_roll * cos_pitch * cos_yaw
            + sin_roll * sin_pitch * sin_yaw
        )
        velocity = TwistStamped()
        battery = BatteryState()
        battery.present = True
        battery.voltage = 15.7
        battery.current = -3.1
        battery.percentage = 0.73

        # 以低频重发几次，只验证新增显示数据链路的订阅发现与传递。
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            poses.publish(pose)
            velocities.publish(velocity)
            batteries.publish(battery)
            publish_state(True)
            executor.spin_once(timeout_sec=0.01)
            time.sleep(0.04)
        measured = statuses[-1]
        # 状态定时器只启动一次串行维护，83 在全部必需消息之后单独请求。
        assert interval_requests == [
            (32, 100.), (31, 100.), (105, 100.), (1, 1.), (33, 5.), (245, 2.), (83, 50.),
        ]
        assert measured.interface_version == "3.11"
        assert measured.line_follow_protocol == 1
        assert measured.tag_search_protocol == 0  # 本夹具没有校准服务，不能宣告寻码可用。
        assert measured.waypoint_arrival_failure_count == 0
        assert not measured.vehicle_abnormal
        assert measured.vehicle_abnormal_reason == ""
        assert measured.autopilot_mode == "GUIDED"
        assert measured.battery_valid
        assert measured.battery_voltage == pytest.approx(15.7, abs=0.01)
        assert measured.battery_current == pytest.approx(-3.1, abs=0.01)
        assert measured.battery_percentage == pytest.approx(0.73, abs=0.01)
        assert measured.roll == pytest.approx(roll, abs=0.01)
        assert measured.pitch == pytest.approx(pitch, abs=0.01)
        assert measured.yaw == pytest.approx(yaw, abs=0.01)

        lease_client = node.create_client(
            AcquireControl, "/truth_onboard/acquire_control"
        )
        origin_client = node.create_client(
            SetGpsOrigin, "/truth_onboard/set_gps_origin"
        )
        land_client = node.create_client(
            FlightCommand, "/truth_onboard/flight_command"
        )
        assert lease_client.wait_for_service(timeout_sec=3.0)
        assert origin_client.wait_for_service(timeout_sec=3.0)
        assert land_client.wait_for_service(timeout_sec=3.0)

        # 初始绝对墙钟故意快 7 天；租约必须以地面本地时间建立相对基准。
        sender_offset_seconds = 7 * 24 * 60 * 60
        lease = AcquireControl.Request(client_instance=81)
        lease.stamp = sender_stamp(sender_offset_seconds)
        lease.source_id = "truth-gcs"
        lease.sequence = 1
        lease.lease_duration_ms = 5000
        grant = call(lease_client, lease)
        assert grant.granted and grant.lease_generation

        # 模拟地面站墙钟被重新校准到慢 11 天；有序心跳应重建基准而不中断租约。
        assert spin_until(
            lambda: node.count_subscribers("/truth_onboard/heartbeat") == 1
        )
        sender_offset_seconds = -11 * 24 * 60 * 60
        heartbeat = ControlHeartbeat(lease_generation=grant.lease_generation)
        heartbeat.header.stamp = sender_stamp(sender_offset_seconds)
        heartbeat.source_id = "truth-gcs"
        heartbeat.sequence = 2
        heartbeat.lease_duration_ms = 5000
        for _ in range(3):
            heartbeats.publish(heartbeat)
            executor.spin_once(timeout_sec=0.05)
            time.sleep(0.03)

        origin = SetGpsOrigin.Request(lease_generation=grant.lease_generation)
        origin.stamp = sender_stamp(sender_offset_seconds)
        origin.source_id = "truth-gcs"
        origin.sequence = 1
        origin.ttl_ms = 3000
        origin.origin.latitude = 31.123456
        origin.origin.longitude = 121.654321
        origin.origin.altitude = 18.5
        assert call(origin_client, origin).accepted
        assert spin_until(lambda: bool(origin_requests))
        assert spin_until(lambda: origin_readbacks == [(512, 49.0)])
        assert spin_until(
            lambda: any(
                result.command == "set_gp_origin"
                and result.status == CommandResult.STATUS_RUNNING
                for result in results
            )
        )
        assert not any(
            result.command == "set_gp_origin" and result.final for result in results
        )

        wrong_echo = GeoPointStamped()
        wrong_echo.position.latitude = origin.origin.latitude + 0.01
        wrong_echo.position.longitude = origin.origin.longitude
        wrong_echo.position.altitude = origin.origin.altitude
        origin_echoes.publish(wrong_echo)
        end = time.monotonic() + 0.2
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
        assert not any(
            result.command == "set_gp_origin" and result.final for result in results
        )

        right_echo = GeoPointStamped()
        right_echo.position = origin.origin
        origin_echoes.publish(right_echo)
        assert spin_until(
            lambda: any(
                result.command == "set_gp_origin"
                and result.final
                and result.status == CommandResult.STATUS_SUCCEEDED
                for result in results
            )
        )

        # 同一 FCU 会话中重复连接时，ArduPilot 不保证再次广播未变化原点。
        # 已有匹配回读必须幂等成功，并且不发送无意义的第二轮写请求。
        first_request_count = len(origin_requests)
        repeated_origin = SetGpsOrigin.Request(lease_generation=grant.lease_generation)
        repeated_origin.stamp = sender_stamp(sender_offset_seconds)
        repeated_origin.source_id = "truth-gcs"
        repeated_origin.sequence = 2
        repeated_origin.ttl_ms = 3000
        repeated_origin.origin = origin.origin
        assert call(origin_client, repeated_origin).accepted
        assert spin_until(
            lambda: any(
                result.command == "set_gp_origin"
                and result.sequence == repeated_origin.sequence
                and result.final
                and result.status == CommandResult.STATUS_SUCCEEDED
                and "当前值已匹配" in result.message
                for result in results
            )
        )
        assert len(origin_requests) == first_request_count

        land = FlightCommand.Request(lease_generation=grant.lease_generation)
        land.stamp = sender_stamp(sender_offset_seconds)
        land.source_id = "truth-gcs"
        land.sequence = 3
        land.ttl_ms = 3000
        land.command = FlightCommand.Request.COMMAND_LAND
        assert call(land_client, land).accepted
        assert spin_until(lambda: land_requests == ["LAND"])
        assert spin_until(
            lambda: any(
                result.command == "land"
                and result.status == CommandResult.STATUS_RUNNING
                for result in results
            )
        )

        # 相对基准不等于取消 TTL：同一来源中故意回退 30 秒的命令仍须拒绝。
        stale = FlightCommand.Request(lease_generation=grant.lease_generation)
        stale.stamp = sender_stamp(sender_offset_seconds - 30)
        stale.source_id = "truth-gcs"
        stale.sequence = 4
        stale.ttl_ms = 100
        stale.command = FlightCommand.Request.COMMAND_CLEAR_ABNORMAL
        stale_response = call(land_client, stale)
        assert not stale_response.accepted
        assert stale_response.message == "命令已过期"
        assert not any(result.command == "land" and result.final for result in results)

        publish_state(False)
        assert spin_until(lambda: not statuses[-1].armed and statuses[-1].autopilot_mode == "LAND")
        assert not any(result.command == "land" and result.final for result in results)
        landing.publish(ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND))
        assert spin_until(
            lambda: any(
                result.command == "land"
                and result.final
                and result.status == CommandResult.STATUS_SUCCEEDED
                for result in results
            )
        )
    finally:
        process.terminate()
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2.0)
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
        if previous_domain is None:
            os.environ.pop("ROS_DOMAIN_ID", None)
        else:
            os.environ["ROS_DOMAIN_ID"] = previous_domain
