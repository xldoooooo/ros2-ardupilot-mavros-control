"""地面站高层协议客户端的排队、状态映射与无服务失败测试。"""

import os
import time
from types import SimpleNamespace

import pytest

from ground_station_core.command_transport import CommandEndpoints, ServiceEndpoint
from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.control_lease import LeaseEndpoints, LeaseProgress
from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.models import (
    FlightMode,
    VehicleSnapshot,
    WaypointReferenceGenerator,
    WaypointTrackingController,
)
from ground_station_core.ros_controller import (
    GroundStationRosController,
    _VehicleStateStore,
)
from ground_station_core.vehicle_telemetry import StatusMonitor, log_status_transitions


@pytest.mark.integration
def test_controller_rejects_takeoff_without_onboard_and_stops() -> None:
    """机载服务不存在时必须明确失败，不能退回地面站本地控制。"""
    controller = GroundStationRosController(source_id="pytest-no-onboard")
    controller.start(domain_id=231, discovery_range="LOCALHOST")
    try:
        assert controller.ready
        ticket = controller.request_takeoff(0.3)
        result = controller.wait_for_result(ticket, timeout=3.0)
        assert result is not None
        assert not result.success
        assert "机载控制服务不可用" in result.message
    finally:
        controller.stop()

    assert not controller.ready
    assert controller.active_mode is FlightMode.IDLE


def test_all_flight_inputs_share_monotonic_sequence() -> None:
    """服务命令与方向意图必须共享同一序号，供机载端拒绝旧输入。"""
    controller = GroundStationRosController(source_id="pytest-order")
    takeoff = controller.request_takeoff(0.3)
    motion = controller.adjust_velocity(0.2, 0.0, 0.0, 0.0)
    waypoint = controller.request_waypoints(((1.0, 0.0, 1.0, 0.0),), strategy=1)

    queued = [controller._command_queue.get_nowait() for _ in range(3)]
    assert [item.ticket for item in queued] == [takeoff, motion, waypoint]
    assert [item.name for item in queued] == ["takeoff", "motion", "waypoints"]
    assert queued[0].argument["motion_guard"] == 0
    assert queued[2].argument == {
        "waypoints": ((1.0, 0.0, 1.0, 0.0),),
        "strategy": 1,
        "reference_generator": 0,
        "tracking_controller": 0,
        "motion_guard": 0,
        "photo_nos": (),
        "coordinate_frame": "odom",
        "local_coordinates": False,
        "tag_search": False,
    }
    assert takeoff < motion < waypoint


def test_clear_abnormal_uses_dedicated_flight_command_code() -> None:
    """入库恢复请求必须使用当前接口的独立命令码。"""

    class FakeRequest:
        """保存 FlightCommand 服务请求及全部命令常量。"""

        COMMAND_TAKEOFF = 1
        COMMAND_LAND = 2
        COMMAND_HOVER = 3
        COMMAND_CANCEL = 4
        COMMAND_CONFIGURE_RATES = 5
        COMMAND_CLEAR_ABNORMAL = 6
        COMMAND_REBOOT_FCU = 7

        def __init__(self) -> None:
            self.stamp = None
            self.source_id = ""
            self.sequence = 0
            self.ttl_ms = 0
            self.command = 0
            self.value = 0.0

    class FakeClient:
        """记录一次异步请求。"""

        def __init__(self) -> None:
            self.requests: list[FakeRequest] = []

        @staticmethod
        def service_is_ready() -> bool:
            return True

        def call_async(self, request: FakeRequest) -> object:
            self.requests.append(request)
            return SimpleNamespace(done=lambda: False)

    class FakeNow:
        @staticmethod
        def to_msg() -> object:
            return object()

    controller = GroundStationRosController(source_id="gcs-clear-abnormal")
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
        control_authority=True,
        lease_owner="gcs-clear-abnormal", lease_generation=41, lease_grant_sequence=controller._lease.next_sequence(),
    )
    controller._state._last_status_time = time.monotonic()
    controller.enable_control()
    ticket = controller.request_clear_abnormal()
    client = FakeClient()
    transport = controller._command_transport(CommandEndpoints(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: FakeNow())),
        flight=ServiceEndpoint(client, FakeRequest),
    ))
    transport.send_one()

    assert ticket in transport.pending_deadlines()
    assert len(client.requests) == 1
    assert client.requests[0].command == FakeRequest.COMMAND_CLEAR_ABNORMAL


def test_idle_deadline_misses_do_not_spam_warn_but_active_control_still_warns() -> None:
    """空闲抖动只留在遥测；武装或控制激活后的新增超期仍必须告警。"""
    events = EventLog()
    log_status_transitions(
        events,
        VehicleSnapshot(deadline_miss_count=4),
        VehicleSnapshot(deadline_miss_count=5, max_jitter_ms=18.0),
    )
    assert not any(event.source == "controller" for event in events.snapshot())

    log_status_transitions(
        events,
        VehicleSnapshot(deadline_miss_count=5, controller_active=True),
        VehicleSnapshot(
            deadline_miss_count=6,
            max_jitter_ms=19.0,
            controller_active=True,
        ),
    )
    controller_events = [
        event for event in events.snapshot() if event.source == "controller"
    ]
    assert len(controller_events) == 1
    assert controller_events[0].level is LogLevel.WARN
    assert "累计 6 次" in controller_events[0].message


def test_odin_warning_is_visible_once_and_can_clear_while_ready() -> None:
    """软告警不改变定位就绪状态，变化和恢复各记录一次。"""
    events = EventLog()
    ready = VehicleSnapshot(onboard_available=True, navigation_ready=True)
    warning = VehicleSnapshot(
        onboard_available=True, navigation_ready=True, navigation_detail="Odin 告警：原始位姿跳变",
    )
    log_status_transitions(events, ready, warning)
    log_status_transitions(events, warning, warning)
    log_status_transitions(events, warning, ready)
    notices = [event for event in events.snapshot() if event.source == "navigation"]
    assert [event.level for event in notices] == [LogLevel.WARN, LogLevel.INFO]
    assert warning.navigation_detail in notices[0].message


def test_status_store_maps_remote_mode_and_lease_owner(monkeypatch) -> None:
    """GUI 展示必须来自机载聚合状态，而不是本地猜测。"""
    monotonic_now = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: monotonic_now[0])
    store = _VehicleStateStore("gcs-test", 7)
    vector = SimpleNamespace(x=1.0, y=2.0, z=3.0)
    message = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=7, nanosec=0)),
        interface_version=INTERFACE_VERSION,
        fcu_connected=True,
        armed=True,
        autopilot_mode="GUIDED",
        local_position_valid=True,
        position=vector,
        velocity=SimpleNamespace(x=0.1, y=0.2, z=0.3),
        roll=-0.1,
        pitch=-0.2,
        yaw=0.4,
        battery_valid=True,
        battery_voltage=15.8,
        battery_current=3.2,
        battery_percentage=0.74,
        control_mode=4,
        controller_active=True,
        target_position=vector,
        target_velocity=SimpleNamespace(x=0.5, y=0.0, z=0.0),
        target_acceleration=SimpleNamespace(x=0.2, y=0.0, z=-0.1),
        target_yaw=0.6,
        target_yaw_rate=0.1,
        active_reference_generator=4,
        active_tracking_controller=1,
        reference_phase=4,
        flight_strategy=1,
        waypoint_configuration_locked=True,
        locked_reference_generator=2,
        locked_tracking_controller=1,
        avoidance_ready=True,
        avoidance_state=1,
        avoidance_wait_remaining_seconds=7.5,
        avoidance_detail="NO_PATH：等待地图更新",
        lease_owner="gcs-test", lease_client_instance=7, lease_generation=41, lease_grant_sequence=1,
        lease_active=True,
        active_command_sequence=44,
        waypoint_index=2,
        waypoint_count=3,
        waypoint_arrival_failure_count=9,
        vehicle_abnormal=True,
        vehicle_abnormal_reason="航点入点失败",
        message_rates_configured=True,
        thrust_mode_verified=True,
        hover_throttle=0.39,
        setpoint_conflict=False,
        failsafe_reason="",
        status_message="执行中",
        control_rate_hz=99.8,
        max_jitter_ms=1.2,
        deadline_miss_count=2,
    )
    store.update(message)
    monotonic_now[0] = 100.1
    message.header.stamp.nanosec = 100_000_000
    store.update(message)
    monotonic_now[0] = 100.15
    snapshot = store.snapshot()
    status_count, receive_times = store.observation()

    assert snapshot.onboard_available
    assert snapshot.active_mode is FlightMode.WAYPOINT
    assert snapshot.control_authority
    assert snapshot.waypoint_index == 2
    assert snapshot.active_command_sequence == 44
    assert snapshot.waypoint_arrival_failure_count == 9
    # 未包含校准扩展字段的消息替身仍按“未校准”回读。
    assert (snapshot.calibration_active, snapshot.calibration_job_id, snapshot.calibration_detail) == (
        False, "", "",
    )
    assert snapshot.vehicle_abnormal
    assert snapshot.vehicle_abnormal_reason == "航点入点失败"
    assert snapshot.control_rate_hz == 99.8
    assert snapshot.hover_throttle == 0.39
    assert snapshot.roll == -0.1
    assert snapshot.pitch == -0.2
    assert snapshot.yaw == 0.4
    assert (snapshot.target_ax, snapshot.target_ay, snapshot.target_az) == (
        0.2,
        0.0,
        -0.1,
    )
    assert (
        snapshot.active_reference_generator
        is WaypointReferenceGenerator.PLANNER_TRAJECTORY
    )
    assert (
        snapshot.active_tracking_controller
        is WaypointTrackingController.TRAJECTORY_PD_DOB
    )
    assert snapshot.reference_phase == 4
    assert snapshot.flight_strategy == 1
    assert snapshot.waypoint_configuration_locked
    assert snapshot.locked_reference_generator == 2
    assert snapshot.locked_tracking_controller == 1
    assert snapshot.avoidance_ready
    assert snapshot.avoidance_state == 1
    assert snapshot.avoidance_wait_remaining_seconds == 7.5
    assert snapshot.avoidance_detail == "NO_PATH：等待地图更新"
    assert snapshot.battery_valid
    assert snapshot.battery_voltage == 15.8
    assert snapshot.battery_current == 3.2
    assert snapshot.battery_percentage == 0.74
    assert abs(snapshot.status_rate_hz - 10.0) < 1e-9
    assert abs(snapshot.status_age_seconds - 0.05) < 1e-9
    assert status_count == 2
    assert len(receive_times) == 2
    assert [(t, stamp) for t, stamp, _ in store.preview_samples(0)] == [
        (100.0, 7_000_000_000), (100.1, 7_100_000_000),
    ]
    # Five-second windows include their left boundary without pruning recorder history.
    monotonic_now[0] = 105.
    expired = store.snapshot()
    assert abs(expired.status_rate_hz - 10.) < 1e-9
    assert not expired.onboard_available and not expired.control_authority
    assert snapshot.control_authority and store.preview_samples(100.)[0][2].control_authority
    monotonic_now[0] = 105.01
    assert store.snapshot().status_rate_hz == 0.
    assert store.observation() == (status_count, receive_times)
    assert len(store.preview_samples(100.0)) == 1
    assert not store.preview_samples(100.1)
    store.set_endpoint_conflict(True)
    assert not store.preview_samples(0)

    store.mark_disconnected()
    assert store.observation() == (0, ())


def _active_status(message_type):
    """同一已知客户端正常持权的遥测，供冲突和异步竞争验证。"""
    return message_type(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner="gcs",
        lease_client_instance=7, lease_generation=41, lease_grant_sequence=1,
    )


def test_endpoint_monitor_counts_consecutive_samples_in_one_connection():
    """前一域的连续发现不能累加到新连接，单发布者还会重新开始计数。"""
    from guided_interfaces.msg import ControlStatus

    store = _VehicleStateStore("gcs", 7)
    store.update(_active_status(ControlStatus))
    events = EventLog()
    for _ in range(2):
        monitor = StatusMonitor(store, events)
        for _ in range(9):
            monitor.observe_publishers(2)
        assert store.snapshot().control_authority and store.preview_samples(0)
    monitor.observe_publishers(1)
    for _ in range(9):
        monitor.observe_publishers(2)
    assert store.snapshot().control_authority
    monitor.observe_publishers(3)
    assert store.snapshot().endpoint_conflict and not store.snapshot().control_authority
    assert not store.preview_samples(0)
    monitor.observe_publishers(0)
    assert not store.snapshot().endpoint_conflict and not store.snapshot().control_authority
    assert [entry.level for entry in events.snapshot() if entry.source == "ros"] == [
        LogLevel.ERROR, LogLevel.INFO,
    ]


def test_endpoint_conflict_needs_new_status_to_restore_authority() -> None:
    """冲突切换清空预览，重复轮询保留新样本，解冲突本身不能恢复控制权。"""
    from guided_interfaces.msg import ControlStatus

    store = _VehicleStateStore("gcs", 7)
    status = _active_status(ControlStatus)
    store.update(status)
    assert store.snapshot().control_authority
    store.set_endpoint_conflict(True)
    assert not store.snapshot().control_authority
    assert not store.preview_samples(0)

    store.update(status)
    samples = store.preview_samples(0)
    assert len(samples) == 1
    store.set_endpoint_conflict(True)
    assert store.preview_samples(0) == samples
    assert not store.snapshot().control_authority
    store.set_endpoint_conflict(False)
    store.set_endpoint_conflict(False)
    assert not store.preview_samples(0)
    assert not store.snapshot().control_authority

    store.update(status)
    assert store.snapshot().control_authority
    store.mark_disconnected()
    store.set_endpoint_conflict(False)
    assert store.snapshot() == VehicleSnapshot()
    assert not store.preview_samples(0)


@pytest.mark.parametrize("conflict", [True, False])
def test_stable_endpoint_poll_reuses_snapshot(conflict) -> None:
    """稳定轮询复用不可变快照，避免以机器相关的耗时判断优化是否生效。"""
    from guided_interfaces.msg import ControlStatus

    store = _VehicleStateStore("gcs", 7)
    store.set_endpoint_conflict(conflict)
    store.update(_active_status(ControlStatus))
    saved = store._snapshot
    store.set_endpoint_conflict(conflict)
    assert store._snapshot is saved


def test_repeated_conflict_revokes_inconsistent_authority() -> None:
    """两个冲突位相同也不能保留相互矛盾的控制权。"""
    store = _VehicleStateStore("gcs", 7)
    store.set_endpoint_conflict(True)
    store._snapshot = VehicleSnapshot(endpoint_conflict=True, control_authority=True)
    store.set_endpoint_conflict(True)
    assert store.snapshot() == VehicleSnapshot(endpoint_conflict=True)


@pytest.mark.parametrize("conflict", [True, False])
def test_endpoint_poll_reconciles_in_flight_status(monkeypatch, conflict) -> None:
    """状态回调组装快照时切换冲突位，下一次轮询必须复核晚到的快照。"""
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    from guided_interfaces.msg import ControlStatus

    store = _VehicleStateStore("gcs", 7)
    store.set_endpoint_conflict(not conflict)
    entered, resume = Event(), Event()
    transform = store._task_transform

    def pause(message):
        entered.set()
        assert resume.wait(5)
        return transform(message)

    monkeypatch.setattr(store, "_task_transform", pause)
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(store.update, _active_status(ControlStatus))
        try:
            assert entered.wait(5)
            store.set_endpoint_conflict(conflict)
        finally:
            resume.set()
        pending.result()

    samples = store.preview_samples(0)
    assert len(samples) == 1
    store.set_endpoint_conflict(conflict)
    snapshot = store.snapshot()
    assert snapshot.endpoint_conflict is conflict
    assert not snapshot.control_authority
    assert store.preview_samples(0) == samples


@pytest.mark.parametrize("legacy", [False, True], ids=["configuration", "height-only"])
def test_preflight_is_rechecked_after_queueing_on_hardware(monkeypatch, legacy):
    """发令前按最新机载高度判据拒绝，不能沿用按下按钮时的授权。"""
    from guided_interfaces.msg import ControlStatus
    from ground_station_core.config import HARDWARE_DOMAIN_ID
    from ground_station_core.ros_session import RosSession

    monkeypatch.setattr(RosSession, "domain_id", HARDWARE_DOMAIN_ID)
    controller = GroundStationRosController(source_id="preflight-test")
    controller.enable_control()
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_active=True, lease_owner="preflight-test",
        lease_generation=41, lease_client_instance=controller._lease.client_instance,
        lease_grant_sequence=controller._lease.next_sequence(),
        fcu_connected=True, on_ground=True, local_position_valid=True, navigation_ready=True,
        origin_confirmed=True, home_altitude_received=True, message_rates_configured=True,
        thrust_mode_verified=True, height_ready=True, origin_height_tolerance_m=.05,
        minimum_takeoff_z=.2, maximum_takeoff_z=20., battery_valid=True, battery_voltage=24.,
    )
    controller._state.update(status)
    ticket = controller._enqueue("takeoff", .5) if legacy else controller.request_takeoff(.5)
    status.height_ready = False
    status.external_z = .16
    controller._state.update(status)
    controller._command_transport(CommandEndpoints(node=None)).send_one()
    result = controller.wait_for_result(ticket, timeout=.1)
    assert not result.success and "高度基准不一致" in result.message


@pytest.mark.parametrize("old", ["3.7", "3.8", "3.9", "3.10", "3.11"])
def test_previous_interface_version_is_rejected_before_command_transport(old) -> None:
    """旧机载端不得在飞行接口升级后被误判为兼容。"""
    controller = GroundStationRosController(source_id="gcs-version-gate")
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True,
        interface_version=old,
        control_authority=True,
        lease_owner="gcs-version-gate",
    )
    controller._state._last_status_time = time.monotonic()
    ticket = controller.request_takeoff(0.3)

    # 版本检查发生在读取任何 ROS 实体前，缺失端点可证明请求没有进入传输层。
    controller._command_transport(CommandEndpoints(node=None)).send_one()
    result = controller.wait_for_result(ticket, timeout=0.1)

    assert INTERFACE_VERSION == "3.12"
    assert result is not None
    assert not result.success
    assert "接口版本不兼容" in result.message


def test_compatible_onboard_is_passive_until_control_is_explicitly_enabled() -> None:
    """仅发现兼容机载端时不得自动申请租约或发布心跳。"""

    class FakeClient:
        """记录租约服务调用，不执行任何 ROS 传输。"""

        def __init__(self) -> None:
            self.requests: list[object] = []

        @staticmethod
        def service_is_ready() -> bool:
            return True

        def call_async(self, request: object) -> object:
            self.requests.append(request)
            return SimpleNamespace(done=lambda: False)

    class FakeNow:
        """提供最小 ROS 时钟消息接口。"""

        @staticmethod
        def to_msg() -> object:
            return object()

    client = FakeClient()
    controller = GroundStationRosController(source_id="gcs-passive-default")
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
    )
    controller._state._last_status_time = time.monotonic()
    endpoints = LeaseEndpoints(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: FakeNow())),
        client=client, acquire_type=SimpleNamespace(Request=SimpleNamespace),
    )
    update_lease = controller._lease.bind(endpoints, controller.snapshot)
    update_lease()
    assert not controller.control_enabled
    assert client.requests == []

    # 即便构造出兼容状态，默认观察态也会在读取传输实体前拒绝排队命令。
    ticket = controller.request_takeoff(0.3)
    controller._command_transport(CommandEndpoints(node=None)).send_one()
    rejected = controller.wait_for_result(ticket, timeout=0.1)
    assert rejected is not None
    assert not rejected.success
    assert "尚未启用控制会话" in rejected.message

    controller.enable_control()
    update_lease()
    assert controller.control_enabled
    assert len(client.requests) == 1
    assert client.requests[0].release is False


def test_remote_rosout_is_verbatim_and_only_enabled_for_explicit_real_link() -> None:
    """远端日志须保留原文/来源/等级，且默认不进入 GUI 事件总线。"""
    events = EventLog()
    controller = GroundStationRosController(
        source_id="gcs-rosout", event_log=events
    )
    message = SimpleNamespace(
        name="/onboard_control_node",
        level=30,
        msg="机载只读日志：armed=false",
    )

    controller._session.ingest_remote_rosout(message)
    assert events.snapshot() == ()

    controller.enable_remote_logs()
    controller._session.ingest_remote_rosout(message)
    received = events.snapshot()[-1]
    assert received.level is LogLevel.WARN
    assert received.source == "remote-rosout:onboard_control_node"
    assert received.message == message.msg


@pytest.mark.integration
def test_controller_rebuilds_context_when_switching_domains() -> None:
    """同一 GUI 进程须能销毁仿真 context，再创建 domain 0 实机 context。"""
    controller = GroundStationRosController(source_id="gcs-domain-switch")
    controller.start(domain_id=230, discovery_range="LOCALHOST")
    first_thread = controller._session._thread
    try:
        assert controller.ready
        assert controller.domain_id == 230
        assert controller.discovery_range == "LOCALHOST"

        controller.start(domain_id=229, discovery_range="LOCALHOST")
        assert controller.ready
        assert controller.domain_id == 229
        assert controller._session._thread is not first_thread
        assert first_thread is not None and not first_thread.is_alive()
    finally:
        controller.stop()

    assert controller.domain_id is None


def test_simulation_hides_and_hardware_restores_explicit_discovery_peers(
    monkeypatch,
) -> None:
    """仿真不得沿用指向真机的静态 peer/discovery server。"""
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    monkeypatch.setenv("ROS_STATIC_PEERS", "192.168.112.186")
    monkeypatch.setenv("ROS_DISCOVERY_SERVER", "192.168.112.186:11811")
    controller = GroundStationRosController(source_id="gcs-discovery-isolation")

    controller._session.apply_transport_environment(231, "LOCALHOST")
    assert "ROS_LOCALHOST_ONLY" not in os.environ
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    assert "ROS_STATIC_PEERS" not in os.environ
    assert "ROS_DISCOVERY_SERVER" not in os.environ

    controller._session.apply_transport_environment(0, "SUBNET")
    assert "ROS_LOCALHOST_ONLY" not in os.environ
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SUBNET"
    assert os.environ["ROS_STATIC_PEERS"] == "192.168.112.186"
    assert os.environ["ROS_DISCOVERY_SERVER"] == "192.168.112.186:11811"


def test_humble_uses_localhost_only_instead_of_jazzy_discovery_range(
    monkeypatch,
) -> None:
    """Humble 仿真/实机切换必须使用其实际支持的发现环境变量。"""
    monkeypatch.setenv("ROS_DISTRO", "humble")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    controller = GroundStationRosController(source_id="gcs-humble-discovery")

    controller._session.apply_transport_environment(231, "LOCALHOST")
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    assert "ROS_AUTOMATIC_DISCOVERY_RANGE" not in os.environ

    controller._session.apply_transport_environment(0, "SUBNET")
    assert os.environ["ROS_LOCALHOST_ONLY"] == "0"
    assert "ROS_AUTOMATIC_DISCOVERY_RANGE" not in os.environ


def test_lease_sequence_remains_monotonic_across_rebuilt_contexts() -> None:
    """同一 source_id 重建仿真/实机 context 后不得把租约序号重置为 1。"""
    controller = GroundStationRosController(source_id="gcs-lease-context-order")

    first_context = [controller._lease.next_sequence() for _ in range(7)]
    rebuilt_context = [controller._lease.next_sequence() for _ in range(3)]

    assert first_context == list(range(1, 8))
    assert rebuilt_context == [8, 9, 10]


def test_endpoint_conflict_blocks_commands_and_lease_transmission() -> None:
    """重复机载状态发布者出现时不得申请租约或发送任何高层命令。"""
    controller = GroundStationRosController(source_id="gcs-endpoint-conflict")
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
        endpoint_conflict=True,
        control_authority=True,
    )
    controller._state._endpoint_conflict = True
    controller._state._last_status_time = time.monotonic()
    controller.enable_control()
    controller._lease.update(
        LeaseEndpoints(node=object(), client=object(), acquire_type=object), LeaseProgress(), controller.snapshot,
    )
    assert not controller.control_enabled
    ticket = controller.request_takeoff(0.3)

    controller._command_transport(CommandEndpoints(node=None)).send_one()
    result = controller.wait_for_result(ticket, timeout=0.1)

    assert result is not None
    assert not result.success
    assert "多个机载状态发布者" in result.message


def test_stale_grant_hint_reacquires_after_onboard_restart() -> None:
    """机载进程重启清空租约后，地面站不得永久只发送无效心跳。"""

    class FakeClient:
        def __init__(self) -> None:
            self.requests: list[object] = []

        @staticmethod
        def service_is_ready() -> bool:
            return True

        def call_async(self, request: object) -> object:
            self.requests.append(request)
            return SimpleNamespace(done=lambda: False)

    class FakeNow:
        @staticmethod
        def to_msg() -> object:
            return object()

    client = FakeClient()
    controller = GroundStationRosController(source_id="gcs-reacquire")
    controller._state._snapshot = VehicleSnapshot(
        onboard_available=True,
        interface_version=INTERFACE_VERSION,
        control_authority=False,
    )
    controller._state._last_status_time = time.monotonic()
    controller.enable_control()
    state = LeaseProgress(sequence=4, grant_generation=41, grant_hint_deadline=time.monotonic() - 0.1)
    endpoints = LeaseEndpoints(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: FakeNow())),
        client=client, acquire_type=SimpleNamespace(Request=SimpleNamespace),
    )
    controller._lease.update(endpoints, state, controller.snapshot)
    assert not state.granted_hint
    assert len(client.requests) == 1
    assert client.requests[0].release is False


def test_same_named_station_must_observe_its_own_nonzero_grant():
    """同名重启不继承旧实例控制权，缺失代次的状态也不能授权。"""
    from guided_interfaces.msg import ControlStatus

    client = GroundStationRosController(source_id="shared")
    previous = GroundStationRosController(source_id="shared")
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_owner="shared", lease_active=True,
        lease_generation=41, lease_client_instance=previous._lease.client_instance,
        lease_grant_sequence=client._lease.next_sequence(),
    )
    client._state.update(status)
    assert not client.snapshot().control_authority
    status.lease_client_instance, status.lease_generation = client._lease.client_instance, 0
    client._state.update(status)
    assert not client.snapshot().control_authority
    status.lease_generation, status.lease_grant_sequence = 42, 0
    client._state.update(status)
    assert not client.snapshot().control_authority
    status.lease_grant_sequence = client._lease.next_sequence()
    client._state.update(status)
    assert client.snapshot().control_authority and client.snapshot().lease_generation == 42
