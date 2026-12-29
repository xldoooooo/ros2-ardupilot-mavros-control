"""以真实 ROS 类型和内存端点验证地面命令、服务回执及租约交互。"""

from concurrent.futures import Future
from functools import partial
from types import SimpleNamespace

from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.models import VehicleSnapshot
from ground_station_core.ros_controller import GroundStationRosController


def _clock(stamp):
    """仅在发送线程请求 ROS 时间时取戳。"""
    return SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=stamp)))


def test_command_queue_sends_one_stamped_message_at_a_time() -> None:
    """运动、两次独立 LAND 与维护命令共用序号，每轮只取一次发送戳。"""
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import MotionIntent
    from guided_interfaces.srv import FlightCommand, SetGpsOrigin, SetNavigationMode
    from rclpy.serialization import deserialize_message, serialize_message

    client = GroundStationRosController(source_id="local")
    client.snapshot = lambda: VehicleSnapshot(
        onboard_available=True, interface_version=INTERFACE_VERSION, control_authority=True,
    )
    client.enable_control()
    sent, stamps, pending = [], [], {}

    def stamp():
        stamps.append(Time(sec=100 + len(stamps)))
        return stamps[-1]

    def record(endpoint, message):
        sent.append((endpoint, deserialize_message(serialize_message(message), type(message))))
        return Future()

    entities = {
        "node": _clock(stamp),
        "MotionIntent": MotionIntent, "motion_publisher": SimpleNamespace(publish=partial(record, "motion")),
        "FlightCommand": FlightCommand, "SetGpsOrigin": SetGpsOrigin,
        "SetNavigationMode": SetNavigationMode,
        "clients": {
            key: SimpleNamespace(service_is_ready=lambda: True, call_async=partial(record, key))
            for key in ("flight", "origin", "navigation_mode")
        },
    }
    client.adjust_velocity(.25, -.5, .125, -.25)
    client.request_land()
    client.request_land()
    client.request_takeoff(1.25)
    client.request_hover()
    client.reset_controls()
    client.request_set_rates()
    client.request_clear_abnormal()
    client.request_reboot_fcu()
    client.request_set_gp_origin(31., 119., 17.)
    client.request_navigation_mode("map")
    assert not stamps
    for ticket in range(1, 12):
        client._process_one_command(entities, pending)
        assert len(sent) == len(stamps) == ticket
        _, message = sent[-1]
        assert (message.source_id, message.sequence, message.ttl_ms) == ("local", ticket, 1500)
        assert (message.header.stamp if ticket == 1 else message.stamp) == stamps[-1]

    endpoints, messages = zip(*sent)
    assert endpoints == ("motion",) + ("flight",) * 8 + ("origin", "navigation_mode")
    motion, *flight, origin, navigation = messages
    delta = motion.velocity_delta
    assert (delta.x, delta.y, delta.z, motion.yaw_rate_delta) == (.25, -.5, .125, -.25)
    assert [request.command for request in flight] == [2, 2, 1, 3, 4, 5, 6, 7]
    assert flight[2].value == 1.25
    assert (origin.origin.latitude, origin.origin.longitude, origin.origin.altitude) == (31., 119., 17.)
    assert navigation.mode == "map"
    assert list(pending) == list(range(2, 12))
    progress, = client.results_after(0)
    assert progress.ticket == 1 and progress.success and not progress.final
