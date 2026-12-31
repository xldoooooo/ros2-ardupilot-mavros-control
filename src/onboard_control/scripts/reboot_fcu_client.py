#!/usr/bin/env python3
"""Onboard reboot client: acquire a lease, request the shared command and print results.

Run through scripts/onboard/reboot_fcu.sh; never calls MAVROS, arms, takes off or restarts a process.
"""
import time
import uuid

import rclpy
from rclpy.qos import qos_profile_sensor_data
from guided_interfaces.msg import CommandResult, ControlHeartbeat, ControlStatus
from guided_interfaces.srv import AcquireControl, FlightCommand


def main() -> int:
    """Bound discovery and completion; release our lease even after a rejected command."""
    status_fields = ControlStatus.get_fields_and_field_types()
    if status_fields.get("lease_grant_sequence") != "uint64":
        print("请重建 guided_interfaces，ControlStatus 缺少持权序号", flush=True)
        return 1
    # This standalone client also uses the 3.12 status and flight command wire layouts.
    if (status_fields.get("locked_motion_guard") != "uint8"
            or status_fields.get("motion_guard_state") != "uint8"
            or status_fields.get("motion_guard_detail") != "string"
            or FlightCommand.Request.get_fields_and_field_types().get("motion_guard") != "uint8"):
        print("请重建 guided_interfaces，ControlStatus 或 FlightCommand 缺少运动保护字段", flush=True)
        return 1
    rclpy.init()
    node = rclpy.create_node("onboard_reboot_client")
    source = "onboard-reboot-" + uuid.uuid4().hex[:12]
    instance = uuid.uuid4().int >> 64
    generation = 0
    sequence = 0
    reboot_ticket = None
    status = None
    final = None
    lease_owned = False
    prefix = "/onboard_control"

    def envelope(request):
        nonlocal sequence
        sequence += 1
        request.stamp = node.get_clock().now().to_msg()
        request.source_id = source
        request.sequence = sequence
        request.lease_generation = generation
        if isinstance(request, AcquireControl.Request):
            request.client_instance = instance
        return request

    def on_status(message):
        nonlocal status
        status = message

    def on_result(message):
        nonlocal final
        if (message.source_id == source and message.command == "reboot_fcu"
                and message.sequence == reboot_ticket and message.lease_generation == generation):
            print(message.message, flush=True)
            if message.final:
                final = message.status == CommandResult.STATUS_SUCCEEDED

    def wait_future(future, seconds=5.0):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError("机载服务响应超时；不自动重发重启")
        return future.result()

    def heartbeat():
        nonlocal sequence
        if not lease_owned:
            return
        sequence += 1
        message = ControlHeartbeat()
        message.header.stamp = node.get_clock().now().to_msg()
        message.source_id = source
        message.sequence = sequence
        message.lease_duration_ms = 3000
        message.lease_generation = generation
        publisher.publish(message)

    node.create_subscription(ControlStatus, prefix + "/status", on_status, qos_profile_sensor_data)
    node.create_subscription(CommandResult, prefix + "/command_result", on_result, 50)
    publisher = node.create_publisher(ControlHeartbeat, prefix + "/heartbeat", 10)
    lease = node.create_client(AcquireControl, prefix + "/acquire_control")
    flight = node.create_client(FlightCommand, prefix + "/flight_command")
    node.create_timer(0.2, heartbeat)
    try:
        deadline = time.monotonic() + 8.0
        while status is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if status is None or not lease.wait_for_service(timeout_sec=2) or not flight.wait_for_service(timeout_sec=2):
            raise RuntimeError("onboard_control 服务异常或不可用")
        if node.count_publishers(prefix + "/status") != 1:
            raise RuntimeError("机载服务端点不唯一")
        if status.interface_version != "3.12":
            raise RuntimeError("机载接口版本不匹配，要求 3.12")
        if not status.fcu_connected or status.armed or not status.on_ground or status.reboot_in_progress or status.control_mode != ControlStatus.MODE_IDLE:
            raise RuntimeError("飞控不满足在线、未解锁、已落地、待机条件")
        request = envelope(AcquireControl.Request())
        request.lease_duration_ms = 3000
        reply = wait_future(lease.call_async(request))
        if not reply.granted:
            raise RuntimeError(reply.message)
        if not reply.lease_generation:
            raise RuntimeError("机载未返回有效持权代次")
        generation = reply.lease_generation
        lease_owned = True
        request = envelope(FlightCommand.Request())
        request.ttl_ms = 3000
        request.command = FlightCommand.Request.COMMAND_REBOOT_FCU
        reboot_ticket = request.sequence
        reply = wait_future(flight.call_async(request))
        if not reply.accepted:
            raise RuntimeError(reply.message)
        print(reply.message, flush=True)
        deadline = time.monotonic() + 100.0
        while final is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if final is None:
            raise RuntimeError("未收到重启终态，请检查机载日志；不会重发重启")
        return 0 if final else 1
    except Exception as error:
        print(f"重启失败：{error}", flush=True)
        return 1
    finally:
        if lease_owned:
            request = envelope(AcquireControl.Request())
            request.release = True
            request.lease_duration_ms = 3000
            lease_owned = False
            try:
                wait_future(lease.call_async(request), 2.0)
            except Exception:
                pass  # Bounded lease expires even if the server disappeared.
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
