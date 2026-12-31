"""Isolated virtual Odin publisher, with timestamped acknowledgements.

DDS discovery can block a publish under the Python GIL. Keep that call out of
the FDM and image producer while preserving every measurement and its age.
"""

import socket
import struct
import sys
import time
from collections import deque

from .isolation import DOMAIN, check_network
from .tap import burst_reader, burst_sender

# Only simulated device outputs cross this boundary. No truth pose or metadata.
MEASUREMENT = struct.Struct("<Q12d")  # Source ns, xyz/rpy, linear velocity, gyro.
RECEIPT = struct.Struct("<QQQQ")  # Source, call start, return (Unix ns), call start (monotonic ns).
# One second of 400 Hz odometry. AF_UNIX poll can block after just 70 default
# packet slots during DDS discovery. Reserve room for the same bounded burst.
MAX_PENDING = 400
BURST_BUFFER = 1 << 20
# Keep the two-second shutdown and send limit without a Python poll per packet.
SOCKET_TIMEOUT = struct.pack("@ll", 2, 0)


class Publisher:
    """One inherited local message socket. Never count a send as a ROS publish."""

    def __init__(self, stack, *, burst=False):
        self.pending = deque()
        self.channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            with peer:
                for endpoint in (self.channel, peer):
                    endpoint.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, BURST_BUFFER)
                stack.spawn(
                    "odin",
                    [sys.executable, "-m", "visual_simulation.sitl.odometry", peer.fileno()],
                    pass_fds=(peer.fileno(),),
                )
            self.channel.settimeout(10)
            if self.channel.recv(16) != b"ready":
                raise RuntimeError("模拟 Odin 初始化失败，见 logs/odin.log")
            # At 400 Hz a select and two timeout polls per receipt repeatedly
            # surrender the FDM thread to JPEG workers. Use the kernel timer.
            self.channel.setblocking(True)
            self.channel.setsockopt(socket.SOL_SOCKET, socket.SO_SNDTIMEO, SOCKET_TIMEOUT)
            self.channel.setsockopt(socket.SOL_SOCKET, socket.SO_RCVTIMEO, SOCKET_TIMEOUT)
            # As on the FDM tap, avoid yielding to JPEG workers for ready packets.
            self._send = burst_sender(self.channel) if burst else self.channel.send
            self._poll = burst_reader(self.channel, RECEIPT.size + 1, wait=False) if burst else None
        except BaseException:
            self.channel.close()
            raise

    def submit(self, stamp, observation, pose):
        raw, _ = observation
        payload = MEASUREMENT.pack(stamp, *raw["pose"], *raw["velocity"], *raw["gyro"])
        # A stalled peer must fail the run, not deadlock on two full buffers.
        if len(self.pending) >= MAX_PENDING:
            raise RuntimeError("模拟 Odin 发布积压超过一秒")
        try:
            sent = self._send(payload)
        except BlockingIOError as exc:
            raise TimeoutError("模拟 Odin 发送超时") from exc
        if sent != len(payload):
            raise RuntimeError("模拟 Odin 消息不完整")
        self.pending.append((stamp, observation, pose))

    def receipts(self, *, finish=False):
        """Drain only ready confirmations during flight. Wait for the rest at shutdown."""
        flags = 0 if finish else socket.MSG_DONTWAIT
        while self.pending:
            try:
                if self._poll and not finish:
                    packet = self._poll()
                    if packet is None:
                        return
                else:
                    packet = self.channel.recv(RECEIPT.size + 1, flags)
            except BlockingIOError as exc:
                if finish:
                    raise TimeoutError("模拟 Odin 发布回执超时") from exc
                return
            if len(packet) != RECEIPT.size:
                raise RuntimeError("模拟 Odin 发布进程已退出或回执不完整")
            stamp, entered, returned, mono_ns = RECEIPT.unpack(packet)
            expected, observation, pose = self.pending.popleft()
            if stamp != expected:
                raise RuntimeError("模拟 Odin 回执与曝光不一致")
            yield stamp, observation, pose, entered, returned, mono_ns


def serve(channel):
    """Write production sensor fields to ROS and acknowledge in source order."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    from ..coordinates import quaternion

    rclpy.init(args=[], domain_id=DOMAIN, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = rclpy.create_node("simulation_odin")
    try:
        odom = node.create_publisher(Odometry, "/odin1/odometry_highfreq", qos_profile_sensor_data)
        channel.send(b"ready")
        while packet := channel.recv(MEASUREMENT.size + 1):
            stamp, *data = MEASUREMENT.unpack(packet)
            msg = Odometry()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            msg.header.frame_id, msg.child_frame_id = "odom", "fcu"
            position, q = msg.pose.pose.position, msg.pose.pose.orientation
            position.x, position.y, position.z = data[:3]
            q.x, q.y, q.z, q.w = quaternion(*data[3:6])
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            v.x, v.y, v.z = data[6:9]
            w.x, w.y, w.z = data[9:12]
            mono_ns = time.monotonic_ns()
            entered = time.time_ns()
            odom.publish(msg)
            channel.send(RECEIPT.pack(stamp, entered, time.time_ns(), mono_ns))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    check_network()
    with socket.socket(fileno=int(sys.argv[1])) as sock:
        try:
            serve(sock)
        except KeyboardInterrupt:
            pass
