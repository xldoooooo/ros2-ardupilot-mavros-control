"""ground_station 详细状态中的 Odin 原始读数。复用只读预览线程，不接入任务坐标转换或控制。"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass
from time import monotonic

# 与机载校准、标记面板读取同一条未经 Tag 修正的飞控中心里程计。
ODIN_TOPIC = "/odin1/odometry_highfreq"


@dataclass(frozen=True, slots=True)
class OdinReading:
    """位置单位为米，三个角度为度。时间仅指地面收到原始帧的单调时刻。"""

    pose: tuple[float, float, float, float, float, float] | None = None
    received_at: float = 0.0
    reason: str = ""


def _decode(message) -> OdinReading:
    """只接受项目驱动已补偿安装外参的 odom ← fcu，不把机体系 twist 当作世界速度。"""
    if message.header.frame_id != "odom" or message.child_frame_id != "fcu":
        return OdinReading(reason="坐标系不符，需 odom ← fcu")
    p = message.pose.pose.position
    q = message.pose.pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not all(map(math.isfinite, (p.x, p.y, p.z, norm))) or norm < 1e-9:
        return OdinReading(reason="原始位姿无效")
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return OdinReading((p.x, p.y, p.z, math.degrees(yaw), math.degrees(pitch), math.degrees(roll)), monotonic())


class OdinFeed:
    """按需订阅，ROS 对象只在预览线程使用。收起详情或丢失数据后须等新帧。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._enabled = False
        self._subscription = None
        self._failed = False
        self._latest = OdinReading()

    def read(self, enabled: bool, timeout: float) -> OdinReading | None:
        with self._lock:
            self._enabled = enabled
            if not enabled:
                self._latest = OdinReading()
                return None
            if self._latest.pose and monotonic() - self._latest.received_at > timeout:
                self._latest = OdinReading(reason="数据超时")
            return self._latest

    def _receive(self, message) -> None:
        if self._subscription.get_publisher_count() > 1:
            reading = OdinReading(reason="多个 Odin 发布者")
        else:
            reading = _decode(message)
        with self._lock:
            if self._enabled:
                self._latest = reading

    def sync(self, node, qos) -> None:
        """跟随展开状态创建或撤销订阅。缺失可选消息包不影响其他预览图层。"""
        if not self._enabled:
            if self._subscription is not None:
                node.destroy_subscription(self._subscription)
                self._subscription = None
            self._failed = False
        elif self._subscription is None and not self._failed:
            try:
                from nav_msgs.msg import Odometry

                self._subscription = node.create_subscription(Odometry, ODIN_TOPIC, self._receive, qos)
            except Exception as exc:  # noqa: BLE001 - 仅停用这一行，重新展开时重试。
                with self._lock:
                    self._failed = True
                    self._latest = OdinReading(reason=f"Odin 订阅失败 · {exc}")
