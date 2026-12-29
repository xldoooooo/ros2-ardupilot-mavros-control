"""地面航点预览只消费最新编辑与权威遥测，ROS 发布者随连接懒创建。"""

from __future__ import annotations

import math
import queue
import threading
from collections.abc import Callable
from dataclasses import dataclass

from .event_log import EventLog
from .models import VehicleSnapshot

# RViz 只读预览话题固定在地面站命名空间，避免与机载规划/感知话题混淆。
WAYPOINT_MARKERS_TOPIC = "/ground_station/waypoint_markers"
WAYPOINT_PATH_TOPIC = "/ground_station/waypoint_path"
VEHICLE_POSE_TOPIC = "/ground_station/vehicle_pose"
PREVIEW_FRAME_ID = "map"
# Map navigation keeps FCU coordinates in a distinct display frame from Odin map.
MAP_PREVIEW_FRAME_ID = "fcu_local"

# 航点球、编号文字与文字抬升量使用米制，适配当前小型四旋翼模型。
_WAYPOINT_MARKER_DIAMETER_METERS = 0.32
_WAYPOINT_LABEL_HEIGHT_METERS = 0.24
_WAYPOINT_LABEL_OFFSET_METERS = 0.30


def task_waypoint_to_local(
    waypoint, snapshot: VehicleSnapshot
) -> tuple[float, float, float, float]:
    """Transform task positions and heading into the FCU frame used by RViz."""
    if snapshot.navigation_frame == "odom":
        return tuple(waypoint)
    if not snapshot.navigation_ready or snapshot.navigation_frame != "map":
        raise ValueError(snapshot.navigation_detail or "地图定位未就绪，不能预览航点")
    tx, ty, tz, qx, qy, qz, qw = snapshot.task_to_local
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-8 or not math.isfinite(norm):
        raise ValueError("地图到飞控坐标变换无效")
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))

    def rotate(x, y, z):
        """Apply a normalized quaternion to one vector."""
        ux = 2.0 * (qy * z - qz * y)
        uy = 2.0 * (qz * x - qx * z)
        uz = 2.0 * (qx * y - qy * x)
        return (
            x + qw * ux + qy * uz - qz * uy,
            y + qw * uy + qz * ux - qx * uz,
            z + qw * uz + qx * uy - qy * ux,
        )

    x, y, z, yaw = waypoint[:4]
    x, y, z = rotate(x, y, z)
    hx, hy, _ = rotate(math.cos(yaw), math.sin(yaw), 0.0)
    return x + tx, y + ty, z + tz, math.atan2(hy, hx)


@dataclass(frozen=True)
class PreviewPublishers:
    """仅当前 ROS 线程持有发布者，不在跨域的队列内保存 ROS 实体。"""
    node: object
    marker_type: type
    marker_array_type: type
    path_type: type
    pose_type: type
    markers: object
    path: object
    vehicle_pose: object

    @classmethod
    def create(cls, node) -> PreviewPublishers:
        """首次发布时按预览和位姿各自的持久性创建发布者。"""
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        from visualization_msgs.msg import Marker, MarkerArray

        retained_qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pose_qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.VOLATILE,
        )
        return cls(
            node, Marker, MarkerArray, Path, PoseStamped,
            node.create_publisher(MarkerArray, WAYPOINT_MARKERS_TOPIC, retained_qos),
            node.create_publisher(Path, WAYPOINT_PATH_TOPIC, retained_qos),
            node.create_publisher(PoseStamped, VEHICLE_POSE_TOPIC, pose_qos),
        )

    def publish_pose(self, status_message: object) -> None:
        """把机载权威 ControlStatus 欧拉角转换为本地 RViz PoseStamped。"""
        if not bool(getattr(status_message, "local_position_valid", False)):
            return
        if (getattr(status_message, "navigation_frame", "odom") == "map"
                and not bool(getattr(status_message, "navigation_ready", False))):
            return

        position = getattr(status_message, "position")
        roll = float(getattr(status_message, "roll"))
        pitch = float(getattr(status_message, "pitch"))
        yaw = float(getattr(status_message, "yaw"))
        values = (
            float(position.x),
            float(position.y),
            float(position.z),
            roll,
            pitch,
            yaw,
        )
        if not all(math.isfinite(value) for value in values):
            return

        half_roll = roll * 0.5
        half_pitch = pitch * 0.5
        half_yaw = yaw * 0.5
        cr, sr = math.cos(half_roll), math.sin(half_roll)
        cp, sp = math.cos(half_pitch), math.sin(half_pitch)
        cy, sy = math.cos(half_yaw), math.sin(half_yaw)

        pose = self.pose_type()
        pose.header.frame_id = (
            MAP_PREVIEW_FRAME_ID
            if getattr(status_message, "navigation_frame", "odom") == "map"
            else PREVIEW_FRAME_ID
        )
        # 保留机载状态源时刻，避免地面接收时刻替换采样时刻。
        header = getattr(status_message, "header", None)
        pose.header.stamp = (
            header.stamp if header is not None else self.node.get_clock().now().to_msg()
        )
        (
            pose.pose.position.x,
            pose.pose.position.y,
            pose.pose.position.z,
        ) = values[:3]
        pose.pose.orientation.x = sr * cp * cy - cr * sp * sy
        pose.pose.orientation.y = cr * sp * cy + sr * cp * sy
        pose.pose.orientation.z = cr * cp * sy - sr * sp * cy
        pose.pose.orientation.w = cr * cp * cy + sr * sp * sy
        self.vehicle_pose.publish(pose)


class WaypointPreview:
    """跨线程只排队最新的航点快照，变换刷新不进入飞行命令队列。"""

    def __init__(self, events: EventLog):
        self._events = events
        self._queue: queue.Queue[tuple] = queue.Queue(maxsize=1)
        self._enabled = threading.Event()
        self._waypoints: tuple = ()
        self._transform: tuple = ()
        self._log_key: tuple | None = None

    def reset(self) -> None:
        """在 context 切换/停止时丢弃旧域中的本地预览快照。"""
        self._enabled.clear()
        self._transform = ()
        self._log_key = None
        while True:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                return

    def submit(self, waypoints, ready: Callable[[], bool]) -> bool:
        """把最新航点快照交给 ROS 线程；不申请租约也不发送飞行命令。"""
        try:
            normalized = tuple(
                tuple(float(value) for value in waypoint[:4])
                for waypoint in waypoints
            )
        except (TypeError, ValueError) as exc:
            self._events.error("visualization", f"航点预览数据无效：{exc}")
            return False
        if any(
            len(waypoint) != 4
            or not all(math.isfinite(value) for value in waypoint)
            for waypoint in normalized
        ):
            self._events.error(
                "visualization", "航点预览要求每行包含四个有限数值 X/Y/Z/Yaw"
            )
            return False
        if not ready():
            self._events.warn("visualization", "ROS 2 客户端未就绪，无法发布航点预览")
            return False

        self._waypoints = normalized
        # 队列满时丢弃旧快照，确保快速编辑后只渲染最后一次完整列表。
        while True:
            try:
                self._queue.put_nowait(normalized)
                break
            except queue.Full:
                try:
                    self._queue.get_nowait()
                except queue.Empty:
                    continue
        self._enabled.set()
        return True

    def observe(
        self, snapshot: VehicleSnapshot, message, publishers: PreviewPublishers | None, *,
        hardware: bool, ready: Callable[[], bool],
    ) -> None:
        """坐标变换更新时重排预览。仿真复用同域 MAVROS 位姿，不另发地面聚合位姿。"""
        key = (snapshot.navigation_frame, snapshot.navigation_ready, snapshot.task_to_local)
        if self._enabled.is_set() and self._waypoints and key != self._transform:
            self._transform = key
            self.submit(self._waypoints, ready)
        if hardware and self._enabled.is_set() and publishers is not None:
            try:
                publishers.publish_pose(message)
            except Exception as exc:
                self._enabled.clear()
                self._events.error("visualization", f"实时位姿预览发布失败：{exc}")

    def send_one(
        self, node, read_snapshot: Callable[[], VehicleSnapshot], publishers: PreviewPublishers | None,
    ) -> PreviewPublishers | None:
        """发布最新航点球、编号和逐点直连 Path；空列表会清除旧预览。"""
        try:
            waypoints = self._queue.get_nowait()
        except queue.Empty:
            return publishers

        try:
            if publishers is None:
                publishers = PreviewPublishers.create(node)
            marker_type = publishers.marker_type
            marker_array = publishers.marker_array_type()
            path = publishers.path_type()
            pose_type = publishers.pose_type
            # 保留型航点是静态标注，用最新 TF；地面时钟/旧发布时间不能作为机载 TF 查询时刻。
            stamp = path.header.stamp
            snapshot = read_snapshot()
            self._transform = (
                snapshot.navigation_frame, snapshot.navigation_ready, snapshot.task_to_local
            )
            frame_id = (
                MAP_PREVIEW_FRAME_ID
                if snapshot.navigation_frame == "map" and snapshot.navigation_ready
                else PREVIEW_FRAME_ID
            )

            # 未定位时只清屏；使用固定显示系，避免缺少地图 TF 时清空消息反而积压。
            # DELETEALL 与新 ADD 放在同一有序 MarkerArray，缩短列表时不会残留旧编号。
            clear_marker = marker_type()
            clear_marker.header.frame_id = frame_id
            clear_marker.header.stamp = stamp
            clear_marker.action = marker_type.DELETEALL
            marker_array.markers.append(clear_marker)

            path.header.frame_id = frame_id
            path.header.stamp = stamp
            self._waypoints = waypoints
            # Map-mode local values use an alias, never Odin's real map frame.
            local_waypoints = (
                tuple(task_waypoint_to_local(point, snapshot) for point in waypoints)
                if snapshot.navigation_ready else ()
            )
            for index, (x, y, z, yaw) in enumerate(local_waypoints):
                sphere = marker_type()
                sphere.header.frame_id = frame_id
                sphere.header.stamp = stamp
                sphere.ns = "ground_station_waypoints"
                sphere.id = index
                sphere.type = marker_type.SPHERE
                sphere.action = marker_type.ADD
                sphere.pose.position.x = x
                sphere.pose.position.y = y
                sphere.pose.position.z = z
                sphere.pose.orientation.w = 1.0
                sphere.scale.x = _WAYPOINT_MARKER_DIAMETER_METERS
                sphere.scale.y = _WAYPOINT_MARKER_DIAMETER_METERS
                sphere.scale.z = _WAYPOINT_MARKER_DIAMETER_METERS
                sphere.color.r = 0.10
                sphere.color.g = 0.55
                sphere.color.b = 0.95
                sphere.color.a = 0.95
                marker_array.markers.append(sphere)

                label = marker_type()
                label.header.frame_id = frame_id
                label.header.stamp = stamp
                label.ns = "ground_station_waypoint_labels"
                label.id = index
                label.type = marker_type.TEXT_VIEW_FACING
                label.action = marker_type.ADD
                label.pose.position.x = x
                label.pose.position.y = y
                label.pose.position.z = z + _WAYPOINT_LABEL_OFFSET_METERS
                label.pose.orientation.w = 1.0
                label.scale.z = _WAYPOINT_LABEL_HEIGHT_METERS
                label.color.r = 0.08
                label.color.g = 0.12
                label.color.b = 0.18
                label.color.a = 1.0
                label.text = str(index + 1)
                marker_array.markers.append(label)

                pose = pose_type()
                pose.header.frame_id = frame_id
                pose.header.stamp = stamp
                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.position.z = z
                pose.pose.orientation.z = math.sin(yaw * 0.5)
                pose.pose.orientation.w = math.cos(yaw * 0.5)
                path.poses.append(pose)

            publishers.markers.publish(marker_array)
            publishers.path.publish(path)
            log_key = (waypoints, frame_id, snapshot.navigation_ready)
            if log_key != self._log_key:
                self._log_key = log_key
                self._events.info(
                    "visualization",
                    f"RViz 航点预览已发布：{len(local_waypoints)} 个航点、"
                    f"{max(0, len(local_waypoints) - 1)} 段直线；frame={frame_id}，"
                    f"定位{'就绪' if snapshot.navigation_ready else '未就绪'}",
                )
        except Exception as exc:
            self._enabled.clear()
            self._events.error("visualization", f"航点预览发布失败：{exc}")
        return publishers
