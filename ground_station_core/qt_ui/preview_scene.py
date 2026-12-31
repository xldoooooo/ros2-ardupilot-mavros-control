"""ground_station 原生场景的只读数据源。直接读取执行路径、仿真标记、可选点云和详情中的 Odin 原始位姿。
沿用主窗已接收的机载状态，不启动转发器，不创建控制发布者或服务客户端。
"""

from __future__ import annotations

import math
import struct
import threading
from contextlib import ExitStack
from dataclasses import dataclass
from time import monotonic

from PySide6.QtGui import QQuaternion

from ..config import HARDWARE_DOMAIN_ID, INTERFACE_PREFIX, SIMULATION_DOMAIN_ID
from ..models import VehicleSnapshot
from .odin_readout import OdinFeed, OdinReading

Point = tuple[float, float, float]

# 与旧预览相同，使用本机接收时钟，不比较机载和地面墙钟。
_TIMEOUT = 0.8
# 避障桥最多每 0.5 秒下发一次可选点云；不叠加旧扫描，不在 GUI 中重建地图。
_CLOUD_TIMEOUT = 1.5
CLOUD_LIMIT = 1500
# ControlStatus.AVOIDANCE_EXECUTING，对应 VehicleSnapshot.avoidance_state。
AVOIDANCE_EXECUTING = 2
PREVIEW_DOMAINS = {"simulation": SIMULATION_DOMAIN_ID, "hardware": HARDWARE_DOMAIN_ID}


@dataclass(frozen=True, slots=True)
class SceneObstacle:
    """仿真发布的竖直圆柱，中心为几何中心，长度单位为米。"""

    center: Point
    radius: float
    height: float


@dataclass(frozen=True, slots=True)
class SceneFrame:
    """画布的一帧只读任务坐标，空元组明确撤销旧图层。"""

    obstacles: tuple[SceneObstacle, ...] = ()
    path: tuple[Point, ...] = ()
    cloud: tuple[Point, ...] = ()
    reason: str = ""


def _position(value) -> Point:
    return value.x, value.y, value.z


def _valid_transform(transform: tuple[float, ...]) -> bool:
    return (len(transform) == 7 and all(map(math.isfinite, transform))
            and 1e-8 <= math.hypot(*transform[3:]) < math.inf)


def task_attitude(snapshot: VehicleSnapshot) -> Point | None:
    """机体姿态转到当前任务系。倾斜地图须整体旋转三个机体轴，不能只减航向角。"""
    roll, pitch, yaw = snapshot.roll, snapshot.pitch, snapshot.task_pose[3]
    if not all(map(math.isfinite, (roll, pitch, yaw))):
        return None
    if snapshot.navigation_frame != "map":
        return roll, pitch, yaw
    if not _valid_transform(snapshot.task_to_local):
        return None
    x, y, z, w = snapshot.task_to_local[3:]
    if not x and not y:
        # 对齐重力时，直接沿用机载上报的任务航向。
        return roll, pitch, yaw
    if not math.isfinite(snapshot.yaw):
        return None
    norm = math.hypot(x, y, z, w)
    local_to_task = QQuaternion(w / norm, -x / norm, -y / norm, -z / norm)
    body = (QQuaternion.fromAxisAndAngle(0, 0, 1, math.degrees(snapshot.yaw))
            * QQuaternion.fromAxisAndAngle(0, 1, 0, math.degrees(pitch))
            * QQuaternion.fromAxisAndAngle(1, 0, 0, math.degrees(roll)))
    matrix = (local_to_task * body).toRotationMatrix()
    horizontal = math.hypot(matrix[0, 0], matrix[1, 0])
    pitch = math.atan2(-matrix[2, 0], horizontal)
    if horizontal < 1e-6:  # 机头垂直，合并绕同一轴的滚转和航向。
        return 0.0, pitch, math.atan2(-matrix[0, 1], matrix[1, 1])
    return math.atan2(matrix[2, 1], matrix[2, 2]), pitch, math.atan2(matrix[1, 0], matrix[0, 0])


def _cloud_points(message) -> tuple[Point, ...]:
    """只解码桥已筛选的 XYZ float32，按行跨距抽取真实样本，避免读取填充字节。"""
    width, height = message.width, message.height
    step, row = message.point_step, message.row_step
    data = memoryview(message.data)
    if (not width or not height or step < 12 or row < width * step or len(data) < row * height):
        return ()
    # PointField.FLOAT32 = 7；字段不一定连续，也不要求按 XYZ 顺序排列。
    fields = {field.name: field.offset for field in message.fields
              if field.datatype == 7 and field.count == 1 and 0 <= field.offset <= step - 4}
    if not all(axis in fields for axis in "xyz"):
        return ()
    x, y, z = (fields[axis] for axis in "xyz")
    read = struct.Struct(">f" if message.is_bigendian else "<f").unpack_from
    total = width * height
    count = min(total, CLOUD_LIMIT)
    points = []
    for index in range(count):
        r, c = divmod(index * total // count, width)
        start = r * row + c * step
        point = (read(data, start + x)[0], read(data, start + y)[0], read(data, start + z)[0])
        if all(map(math.isfinite, point)):
            points.append(point)
    return tuple(points)


def _in_task_frame(scene: SceneFrame, transform: tuple[float, ...]) -> SceneFrame:
    """用当前 task_to_local 的逆变换重投影。平移已含机载原点偏置，不能再叠加外参。"""
    tx, ty, tz, qx, qy, qz, qw = transform
    norm = math.hypot(qx, qy, qz, qw)
    qx, qy, qz, qw = -qx / norm, -qy / norm, -qz / norm, qw / norm

    def project(point: Point) -> Point:
        x, y, z = point[0] - tx, point[1] - ty, point[2] - tz
        ux = 2.0 * (qy * z - qz * y)
        uy = 2.0 * (qz * x - qx * z)
        uz = 2.0 * (qx * y - qy * x)
        task = (x + qw * ux + qy * uz - qz * uy,
                y + qw * uy + qz * ux - qx * uz,
                z + qw * uz + qx * uy - qy * ux)
        if not all(map(math.isfinite, task)):
            raise ValueError("地图坐标超出范围")
        return task

    return SceneFrame(
        tuple(SceneObstacle(project(item.center), item.radius, item.height) for item in scene.obstacles),
        tuple(map(project, scene.path)), tuple(map(project, scene.cloud)), scene.reason,
    )


class _Subscriber(threading.Thread):
    """每个通信域和定位会话一条接收线程。解析放在锁外，只交换最新不可变数据。"""

    def __init__(self, domain_id: int, frame: str) -> None:
        # 切页时只发退出信号，不阻塞 Qt。进程退出则必须等 DDS 资源释放后再卸载原生库。
        super().__init__(name="preview-scene", daemon=False)
        self.domain_id = domain_id
        self._frame = frame
        self.stopping = threading.Event()
        self._lock = threading.Lock()
        self._session = None
        self._controller = ""
        self._reset_at = -math.inf
        self._executing_at = -math.inf
        self._path: tuple[Point, ...] = ()
        self._path_at = -math.inf
        self._markers: dict[tuple[str, int], tuple[float, SceneObstacle]] = {}
        self._cloud: tuple[Point, ...] = ()
        self._cloud_at = -math.inf
        self._want_cloud = False
        self.odin = OdinFeed()
        self._error = ""
        self._path_error = ""
        self._marker_error = ""
        self._cloud_error = ""

    def _on_result(self, message) -> None:
        """桥、规划器和坐标版本始终有效；能力心跳的空控制器身份不代表换机。"""
        key = message.bridge_session, message.planner_session, message.coordinate_revision
        controller = message.controller_session
        with self._lock:
            if ((self._session is not None and self._session != key)
                    or (controller and self._controller and controller != self._controller)):
                self._path = self._cloud = ()
                self._markers.clear()
                self._executing_at = -math.inf
                self._reset_at = monotonic()
            self._session = key
            if controller:
                self._controller = controller

    def _on_path(self, message) -> None:
        """仅接受机载已经采样的执行路径。空路径、异系或坏点撤销整条曲线。"""
        now = monotonic()
        points = ()
        if message.header.frame_id == self._frame:
            points = tuple(_position(item.pose.position) for item in message.poses)
            if (any(item.header.frame_id not in ("", self._frame) for item in message.poses)
                    or not all(all(map(math.isfinite, point)) for point in points)):
                points = ()
        with self._lock:
            self._path = points if now - self._executing_at <= _TIMEOUT else ()
            self._path_at = now

    def _on_markers(self, message) -> None:
        """仿真 Marker 的 map 始终是 MAVROS local；保留同批 ADD、DELETE 和 DELETEALL 顺序。"""
        now = monotonic()
        with self._lock:
            for item in message.markers:
                if item.action == item.DELETEALL:
                    self._markers.clear()
                    continue
                key = item.ns, item.id
                self._markers.pop(key, None)
                if item.action != item.ADD or item.type != item.CYLINDER or item.header.frame_id != "map":
                    continue
                center = _position(item.pose.position)
                diameter, width, height = _position(item.scale)
                if (all(map(math.isfinite, (*center, diameter, width, height)))
                        and diameter > 0 and width == diameter and height > 0):
                    self._markers[key] = now, SceneObstacle(center, diameter / 2, height)

    def _on_cloud(self, message) -> None:
        now = monotonic()
        points = _cloud_points(message) if message.header.frame_id == self._frame else ()
        with self._lock:
            if self._want_cloud:
                self._cloud, self._cloud_at = points, now

    def frame(self, snapshot: VehicleSnapshot, cloud: bool) -> SceneFrame:
        """消费主窗口已有状态，制动、等待、降落或流超时都不可回放旧轨迹。"""
        now = monotonic()
        with self._lock:
            self._want_cloud = cloud
            if not cloud or now - self._cloud_at > _CLOUD_TIMEOUT:
                self._cloud = ()
            # 版本切换后的首个刷新仍可能带着上个会话的状态，不能重新启用路径。
            status_at = now - snapshot.status_age_seconds
            if snapshot.avoidance_state == AVOIDANCE_EXECUTING and status_at >= self._reset_at:
                self._executing_at = status_at
            else:
                self._executing_at = -math.inf
            if now - self._executing_at > _TIMEOUT or now - self._path_at > _TIMEOUT:
                self._path = ()
            self._markers = {key: pair for key, pair in self._markers.items() if now - pair[0] <= _TIMEOUT}
            obstacles = tuple(obstacle for _, obstacle in self._markers.values())
            if self._error:
                return SceneFrame(reason=self._error)
            reason = self._path_error or self._marker_error
            if cloud and not self._cloud:
                reason = reason or self._cloud_error or "等待点云更新"
            return SceneFrame(obstacles, self._path, self._cloud, reason)

    def run(self) -> None:
        """仅在已确认的域内创建独立 context，不修改进程环境或主控制器的执行器。"""
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor

            with ExitStack() as cleanup:
                if self.stopping.is_set():
                    return
                context = rclpy.Context()
                rclpy.init(args=[], context=context, domain_id=self.domain_id,
                           signal_handler_options=rclpy.SignalHandlerOptions.NO)
                cleanup.callback(context.try_shutdown)
                if self.stopping.is_set():
                    return
                node = rclpy.create_node(
                    "ground_station_native_preview", context=context, use_global_arguments=False,
                    enable_rosout=False, start_parameter_services=False,
                )
                cleanup.callback(node.destroy_node)
                executor = SingleThreadedExecutor(context=context)
                cleanup.callback(executor.shutdown)
                executor.add_node(node)
                self._listen(node, executor)
        except Exception as exc:  # noqa: BLE001 - 独立预览异常不影响现有飞行连接。
            self._error = f"场景预览不可用 · {exc}"

    def _listen(self, node, executor) -> None:
        """路径与版本使用可靠小队列，传感器流按需订阅并且只保留最新一帧。"""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        try:
            from nav_msgs.msg import Path

            from guided_interfaces.msg import AvoidanceResult

            node.create_subscription(AvoidanceResult, f"{INTERFACE_PREFIX}/avoidance_result", self._on_result, reliable)
            node.create_subscription(Path, f"{INTERFACE_PREFIX}/avoidance_path", self._on_path, reliable)
        except Exception as exc:  # noqa: BLE001 - 允许旧工作区保留其余图层。
            self._path_error = f"避障路径不可用 · {exc}"
        if self.domain_id == SIMULATION_DOMAIN_ID:
            try:
                from visualization_msgs.msg import MarkerArray

                node.create_subscription(MarkerArray, "/simulation/obstacles", self._on_markers, reliable)
            except Exception as exc:  # noqa: BLE001
                self._marker_error = f"仿真障碍物不可用 · {exc}"
        subscription = None
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE)
        while not self.stopping.is_set():
            self.odin.sync(node, sensor_qos)
            if self._want_cloud and subscription is None and not self._cloud_error:
                try:
                    from sensor_msgs.msg import PointCloud2

                    subscription = node.create_subscription(
                        PointCloud2, f"{INTERFACE_PREFIX}/obstacle_preview", self._on_cloud, sensor_qos,
                    )
                except Exception as exc:  # noqa: BLE001
                    self._cloud_error = f"点云预览不可用 · {exc}"
            elif not self._want_cloud:
                self._cloud_error = ""
                if subscription is not None:
                    node.destroy_subscription(subscription)
                    subscription = None
            executor.spin_once(timeout_sec=0.05)


class PreviewScene:
    """由主窗口刷新驱动。会话切换时直接丢弃旧接收器，迟到回调无法进入新场景。"""

    def __init__(self) -> None:
        self._key = None
        self._subscriber: _Subscriber | None = None
        # 原始里程计不属于场景，不能随场景投影、插值或传入画布。
        self.odin: OdinReading | None = None

    def close(self) -> None:
        """立即断开界面引用，后台线程自行退出和清理 DDS，不在 Qt 线程等待。"""
        self.odin = None
        if self._subscriber is not None:
            self._subscriber.stopping.set()
            self._subscriber = None
            self._key = None

    def refresh(
        self, snapshot: VehicleSnapshot, mode: str, domain_id: int | None, *, cloud: bool = False, odin: bool = False,
    ) -> SceneFrame:
        """仅读取主窗口确认的现行域，定位无效或飞机失联时立即清除所有叠加物。"""
        if (domain_id is None or PREVIEW_DOMAINS.get(mode) != domain_id or not snapshot.onboard_available
                or not snapshot.connected or snapshot.endpoint_conflict
                or snapshot.navigation_frame not in ("map", "odom")
                or not 0 <= snapshot.status_age_seconds <= _TIMEOUT):
            self.close()
            return SceneFrame()
        # FCU 定位失效时可独立检查 Odin。恢复时换接收器，不能回放失效期间的场景。
        bad_map = snapshot.navigation_frame == "map" and not _valid_transform(snapshot.task_to_local)
        scene_ready = snapshot.local_position_valid and snapshot.navigation_ready and not bad_map
        reason = "地图坐标变换无效" if bad_map else ""
        if not scene_ready and not odin:
            self.close()
            return SceneFrame(reason=reason)
        key = mode, domain_id, snapshot.navigation_frame, snapshot.navigation_map, scene_ready
        if self._key != key:
            self.close()
            # 两个机载预览话题始终发 FCU local。选 map 后通过 fcu_local 与真正的地图区分。
            frame = "fcu_local" if snapshot.navigation_frame == "map" else "map"
            self._subscriber = _Subscriber(domain_id, frame)
            self._key = key
            try:
                self._subscriber.start()
            except RuntimeError as exc:
                self.close()
                return SceneFrame(reason=f"场景预览不可用 · {exc}")
        self.odin = self._subscriber.odin.read(odin, _TIMEOUT)
        if not scene_ready:
            return SceneFrame(reason=reason)
        scene = self._subscriber.frame(snapshot, cloud)
        if snapshot.navigation_frame == "odom":
            return scene
        try:
            return _in_task_frame(scene, snapshot.task_to_local)
        except ValueError:
            return SceneFrame(reason="地图坐标变换无效")
