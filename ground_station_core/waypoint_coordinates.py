"""任务坐标到飞控本地坐标的纯变换。预检与预览使用同一实现。"""

from __future__ import annotations

import math

from .models import VehicleSnapshot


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
