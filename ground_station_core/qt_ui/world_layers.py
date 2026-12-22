"""世界预览的只读图层。障碍物使用真实尺寸，四旋翼用恒定可读大小表示机体姿态。"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF

from .theme import COLORS
from .world_camera import WorldCamera

if TYPE_CHECKING:
    from .preview_scene import SceneObstacle


def _pen(color: str, width: float) -> QPen:
    return QPen(QColor(color), width, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)


def draw_cylinders(painter: QPainter, camera: WorldCamera, obstacles: tuple[SceneObstacle, ...]) -> None:
    """仿真圆柱以几何中心为基准，俯视时只画相应占地圆。"""
    painter.save()
    painter.setPen(_pen("#788da1", 1.2))
    viewport = QRectF(painter.viewport())
    for obstacle in obstacles:
        x, y, z = obstacle.center
        half_height = obstacle.height / 2
        upper = camera.project(x, y, z + half_height)
        lower = camera.project(x, y, z - half_height)
        rx = obstacle.radius * camera.scale
        ry = rx * math.sin(camera.tilt)
        if not viewport.intersects(QRectF(upper.x() - rx, upper.y() - ry, 2 * rx, 2 * ry + lower.y() - upper.y())):
            continue
        if not camera.overhead:
            side = QPainterPath(upper - QPointF(rx, 0))
            side.lineTo(lower - QPointF(rx, 0))
            side.arcTo(QRectF(lower.x() - rx, lower.y() - ry, 2 * rx, 2 * ry), 180, 180)
            side.lineTo(upper + QPointF(rx, 0))
            side.arcTo(QRectF(upper.x() - rx, upper.y() - ry, 2 * rx, 2 * ry), 0, -180)
            side.closeSubpath()
            painter.setBrush(QColor(105, 129, 151, 71))
            painter.drawPath(side)
        painter.setBrush(QColor(151, 173, 193, 88))
        painter.drawEllipse(upper, rx, ry)
    painter.restore()


def draw_cloud(painter: QPainter, camera: WorldCamera, cloud: tuple) -> None:
    """只画已转换到当前任务系并降采样的点，不从障碍轮廓生成点云。"""
    painter.setPen(QPen(QColor(62, 106, 145, 148), 2.3))
    painter.drawPoints(QPolygonF([camera.project(*p) for p in cloud]))


def draw_tracks(painter: QPainter, camera: WorldCamera, path, trace, tip=None) -> None:
    """区分避障实际发布的执行路径与飞过的历史，二者均不向航点外推。"""
    for points, color in ((path, "#d17611"), (trace, COLORS["success"])):
        if len(points) < 2:
            continue
        line = QPolygonF([camera.project(*p) for p in points])
        if points is trace and tip is not None:
            # 显示中的最后一段止于机体，实测记录仍保留完整采样值。
            line[-1] = camera.project(*tip)
        painter.setPen(_pen(COLORS["surface"], 4.4))
        painter.drawPolyline(line)
        painter.setPen(_pen(color, 2.6))
        painter.drawPolyline(line)


def _body_axes(camera: WorldCamera, roll: float, pitch: float, yaw: float) -> tuple[QPointF, QPointF, QPointF]:
    """按 ENU 的 Rz(yaw) Ry(pitch) Rx(roll) 顺序投影机头、左翼和机背三个单位向量。"""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    x = (camera.x_axis * cy + camera.y_axis * sy) / camera.scale
    y = (camera.y_axis * cy - camera.x_axis * sy) / camera.scale
    z = camera.z_axis / camera.scale
    forward = x * cp - z * sp
    up = x * sp + z * cp
    return forward, y * cr + up * sr, up * cr - y * sr


def draw_vehicle(
    painter: QPainter, camera: WorldCamera, pose: tuple, roll: float, pitch: float,
) -> None:
    """固定逻辑尺寸的四旋翼示意，姿态随实测变化，机头为橙色。"""
    x, y, z, yaw = pose
    center = camera.project(x, y, z)
    forward, left, up = _body_axes(camera, roll, pitch, yaw)
    painter.save()
    if not camera.overhead:
        ground = camera.project(x, y)
        painter.setPen(QPen(QColor("#4d8a9a"), 1.4, Qt.PenStyle.DotLine))
        painter.drawLine(center, ground)
        painter.setPen(_pen("#4d8a9a", 4.0))
        painter.drawPoint(ground)
    # 转子的投影服从机体倾角。图符大小仅用于辨识，不表示桨径或安全半径。
    # 旋翼伸出航点选中圈，接近或离开航点时不改变机体比例。
    arm = 17
    motors = [center + (forward * a + left * b) * arm for a in (-1, 1) for b in (-1, 1)]
    dark, orange = "#114668", "#e48a20"
    for color, width in ((COLORS["surface"], 5.4), (dark, 3.0)):
        painter.setPen(_pen(color, width))
        for motor in motors:
            painter.drawLine(center, motor)
    painter.setBrush(QColor(231, 245, 250, 220))
    painter.setPen(_pen(dark, 1.6))
    # 以两个机体基向量参数化圆环，即使旋翼侧对视线也能退化为可见的线段。
    rim = [(forward * math.cos(a * math.tau / 20) + left * math.sin(a * math.tau / 20)) * 5.8
           for a in range(20)]
    for motor in motors:
        painter.drawPolygon(QPolygonF([motor + p for p in rim]))
        painter.drawEllipse(motor, 1.8, 1.8)
    body = QPolygonF([
        center + forward * 9 + up * 2, center - forward * 5 + left * 6 + up * 2,
        center - forward * 7 + up * 2, center - forward * 5 - left * 6 + up * 2,
    ])
    painter.setBrush(QColor(dark))
    painter.setPen(_pen(COLORS["surface"], 1.4))
    painter.drawPolygon(body)
    painter.setPen(_pen(dark, 3.0))
    painter.drawLine(center - up * 3, center + up * 3)
    length = math.hypot(forward.x(), forward.y())
    if length > 0.05:
        nose = forward / length
        side = QPointF(-nose.y(), nose.x())
        base = center + nose * 22
        painter.setPen(_pen(COLORS["surface"], 1.4))
        painter.setBrush(QColor(orange))
        painter.drawPolygon(QPolygonF([base + nose * 10, base + side * 5, base - side * 5]))
    painter.restore()
