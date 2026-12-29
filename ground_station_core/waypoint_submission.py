"""地面航点提交的共享校验规则。不依赖 Qt、ROS 连接或服务端点。"""

from __future__ import annotations

from .config import MAX_WAYPOINT_COUNT
from .models import VehicleSnapshot, WaypointFlightStrategy
from .waypoint_io import RouteTag, WaypointCollection, normalize_waypoint


def validate_tag_search(snapshot: VehicleSnapshot, points: WaypointCollection, requested: bool) -> bool:
    """只对本次执行列表中启用的校准点求证寻码能力。"""
    if not requested or not any(point.is_calibration for point in points):
        return False
    if requested is not True:
        raise ValueError("自动寻码必须明确选择开启或关闭")
    if reason := snapshot.tag_search_error():
        raise ValueError(reason)
    return True


def validate_waypoint_task(
    waypoints, *, coordinate_frame: str, strategy: object, local_coordinates: bool = False,
) -> WaypointCollection:
    """校验地面提交字段与已知支持范围；Tag 配置/滑窗由机载端权威复核。"""
    points = []
    for index, point in enumerate(waypoints, start=1):
        try:
            points.append(normalize_waypoint(point))
        except ValueError as exc:
            raise ValueError(f"航点 #{index}：{exc}") from exc
    if not 1 <= len(points) <= MAX_WAYPOINT_COUNT:
        raise ValueError(f"航点数量必须为 1 到 {MAX_WAYPOINT_COUNT}")
    # TODO(task12-map-avoidance): 校准暂不支持 map、自主避障或 FCU local 输入。
    if any(point.is_calibration for point in points) and (
        coordinate_frame != "odom"
        or local_coordinates
        or int(strategy) not in (
            WaypointFlightStrategy.STRAIGHT, WaypointFlightStrategy.HOVER_ON_OBSTACLE,
            WaypointFlightStrategy.LINE_FOLLOW,
        )
    ):
        raise ValueError("校准点仅支持 odom 绝对坐标＋直线/遇障悬停/巡线，不支持 map、自主避障或 local_coordinates")
    return tuple(points)


def validate_route_tags(points: WaypointCollection, tags: dict[int, RouteTag]) -> None:
    """纯 ID 文件沿用缓存。只要提供一份位姿，就必须完整覆盖本航线的校准 ID。"""
    if not tags:
        return
    required = {p.calibration_tag_id for p in points if p.is_calibration}
    if required != tags.keys():
        missing = sorted(required - tags.keys())
        if missing:
            raise ValueError(f"航线缺少 Tag {missing} 的完整配置，不能混用机载缓存")
        raise ValueError("航线含未引用的 Tag 配置")
    for tag_id, tag in tags.items():
        try:
            tag.validate()
        except ValueError as exc:
            raise ValueError(f"Tag {tag_id}：{exc}") from exc
