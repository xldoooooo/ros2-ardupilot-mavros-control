"""地面航点提交的共享校验规则。不依赖 Qt、ROS 连接或服务端点。"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, NamedTuple

from .config import MAX_WAYPOINT_COUNT
from .models import (
    MotionGuardMode, VehicleSnapshot, WaypointFlightStrategy, WaypointReferenceGenerator, WaypointTrackingController,
    motion_guard_error,
)
from .waypoint_io import Route, RouteTag, WaypointCollection, normalize_waypoint

if TYPE_CHECKING:
    from .upstream.sequence import ExecutionPlan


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


def hardware_tag_error(tag_id: int) -> str:
    """仅实机目标按检测字典核验，普通航线和仿真等待不需要校准包。"""
    try:
        from correction_service.tag_dictionary import target_error
    except ImportError as exc:
        return f"无法核验 tag36h11 校准目标：{exc}"
    return target_error(tag_id)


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


def validate_calibration(points: WaypointCollection, mode: str | None, search: bool) -> None:
    """隔离仿真按本轮能力准入，定时等待不启动视觉服务。"""
    if not any(p.is_calibration for p in points):
        return
    if mode == "off":
        raise ValueError("本轮仿真已关闭校准，请更换配置或移除校准点")
    if mode == "timed" and search:
        raise ValueError("定时校准不支持自动寻码")


def path_follow_error(snapshot: VehicleSnapshot, strategy: int, generator: int, controller: int) -> str:
    """起飞、航点确认和发送共用路径跟随约束，不改写不兼容的选择。"""
    if generator != WaypointReferenceGenerator.PATH_FOLLOW:
        return ""
    if strategy not in (WaypointFlightStrategy.STRAIGHT, WaypointFlightStrategy.LINE_FOLLOW):
        return "路径跟随仅支持直线飞行和巡线。"
    if controller != WaypointTrackingController.TRAJECTORY_PD_DOB:
        return "路径跟随必须使用轨迹 PD+DOB。"
    return snapshot.path_follow_error()


class SubmissionSettings(NamedTuple):
    """航点提交的四项选择，已锁定值与本地选择仍由确认策略复核。"""

    strategy: WaypointFlightStrategy
    generator: WaypointReferenceGenerator
    controller: WaypointTrackingController
    motion_guard: MotionGuardMode = MotionGuardMode.MONITOR

    def refusal(self, snapshot: VehicleSnapshot) -> str:
        """检查链路、策略和参考与控制器的组合。"""
        if reason := path_follow_error(snapshot, self.strategy, self.generator, self.controller):
            return reason
        if reason := motion_guard_error(self.strategy, self.motion_guard, snapshot):
            return reason
        if reason := snapshot.strategy_error(self.strategy):
            return reason
        if self.strategy.requires_avoidance and (
            self.controller is not WaypointTrackingController.TRAJECTORY_PD_DOB
            or self.generator is WaypointReferenceGenerator.STEP_POSITION
        ):
            return "避障必须使用连续参考和轨迹 PD+DOB。"
        return ""

    @property
    def recommended_pair(self) -> bool:
        if self.generator is WaypointReferenceGenerator.STEP_POSITION:
            return self.controller is WaypointTrackingController.POSITION_PD_DOB
        return self.controller is WaypointTrackingController.TRAJECTORY_PD_DOB


@dataclass(frozen=True)
class PreparedWaypoints:
    """确认期间固定本次航点与标记表。回调仅读取当前值，不随提交对象保存。"""

    points: WaypointCollection
    search: bool
    route_tags: tuple[tuple[int, RouteTag], ...]
    local_coordinates: bool
    navigation_frame: str
    photo_nos: tuple[str, ...]
    calibration_mode: str | None

    def options(
        self, *, simulation: bool, mode: str, read_route: Callable[[], Route],
        manual_search: Callable[[], bool] | None,
    ) -> dict:
        """确认后按原顺序复核实机航线、人工寻码；上位机使用本轮已锁定的寻码选择。"""
        options = {}
        if self.local_coordinates and self.navigation_frame == "map":
            options["local_coordinates"] = True
        if self.calibration_mode == "multi" and any(p.is_calibration for p in self.points):
            tags = dict(self.route_tags)
            if not simulation or mode != "simulation" or read_route() != Route(self.points, tags):
                raise ValueError("仿真航线或标记表已变化，请重新核对")
            options["route_tags"] = tags
        elif self.route_tags and not simulation:
            tags = dict(self.route_tags)
            if mode != "hardware" or read_route() != Route(self.points, tags):
                raise ValueError("航线或实机会话已变化，请重新核对")
            options["route_tags"] = tags
        if (manual_search is not None and any(p.is_calibration for p in self.points)
                and self.search != manual_search()):
            raise ValueError("自动寻码选择已改变，请重新确认")
        if self.search:
            options["tag_search"] = True
        return options


def prepare_waypoints(
    waypoints, snapshot: VehicleSnapshot, *, strategy: WaypointFlightStrategy, local_coordinates: bool,
    read_search: Callable[[], bool], read_route: Callable[[], Route],
    photo_nos: tuple[str, ...] = (), calibration_mode: str | None = None,
) -> PreparedWaypoints:
    """先校验执行点，再读取寻码和活动航线。返航及不相干的任务不得继承编辑器几何。"""
    points = validate_waypoint_task(
        waypoints, coordinate_frame=snapshot.navigation_frame, strategy=strategy,
        local_coordinates=local_coordinates,
    )
    requested = read_search() and not local_coordinates
    validate_calibration(points, calibration_mode, requested)
    search = validate_tag_search(snapshot, points, requested)
    tags = {}
    if not local_coordinates and calibration_mode != "timed":
        route = read_route()
        if points == route.waypoints:
            tags = route.tags
    validate_route_tags(points, tags)
    return PreparedWaypoints(
        points, search, tuple(tags.items()), local_coordinates, snapshot.navigation_frame, tuple(photo_nos),
        calibration_mode,
    )


def prepare_inspection(
    plan: ExecutionPlan, snapshot: VehicleSnapshot, *, read_local_route: Callable[[], Route] | None,
    calibration_mode: str | None = None,
) -> ExecutionPlan:
    """03 校验实际执行副本，冻结当前会话下该航线生效的表。"""
    points = validate_waypoint_task(
        plan.waypoints, coordinate_frame=snapshot.navigation_frame, strategy=plan.strategy,
    )
    validate_calibration(points, calibration_mode, plan.tag_search)
    search = validate_tag_search(snapshot, points, plan.tag_search)
    tags = {}
    if read_local_route is not None and calibration_mode != "timed":
        tags = read_local_route().tags
        validate_route_tags(points, tags)
    return replace(plan, waypoints=points, tag_search=search, route_tags=tuple(tags.items()))
