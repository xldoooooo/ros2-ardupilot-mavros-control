"""ground_station 航点预检。手动起飞只提示，巡检按实际执行副本在地面拒绝。"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Mapping
from typing import TYPE_CHECKING

from .config import INTERFACE_VERSION, MAX_WAYPOINT_COUNT, TAG_SEARCH_PROTOCOL
from .models import (
    MotionGuardMode, VehicleSnapshot, WaypointFlightStrategy, WaypointReferenceGenerator, WaypointTrackingController,
    motion_guard_error,
)
from .waypoint_coordinates import task_waypoint_to_local
from .waypoint_io import RouteTag, WaypointCollection, normalize_waypoint
from .waypoint_submission import hardware_tag_error, path_follow_error, validate_calibration

if TYPE_CHECKING:
    from .upstream.sequence import ExecutionPlan

# 对应机载 on_execute_waypoints 对转换后 FCU local 高度的闭区间检查。
_MIN_Z, _MAX_Z = 0.1, 50.0


def waypoint_errors(
    points: WaypointCollection, snapshot: VehicleSnapshot, *, strategy: WaypointFlightStrategy,
    generator: WaypointReferenceGenerator, controller: WaypointTrackingController,
    search: bool, simulation: bool, tags: Mapping[int, RouteTag], calibration_mode: str | None = None,
    motion_guard: MotionGuardMode = MotionGuardMode.MONITOR,
) -> list[str]:
    """汇总确定会被当前提交链路拒绝的原因，不从暂时未就绪推断任务失败。"""
    if not points:
        return []
    errors = []
    if len(points) > MAX_WAYPOINT_COUNT:
        errors.append(f"共 {len(points)} 个航点，单次最多 {MAX_WAYPOINT_COUNT} 个。")
    if strategy.requires_avoidance:
        if generator is WaypointReferenceGenerator.STEP_POSITION:
            errors.append("避障策略不能使用位置阶跃，请改用连续参考。")
        if controller is not WaypointTrackingController.TRAJECTORY_PD_DOB:
            errors.append("避障策略需要轨迹 PD+DOB 控制器。")

    trusted = (
        snapshot.onboard_available and snapshot.connected and not snapshot.endpoint_conflict
        and snapshot.interface_version == INTERFACE_VERSION
    )
    if trusted and (reason := path_follow_error(snapshot, strategy, generator, controller)):
        errors.append(reason)
    if reason := motion_guard_error(strategy, motion_guard, snapshot if trusted else None):
        errors.append(reason)
    if not simulation:
        calibration_mode = None
    if calibration_mode in ("off", "timed"):
        tags = {}
    config = snapshot.calibration_config if trusted and (not simulation or calibration_mode == "multi") else None
    window = deque(maxlen=config.window_size if config else 0)
    required = set()
    for index, record in enumerate(points, 1):
        label = f"航点 #{index}"
        try:
            point = normalize_waypoint(record)
        except ValueError as exc:
            errors.append(f"{label} · {exc}")
            continue
        if trusted:
            try:
                z = task_waypoint_to_local(point, snapshot)[2]
            except ValueError:
                pass  # map 未就绪或变换无效，不能用表格高度替代本地高度。
            else:
                # map 的浮点旋转与机载 Eigen 算法有舍入差异，边界附近不作推断。
                near_limit = snapshot.navigation_frame == "map" and (
                    math.isclose(z, _MIN_Z) or math.isclose(z, _MAX_Z)
                )
                if math.isfinite(z) and not near_limit and not _MIN_Z <= z <= _MAX_Z:
                    errors.append(f"{label} · 本地高度 {z} m 超出 [{_MIN_Z}, {_MAX_Z:g}] m。")
        if not point.is_calibration:
            continue
        if not required:
            try:
                validate_calibration((point,), calibration_mode, search)
            except ValueError as exc:
                errors.append(str(exc))
        tag_id = point.calibration_tag_id
        required.add(tag_id)
        if trusted and snapshot.navigation_frame == "map":
            errors.append(f"{label} · 校准点仅支持 odom，当前为 map。")
        if strategy is WaypointFlightStrategy.AVOID:
            errors.append(f"{label} · 自主避障不支持校准点。")
        if not simulation and (error := hardware_tag_error(tag_id)):
            errors.append(f"{label} · {error}。")
        elif tags:
            if tag_id not in tags:
                errors.append(f"{label} · 航线缺少 Tag {tag_id} 的配置，不能混用机载缓存。")
        elif config and tag_id not in config.tag_ids:
            errors.append(f"{label} · 机载标记表中没有 Tag {tag_id}。")
        # 普通点不占滑窗，只有未沿窗的校准点才重置。
        if not point.continue_window:
            window.clear()
        if tag_id in window:
            errors.append(f"{label} · Tag {tag_id} 仍在校准窗口内，请取消沿窗或更换 Tag。")
        window.append(tag_id)

    for tag_id, tag in tags.items():
        if tag_id not in required:
            errors.append(f"航线含未引用的 Tag {tag_id} 配置。")
        try:
            tag.validate()
        except ValueError as exc:
            errors.append(f"Tag {tag_id} · {exc}")
    if search and required and trusted and calibration_mode not in ("off", "timed"):
        # 机载协议 0 也可能只是校准心跳暂时中断，不能据此判断实机不兼容。
        if simulation and snapshot.tag_search_protocol == 0:
            errors.append("自动寻码协议不兼容，仿真等待校准不支持自动寻码。")
        elif snapshot.tag_search_protocol not in (0, TAG_SEARCH_PROTOCOL):
            errors.append("机载自动寻码协议不兼容。")
        if config and config.search_protocol != TAG_SEARCH_PROTOCOL:
            errors.append("校准服务不支持当前自动寻码协议。")
    return errors


def inspection_error(
    plan: ExecutionPlan, snapshot: VehicleSnapshot, *, simulation: bool, tags: Mapping[int, RouteTag],
    calibration_mode: str | None = None,
) -> str:
    """按 03 实际执行副本和本次生效的 Tag 检查，保留错误顺序与原提示。"""
    errors = waypoint_errors(
        plan.waypoints, snapshot, strategy=plan.strategy,
        generator=plan.reference_generator, controller=plan.tracking_controller, motion_guard=plan.motion_guard,
        search=plan.tag_search, simulation=simulation, tags=tags, calibration_mode=calibration_mode,
    )
    if not errors:
        return ""
    return f"03 巡检航点预检失败（{len(errors)} 项），未发送起飞请求：" + "；".join(errors)
