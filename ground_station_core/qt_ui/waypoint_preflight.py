"""两版地面站共用的航点检查。手动起飞只提示，巡检按实际执行副本在地面拒绝。"""

from __future__ import annotations

import math
from collections import deque

from PySide6.QtWidgets import QDialogButtonBox, QMessageBox, QPlainTextEdit

from ..config import INTERFACE_VERSION, MAX_WAYPOINT_COUNT, TAG_SEARCH_PROTOCOL
from ..models import (
    VehicleSnapshot, WaypointFlightStrategy, WaypointReferenceGenerator, WaypointTrackingController,
)
from ..ros_controller import task_waypoint_to_local
from ..waypoint_io import WaypointCollection, normalize_waypoint

# 对应机载 on_execute_waypoints 对转换后 FCU local 高度的闭区间检查。
_MIN_Z, _MAX_Z = 0.1, 50.0


def waypoint_errors(
    points: WaypointCollection, snapshot: VehicleSnapshot, *, strategy: WaypointFlightStrategy,
    generator: WaypointReferenceGenerator, controller: WaypointTrackingController,
    search: bool, simulation: bool, tags: dict,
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
    config = snapshot.calibration_config if trusted and not simulation else None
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
        tag_id = point.calibration_tag_id
        required.add(tag_id)
        if trusted and snapshot.navigation_frame == "map":
            errors.append(f"{label} · 校准点仅支持 odom，当前为 map。")
        if strategy is WaypointFlightStrategy.AVOID:
            errors.append(f"{label} · 自主避障不支持校准点。")
        if tags:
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
    if search and required and trusted:
        # 机载协议 0 也可能只是校准心跳暂时中断，不能据此判断实机不兼容。
        if simulation and snapshot.tag_search_protocol == 0:
            errors.append("自动寻码协议不兼容，仿真等待校准不支持自动寻码。")
        elif snapshot.tag_search_protocol not in (0, TAG_SEARCH_PROTOCOL):
            errors.append("机载自动寻码协议不兼容。")
        if config and config.search_protocol != TAG_SEARCH_PROTOCOL:
            errors.append("校准服务不支持当前自动寻码协议。")
    return errors


def inspection_error(window, sequence, snapshot: VehicleSnapshot) -> str:
    """按 03 实际执行副本检查。适配航线只用机载缓存，不套用编辑表的 Tag。"""
    route = getattr(window.waypoints, "route", None) if window._upstream_route is None else None
    errors = waypoint_errors(
        sequence.waypoints, snapshot, strategy=sequence.strategy,
        generator=sequence.reference_generator, controller=sequence.tracking_controller,
        search=sequence.tag_search, simulation=window._connection_mode == "simulation",
        tags=route.tags if route else {},
    )
    if not errors:
        return ""
    return f"03 巡检航点预检失败（{len(errors)} 项），未发送起飞请求：" + "；".join(errors)


def warn_waypoint_errors(window) -> None:
    """只弹一次警告。关闭方式不参与后续起飞确认。"""
    panel = window.waypoints
    points = panel.waypoints
    if not points:
        return
    # 旧版只有 ID，V5 可以随航线提交自己的标记表。
    route = getattr(panel, "route", None)
    errors = waypoint_errors(
        points, window._ros.snapshot(), strategy=panel.selected_strategy(),
        generator=panel.selected_reference_generator(), controller=panel.selected_tracking_controller(),
        search=panel.tag_search.isChecked(), simulation=window._connection_mode == "simulation",
        tags=route.tags if route else {},
    )
    if not errors:
        return
    title = "航点任务警告"
    message = (
        f"按当前配置，航点任务无法执行，共发现 {len(errors)} 个问题。\n"
        "此提示不阻止手动飞行。关闭后继续原起飞流程。"
    )
    details = "\n".join(f"• {error}" for error in errors)
    if len(errors) <= 8:
        window._show_notice(title, f"{message}\n\n{details}", QMessageBox.Icon.Warning)
        return
    # 长航线用可滚动正文，避免确认按钮被挤出屏幕。
    dialog = window._message_box(title, message, QMessageBox.Icon.Warning)
    listing = QPlainTextEdit(details, dialog)
    listing.setReadOnly(True)
    listing.setMinimumWidth(460)
    layout = dialog.layout()
    buttons = dialog.findChild(QDialogButtonBox)
    layout.removeWidget(buttons)
    layout.addWidget(listing, layout.rowCount(), 0, 1, layout.columnCount())
    layout.addWidget(buttons, layout.rowCount(), 0, 1, layout.columnCount())
    dialog.exec()
